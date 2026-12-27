#include "interface_hook_injector.h"
#include "hooking.h"
#include "system_button.h"
#include "tracked_device_provider.h"
#include <fmt/format.h>

namespace hooking {

static spacecal::ServerTrackedDeviceProvider* g_mainDriver = nullptr;

static Hook<void* (*)(vr::IVRDriverContext*, const char*, vr::EVRInitError*)>
    GetGenericInterfaceHook("IVRDriverContext::GetGenericInterface");
static Hook<void (*)(vr::IVRServerDriverHost*, uint32_t, const vr::DriverPose_t*, uint32_t)>
    TrackedDevicePoseUpdatedHook005("IVRServerDriverHost005::TrackedDevicePoseUpdated");
static Hook<void (*)(vr::IVRServerDriverHost*, uint32_t, const vr::DriverPose_t*, uint32_t)>
    TrackedDevicePoseUpdatedHook006("IVRServerDriverHost006::TrackedDevicePoseUpdated");

static void DetourTrackedDevicePoseUpdated005(vr::IVRServerDriverHost* _this, uint32_t unWhichDevice, const vr::DriverPose_t* newPose, uint32_t unPoseStructSize)
{
    const vr::DriverPose_t* pNewPose = newPose; // somehow newPose is nullptr sometimes??????
    if (pNewPose && unPoseStructSize == sizeof(vr::DriverPose_t)) {
        vr::DriverPose_t pose = *newPose;
        g_mainDriver->HandleDevicePoseUpdated(unWhichDevice, pose);
        TrackedDevicePoseUpdatedHook005.originalFunc(_this, unWhichDevice, &pose, unPoseStructSize);
    } else {
        LOG_HOOKING_WARN(
            "ServerTrackedDeviceProvider::DetourTrackedDevicePoseUpdated_005(this={}, unWhichDevice={}, newPose={}, unPoseStructSize={}, driver={})",
            fmt::ptr(_this),
            unWhichDevice,
            fmt::ptr(newPose),
            unPoseStructSize,
            fmt::ptr(g_mainDriver));

        TrackedDevicePoseUpdatedHook005.originalFunc(_this, unWhichDevice, newPose, unPoseStructSize);
    }
}

static void DetourTrackedDevicePoseUpdated006(vr::IVRServerDriverHost* _this, uint32_t unWhichDevice, const vr::DriverPose_t* newPose, uint32_t unPoseStructSize)
{
    const vr::DriverPose_t* pNewPose = newPose; // somehow newPose is nullptr sometimes??????
    if (pNewPose && unPoseStructSize == sizeof(vr::DriverPose_t)) {
        vr::DriverPose_t pose = *newPose;
        g_mainDriver->HandleDevicePoseUpdated(unWhichDevice, pose);
        TrackedDevicePoseUpdatedHook006.originalFunc(_this, unWhichDevice, &pose, unPoseStructSize);
    } else {
        LOG_HOOKING_WARN(
            "ServerTrackedDeviceProvider::DetourTrackedDevicePoseUpdated_006(this={}, unWhichDevice={}, newPose={}, unPoseStructSize={}, driver={})",
            fmt::ptr(_this),
            unWhichDevice,
            fmt::ptr(newPose),
            unPoseStructSize,
            fmt::ptr(g_mainDriver));

        TrackedDevicePoseUpdatedHook006.originalFunc(_this, unWhichDevice, newPose, unPoseStructSize);
    }
}

// CreateBooleanComponent and UpdateBooleanComponent are the same and in the same place in all of these
static constexpr const char* k_DRIVER_INPUT_VERSIONS[] = { "IVRDriverInput_005", "IVRDriverInput_004", "IVRDriverInput_003" };
static Hook<vr::EVRInputError (*)(vr::IVRDriverInput*, vr::PropertyContainerHandle_t, const char*, vr::VRInputComponentHandle_t*)>
    CreateBooleanComponentHook("IVRDriverInput::CreateBooleanComponent");
static Hook<vr::EVRInputError (*)(vr::IVRDriverInput*, vr::VRInputComponentHandle_t, bool, double)>
    UpdateBooleanComponentHook("IVRDriverInput::UpdateBooleanComponent");
static system_button::TapDetector g_systemButtonTaps;
static system_button::TapDetector g_triggers;

static vr::EVRInputError DetourCreateBooleanComponent(vr::IVRDriverInput* _this, vr::PropertyContainerHandle_t ulContainer, const char* pchName, vr::VRInputComponentHandle_t* pHandle)
{
    const auto error = CreateBooleanComponentHook.originalFunc(_this, ulContainer, pchName, pHandle);
    if (error == vr::VRInputError_None && pchName && pHandle && std::strcmp(pchName, system_button::k_COMPONENT_NAME) == 0)
        g_systemButtonTaps.add(ulContainer, *pHandle);
    if (error == vr::VRInputError_None && pchName && pHandle && std::strcmp(pchName, system_button::k_TRIGGER_COMPONENT_NAME) == 0) {
        g_triggers.add(ulContainer, *pHandle);
        g_mainDriver->HandleTrigger(ulContainer, false);
    }
    return error;
}

static vr::EVRInputError DetourUpdateBooleanComponent(vr::IVRDriverInput* _this, vr::VRInputComponentHandle_t ulComponent, bool bNewValue, double fTimeOffset)
{
    const auto error = UpdateBooleanComponentHook.originalFunc(_this, ulComponent, bNewValue, fTimeOffset);
    if (const uint64_t controller = g_systemButtonTaps.update(ulComponent, bNewValue, std::chrono::steady_clock::now()))
        g_mainDriver->HandleSystemButtonTap(controller);
    if (const uint64_t controller = g_triggers.change(ulComponent, bNewValue))
        g_mainDriver->HandleTrigger(controller, bNewValue);
    return error;
}

// only listens, controllers keep working the same
static void HookDriverInput(vr::IVRDriverContext* pDriverContext)
{
    for (const char* version : k_DRIVER_INPUT_VERSIONS) {
        vr::EVRInitError error = vr::VRInitError_None;
        void* driverInput = pDriverContext->GetGenericInterface(version, &error);
        if (!driverInput || error != vr::VRInitError_None)
            continue;
        if (CreateBooleanComponentHook.CreateHookInObjectVTable(driverInput, 0, reinterpret_cast<void*>(&DetourCreateBooleanComponent)))
            IHook::Register(&CreateBooleanComponentHook);
        if (UpdateBooleanComponentHook.CreateHookInObjectVTable(driverInput, 1, reinterpret_cast<void*>(&DetourUpdateBooleanComponent)))
            IHook::Register(&UpdateBooleanComponentHook);
        return;
    }
    LOG_HOOKING_WARN("No known driver input interface, so system buttons can't be read");
}

static void* DetourGetGenericInterface(vr::IVRDriverContext* _this, const char* pchInterfaceVersion, vr::EVRInitError* peError)
{
    auto originalInterface = GetGenericInterfaceHook.originalFunc(_this, pchInterfaceVersion, peError);
    if (!pchInterfaceVersion)
        return originalInterface;
    LOG_HOOKING_DEBUG("ServerTrackedDeviceProvider::DetourGetGenericInterface({})", pchInterfaceVersion);

    if (std::strcmp("IVRServerDriverHost_005", pchInterfaceVersion) == 0) {
        // a driver can ask for a version that this SteamVR doesn't have
        if (originalInterface && !IHook::Exists(TrackedDevicePoseUpdatedHook005.name)) {
            if (TrackedDevicePoseUpdatedHook005.CreateHookInObjectVTable(originalInterface, 1, reinterpret_cast<void*>(&DetourTrackedDevicePoseUpdated005)))
                IHook::Register(&TrackedDevicePoseUpdatedHook005);
        }
    } else if (std::strcmp("IVRServerDriverHost_006", pchInterfaceVersion) == 0) {
        // a driver can ask for a version that this SteamVR doesn't have
        if (originalInterface && !IHook::Exists(TrackedDevicePoseUpdatedHook006.name)) {
            if (TrackedDevicePoseUpdatedHook006.CreateHookInObjectVTable(originalInterface, 1, reinterpret_cast<void*>(&DetourTrackedDevicePoseUpdated006)))
                IHook::Register(&TrackedDevicePoseUpdatedHook006);
        }
    }

    return originalInterface;
}

void InjectHooks(spacecal::ServerTrackedDeviceProvider* driver, vr::IVRDriverContext* pDriverContext)
{
    g_mainDriver = driver;

#if OS_WINDOWS
    MH_STATUS err = MH_Initialize();
    if (err == MH_OK) {
        GetGenericInterfaceHook.CreateHookInObjectVTable(pDriverContext, 0, reinterpret_cast<void*>(&DetourGetGenericInterface));
        IHook::Register(&GetGenericInterfaceHook);
        HookDriverInput(pDriverContext);
        LOG_HOOKING_INFO("Space Calibrator hooked into OpenVR PoseUpdate successfully");
    } else if (err == MH_ERROR_ALREADY_INITIALIZED) {
        LOG_HOOKING_ERROR("MH_Initialize error: {}; how did this happen??? (probably SteamVR crash loop lol)", MH_StatusToString(err));
    } else {
        LOG_HOOKING_ERROR("MH_Initialize error: {}", MH_StatusToString(err));
    }
#elif OS_LINUX
    if (GetGenericInterfaceHook.CreateHookInObjectVTable(pDriverContext, 0, reinterpret_cast<void*>(&DetourGetGenericInterface))) {
        IHook::Register(&GetGenericInterfaceHook);
        HookDriverInput(pDriverContext);
        LOG_HOOKING_INFO("Space Calibrator hooked into OpenVR PoseUpdate successfully");
    } else {
        LOG_HOOKING_ERROR("Failed to hook into OpenVR PoseUpdate.");
    }
#endif
}

void DisableHooks()
{
    IHook::DestroyAll();
#if OS_WINDOWS
    MH_Uninitialize();
#endif
    LOG_HOOKING_INFO("Removed all hooks successfully");
}
}
