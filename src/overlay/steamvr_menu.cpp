#include "steamvr_menu.h"
#include "calibration.h"
#include "configuration.h"
#include "log.h"
#include "vr_core.h"

namespace spacecal {
// How SteamVR's own parts talk to each other. It isn't in openvr.h, so it can change without notice
struct IVRMailbox_001 {
    virtual int RegisterMailbox(const char* name, uint64_t* handle) = 0;
    virtual int UnregisterMailbox(uint64_t handle) = 0;
    virtual int SendMailboxMessage(uint64_t handle, const char* target, const char* message) = 0;
    virtual int GetNextMessage(uint64_t handle, char* buffer, uint32_t bufferSize, uint32_t* size) = 0;
};

// a CSteamVR_DashboardRequest with the reason "SpaceCalibrator" that toggles the menu
static constexpr const char* k_TOGGLE_MESSAGE = R"({"type":"show_or_hide_dashboard_or_frame","request_base64":"Cg9TcGFjZUNhbGlicmF0b3IYBA=="})";

void SystemButtonFix::tick()
{
    if (!ConfigurationManager::getInstance()->getConfiguration()->system_button_opens_menu) {
        m_hasTaps = false;
        return;
    }

    ipc::protocol::SharedData_SystemButton taps = {};
    if (!CalibrationManager::getInstance()->getIpcClient().PollSystemButton(taps)) {
        m_hasTaps = false;
        return;
    }
    bool tapped = false;
    for (vr::TrackedDeviceIndex_t i = 0; m_hasTaps && i < vr::k_unMaxTrackedDeviceCount; i++) {
        if (taps.unTaps[i] == m_taps.unTaps[i])
            continue;
        // others, such as the Frame's own, already open it
        tapped |= VRState::getInstance()->isIndexController(i);
    }
    m_taps = taps;
    m_hasTaps = true;
    if (!tapped)
        return;

    std::string headset;
    VRState::getInstance()->getSteamVrPropString(vr::k_unTrackedDeviceIndex_Hmd, vr::Prop_ControllerType_String, headset);
    if (headset != "frame_hmd") {
        LOG_OPENVR_INFO("System button tapped, but SteamVR handles it with this headset ({})", headset);
        return;
    }
    LOG_OPENVR_INFO("System button tapped, toggled the SteamVR menu: {}", toggleMenu());
}

bool SystemButtonFix::toggleMenu()
{
    vr::EVRInitError error = vr::VRInitError_None;
    auto* mailbox = static_cast<IVRMailbox_001*>(vr::VR_GetGenericInterface("IVRMailbox_001", &error));
    if (!mailbox || error != vr::VRInitError_None)
        return false;
    if (!m_mailbox && mailbox->RegisterMailbox("spacecalibrator_menu", &m_mailbox) != 0) {
        m_mailbox = 0;
        return false;
    }
    return mailbox->SendMailboxMessage(m_mailbox, "vrwebui_dashboard", k_TOGGLE_MESSAGE) == 0;
}
}
