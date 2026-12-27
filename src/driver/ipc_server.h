#pragma once

// clang-format off
#include "protocol.h"
#include "ipc.h"
// clang-format on

namespace spacecal {
class ServerTrackedDeviceProvider;
}

namespace ipc {
class Server {
public:
    bool Connect(spacecal::ServerTrackedDeviceProvider* driver);
    void Shutdown();

    void UpdatePose(vr::TrackedDeviceIndex_t unWhichDevice, const vr::DriverPose_t& pose);
    void ReadDeviceTransform(vr::TrackedDeviceIndex_t unWhichDevice, protocol::Command_SetDeviceTransform_t& transform);
    void ReadStationHold(protocol::SharedData_StationHold& stationHold);
    void UpdateSystemButton(const protocol::SharedData_SystemButton& systemButton);

private:
    static void Callback_Handshake(::IpcCommandType_t cmdType, ::IpcHandle_t hIpcServer, void* pArguments, void* userdata);
    static void Callback_SetAlignmentSpeedParams(::IpcCommandType_t cmdType, ::IpcHandle_t hIpcServer, void* pArguments, void* userdata);
    static void Callback_ResetCalibration(::IpcCommandType_t cmdType, ::IpcHandle_t hIpcServer, void* pArguments, void* userdata);
    static void Callback_RequestVirtualDesktopProps(::IpcCommandType_t cmdType, ::IpcHandle_t hIpcServer, void* pArguments, void* userdata);

private:
    bool m_connected = false;
    ::IpcHandle_t m_hIpc = k_hInvalidIpcHandle;
    ::IpcOperation_t m_poseDataOperation;
    ::IpcOperation_t m_deviceTransformOperation;
    ::IpcOperation_t m_hmdMetaOperation;
    ::IpcOperation_t m_stationHoldOperation;
    ::IpcOperation_t m_systemButtonOperation;
    spacecal::ServerTrackedDeviceProvider* m_driver = nullptr;

    static const ::IpcFunction_t m_funcs[];
};
}
