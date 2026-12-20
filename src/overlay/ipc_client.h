#pragma once

// clang-format off
#include "protocol.h"
#include "ipc.h"
// clang-format on

namespace ipc {
class IpcClient {
public:
    bool Connect();
    void Shutdown();

    inline const bool IsConnected() const { return m_connected; }

    void SetDeviceTransform(protocol::Command_SetDeviceTransform_t deviceTransform);
    void SetAlignmentSpeed(protocol::Command_SetAlignmentSpeedParams_t alignmentParams);
    bool SetStationHold(const protocol::SharedData_StationHold& stationHold);
    void ResetCalibration();
    void RequestVirtualDesktopProps();
    void PollPoses();
    bool PollSystemButton(protocol::SharedData_SystemButton& systemButton);

private:
    bool m_connected = false;
    ::IpcHandle_t m_hIpc = k_hInvalidIpcHandle;
    ::IpcOperation_t m_poseDataOperation;
    ::IpcOperation_t m_deviceTransformOperation;
    ::IpcOperation_t m_hmdMetaOperation;
    ::IpcOperation_t m_stationHoldOperation;
    ::IpcOperation_t m_systemButtonOperation;

    ipc::protocol::Command_SetDeviceTransform_t m_transforms[vr::k_unMaxTrackedDeviceCount] = {};

    static const IpcFunction_t m_funcs[];

    friend class VRState; // for m_poses
};
}
