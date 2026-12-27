#include "ipc_client.h"
#include "calibration.h"
#include "log.h"
#include "vr_core.h"


namespace ipc {
const IpcFunction_t IpcClient::m_funcs[] = {
    {
        .commandType = protocol::IPC_COMMAND_HANDSHAKE,
        .szFunctionName = "SpaceCalibratorNova_Handshake",
    },
    {
        .commandType = protocol::IPC_COMMAND_SET_ALIGNMENT_SPEED_PARAMS,
        .szFunctionName = "SpaceCalibratorNova_SetAlignmentSpeedParams",
    },
    {
        .commandType = protocol::IPC_COMMAND_RESET_CALIBRATION,
        .szFunctionName = "SpaceCalibratorNova_ResetCalibration",
    },
    {
        .commandType = protocol::IPC_COMMAND_REQUEST_VIRTUAL_DESKTOP_PROPS,
        .szFunctionName = "SpaceCalibratorNova_RequestVirtualDesktopProps",
    },
};

bool IpcClient::Connect()
{
    m_hIpc = ipc_client_init({
        .szSharedMemoryName = protocol::k_szIpcIdentifier,
        .dwSharedBufferSizeBytes = protocol::k_unSharedMemoryElementSize,
        .aFunctions = m_funcs,
        .dwFunctionCount = IPC_COUNT_OF(m_funcs),
        .aOperations = nullptr,
        .dwOperationCount = 0,
        .userData = this,
    });

    if (m_hIpc == k_hInvalidIpcHandle) {
        // tried again several times a second for as long as the driver isn't there
        static bool logged = false;
        if (!logged) {
            logged = true;
            LOG_IPC_ERROR("Failed to initialise IPC client! (only logged once)");
        }
        m_connected = false;
        return false;
    }

    m_poseDataOperation = {
        .szIdentifier = "SpaceCalibratorNova_PoseSharedBuffer",
        .dwSharedMemoryOffset = 0,
    };
    m_deviceTransformOperation = {
        .szIdentifier = "SpaceCalibratorNova_DeviceTransformsSharedBuffer",
        .dwSharedMemoryOffset = protocol::k_unSharedMemoryPoseSize,
    };
    m_hmdMetaOperation = {
        .szIdentifier = "SpaceCalibratorNova_HmdMetaData",
        .dwSharedMemoryOffset = protocol::k_unSharedMemoryPoseSize + protocol::k_unSharedMemoryDeviceTransformSize,
    };

    m_stationHoldOperation = {
        .szIdentifier = "SpaceCalibratorNova_StationHold",
        .dwSharedMemoryOffset = protocol::k_unSharedMemoryStationHoldOffset,
    };

    m_systemButtonOperation = {
        .szIdentifier = "SpaceCalibratorNova_SystemButton",
        .dwSharedMemoryOffset = protocol::k_unSharedMemorySystemButtonOffset,
    };

    if (!ipc_server_register_operation(m_hIpc, &m_systemButtonOperation)) {
        LOG_IPC_ERROR("Failed to register system button shared memory operation!");
    }

    if (!ipc_server_register_operation(m_hIpc, &m_stationHoldOperation)) {
        LOG_IPC_ERROR("Failed to register station hold shared memory operation!");
    }

    if (!ipc_server_register_operation(m_hIpc, &m_poseDataOperation)) {
        LOG_IPC_ERROR("Failed to register pose data shared memory operation!");
    }

    if (!ipc_server_register_operation(m_hIpc, &m_deviceTransformOperation)) {
        LOG_IPC_ERROR("Failed to register device transform shared memory operation!");
    }

    if (!ipc_server_register_operation(m_hIpc, &m_hmdMetaOperation)) {
        LOG_IPC_ERROR("Failed to register hmd metadata shared memory operation!");
    }

    // send handshake to driver
    protocol::Command_Handshake_t handshakeArgs;
    ipc_client_dispatch_function(m_hIpc, protocol::IPC_COMMAND_HANDSHAKE, &handshakeArgs, sizeof(handshakeArgs));

    m_connected = m_hIpc != k_hInvalidIpcHandle;

    LOG_IPC_INFO("IPC connection established: {}", m_connected);

    return m_connected;
}

void IpcClient::Shutdown()
{
    ipc_client_shutdown(&m_hIpc);
    m_connected = false;
}

void IpcClient::SetDeviceTransform(protocol::Command_SetDeviceTransform_t deviceTransform)
{
    m_transforms[deviceTransform.unTargetOpenVrDeviceId] = deviceTransform;
    if (!ipc_server_write_shared_memory(m_hIpc, m_deviceTransformOperation, m_transforms, sizeof(m_transforms))) {
        LOG_IPC_ERROR("Tried updating device transform buffer, but operation is invalid!");
    }
}
bool IpcClient::SetStationHold(const protocol::SharedData_StationHold& stationHold)
{
    protocol::SharedData_StationHold data = stationHold;
    if (!ipc_server_write_shared_memory(m_hIpc, m_stationHoldOperation, &data, sizeof(data))) {
        LOG_IPC_ERROR("Tried updating station hold buffer, but operation is invalid!");
        return false;
    }
    return true;
}
void IpcClient::SetAlignmentSpeed(protocol::Command_SetAlignmentSpeedParams_t alignmentParams)
{
    ipc_client_dispatch_function(m_hIpc, protocol::IPC_COMMAND_SET_ALIGNMENT_SPEED_PARAMS, &alignmentParams, sizeof(alignmentParams));
}
void IpcClient::ResetCalibration()
{
    ipc_client_dispatch_function(m_hIpc, protocol::IPC_COMMAND_RESET_CALIBRATION, nullptr, 0);
}
void IpcClient::RequestVirtualDesktopProps()
{
    if (spacecal::VRState::getInstance()->isHmdVirtualDesktop()) {
        ipc_client_dispatch_function(m_hIpc, protocol::IPC_COMMAND_REQUEST_VIRTUAL_DESKTOP_PROPS, nullptr, 0);
    }
}
bool IpcClient::PollSystemButton(protocol::SharedData_SystemButton& systemButton)
{
    if (!m_connected)
        return false;
    ipc_client_read_shared_memory(m_hIpc, m_systemButtonOperation, &systemButton, sizeof(systemButton));
    return true;
}
void IpcClient::PollPoses()
{
    ipc_client_read_shared_memory(m_hIpc, m_poseDataOperation, spacecal::CalibrationManager::getInstance()->m_poses, sizeof(spacecal::CalibrationManager::getInstance()->m_poses));
    ipc_client_read_shared_memory(m_hIpc, m_hmdMetaOperation, &spacecal::VRState::getInstance()->m_hmdMetadata, sizeof(spacecal::VRState::getInstance()->m_hmdMetadata));
}
}
