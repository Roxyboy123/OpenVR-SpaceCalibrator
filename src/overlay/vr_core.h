#pragma once

#include "ipc_client.h"
#include "protocol.h"
#include <chrono>
#include <filesystem>
#include <optional>
#include <openvr.h>
#include <string>
#include <vector>

namespace spacecal {
struct VRDevice_t {
    bool bIsConnected = false;
    bool bIsIndexController = false;
    vr::TrackedDeviceIndex_t dwDeviceIndex = vr::k_unTrackedDeviceIndexInvalid;
    vr::ETrackedControllerRole eControllerRole = vr::ETrackedControllerRole::TrackedControllerRole_Invalid;
    vr::TrackedDeviceClass eDeviceClass = vr::TrackedDeviceClass::TrackedDeviceClass_Invalid;
    std::string szTrackingSystemId;
    std::string szModel;
    std::string szSerial;
};

// wraps SteamVR stuff, and keeps track of connected devices
class VRState {
public:
    bool init();

    // called every frame, updates m_aDevices and m_aTrackingSystems
    void updateVrState();
    void debugListDevices() const;
    const VRDevice_t findVrDevice(const std::string& trackingSystem, const std::string& model, const std::string& serial) const;

    // not a copy: it's asked for every device, many times a frame
    const VRDevice_t& getVrDevice(const size_t index) const;
    [[nodiscard]] bool isIndexController(const vr::TrackedDeviceIndex_t device) const { return m_aDevices[device].bIsConnected && m_aDevices[device].bIsIndexController; }
    // goes up when SteamVR reports that a device changed, so things that depend on the devices don't have to keep checking
    [[nodiscard]] uint32_t getDeviceChanges() const { return m_deviceChanges; }
    // whether the SteamVR menu is open. SteamVR says when that changes
    [[nodiscard]] bool isMenuOpen() const { return m_bMenuOpen; }
    // SteamVR is closing and asked its apps to do the same
    [[nodiscard]] bool isQuitRequested() const { return m_bQuitRequested; }
    [[nodiscard]] size_t getTrackingSystemCount() const { return m_aTrackingSystems.size(); }
    [[nodiscard]] const std::string& getTrackingSystem(size_t index) const { return m_aTrackingSystems[index]; }
    [[nodiscard]] vr::VROverlayHandle_t getOverlayHandle() const { return m_overlayMainHandle; }
    [[nodiscard]] vr::VROverlayHandle_t getOverlayThumbnailHandle() const { return m_overlayThumbnailHandle; }
    [[nodiscard]] static inline VRState* getInstance() { return s_instance; }

    // whether SteamVR opens Space Calibrator when it starts. SteamVR keeps this setting itself
    [[nodiscard]] bool canAutoLaunch() const;
    [[nodiscard]] bool isAutoLaunchEnabled() const;
    bool setAutoLaunch(bool enabled) const;

    void identifyDevice(const vr::TrackedDeviceIndex_t deviceId) const;
    vr::ETrackedPropertyError getSteamVrPropString(const vr::TrackedDeviceIndex_t deviceId, vr::ETrackedDeviceProperty deviceProperty, std::string& string) const;
    [[nodiscard]] bool isHmdVirtualDesktop() const;
    [[nodiscard]] inline bool isSteamVrAvailable() const { return m_bIsSteamVrAvailable; }
    [[nodiscard]] inline vr::EVRInitError getVrInitError() const { return m_eVrInitError; }
    [[nodiscard]] inline ipc::protocol::SharedData_HmdMetadata getHmdMeta() const { return m_hmdMetadata; }

    bool isConflictingDriverInstalled();
    bool isSpaceCalibratorDriverAvailable();
    bool removeConflictingDrivers();
    bool registerSpaceCalibratorDriver();

private:
    bool updateSteamVRDevice(const vr::TrackedDeviceIndex_t deviceId);
    void invalidateAllSamples(); // private helper
    void tryLoadVrPaths();
    bool saveVrPaths() const;
    std::vector<std::filesystem::path> findDriversInSteamVr() const;

    struct OpenVRPaths {
        std::vector<std::string> config;
        std::optional<std::vector<std::string>> external_drivers; // null when there are none
        std::string jsonid;
        std::vector<std::string> log;
        std::vector<std::string> runtime;
        int version = 0;
    };

private:
    static VRState* s_instance;
    bool m_bIsSteamVrAvailable = true;
    bool m_bStateDirty = true;
    bool m_bRetryDevices = false; // SteamVR didn't have all details of a device yet
    std::chrono::steady_clock::time_point m_retryDevicesAt = {};
    bool m_bQuitRequested = false;
    bool m_bBaseStationsTurnedOff = false;
    bool m_bMenuOpen = false;
    uint32_t m_deviceChanges = 0;
    vr::EVRInitError m_eVrInitError = vr::EVRInitError::VRInitError_None;
    vr::VROverlayHandle_t m_overlayMainHandle = vr::k_ulOverlayHandleInvalid;
    vr::VROverlayHandle_t m_overlayThumbnailHandle = vr::k_ulOverlayHandleInvalid;
    ipc::protocol::SharedData_HmdMetadata m_hmdMetadata = {};
    ipc::protocol::SharedData_HmdMetadata m_lastHmdMetaState = {};
    VRDevice_t m_aDevices[vr::k_unMaxTrackedDeviceCount] = {};
    std::vector<std::string> m_aTrackingSystems;

    OpenVRPaths m_openvrPaths;
    bool m_triedVrPaths = false;

    friend class ::ipc::IpcClient; // for m_hmdMetadata
};
}
