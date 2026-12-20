#pragma once

// Re-entry logger.
//
// Records raw poses from both tracking systems (the headset's own tracking and SteamVR base-station
// tracking), tracking-loss and re-entry events, and an estimate of the alignment jump on each
// re-entry, so we can see whether a simple saved offset is enough before building anything smarter.
//
// Everything runs on the overlay's main thread, driven from CalibrationManager::calibrationTick.
// Output goes to <config dir>/logs/reentry/<session timestamp>/ as plain CSV files.

#include "reentry_analysis.h"

#include <algorithm>
#include <openvr.h>

#include <cstdio>
#include <deque>
#include <filesystem>
#include <map>
#include <string>
#include <vector>

namespace spacecal::reentry {

constexpr int k_FIRST_SAMPLE_RATE_HZ = 30; // more detail while the first calibration is made
constexpr int k_SAMPLE_RATE_HZ = 15;

struct LoggerSettings {
    bool autoStart = true; // start recording as soon as Space Calibrator starts
    bool deleteOld = true; // keep only this session's recording and the one before it
    int maxRecordings = 10; // how many are kept while deleteOld is off. 0 keeps all of them
    std::string offSince; // when autoStart was turned off. empty while it's on
    std::string keepBefore; // recordings older than this were there before that existed, and are never deleted
    int sampleRateHz = k_FIRST_SAMPLE_RATE_HZ; // pose rows per second per device, at most
    bool lowerRateLater = false; // new here: drop to k_SAMPLE_RATE_HZ once a session starts with a calibration
    double minAbsenceSec = 3.0; // loss shorter than this is a dropout, not a re-entry
};

struct DeviceInfo {
    bool connected = false;
    vr::TrackedDeviceClass deviceClass = vr::TrackedDeviceClass_Invalid;
    std::string trackingSystem;
    std::string model;
    std::string serial;
    std::string controllerType; // e.g. vive_tracker_waist when a tracker role is set in SteamVR
};

class ReentryLogger {
public:
    ReentryLogger();
    ~ReentryLogger();

    [[nodiscard]] static ReentryLogger* getInstance() { return s_instance; }

    // called once SteamVR is up
    void init(double currentTime);
    void shutdown();

    // called every main-loop iteration after poses have been polled from the driver
    void tick(double currentTime);
    // called for every SteamVR event the overlay receives
    void onVrEvent(const vr::VREvent_t& event);

    // for other parts of the app that want something in the recording
    void noteEvent(const std::string& type, const std::string& detail);
    // a standard calibration was started: record this session in more detail
    void onCalibrationStarted() { m_sessionMinRateHz = k_FIRST_SAMPLE_RATE_HZ; }
    [[nodiscard]] int sampleRate() const { return std::max({ settings.sampleRateHz, m_sessionMinRateHz, 1 }); }

    void startRecording(double currentTime);
    void stopRecording();
    void onDebuggingToggled(double currentTime); // after settings.autoStart was changed in the UI
    [[nodiscard]] bool isRecording() const { return m_recording; }

    // the main loop should wake at least this often while recording
    [[nodiscard]] double getWantedUpdateInterval() const;

    void drawPage(double currentTime);

    LoggerSettings settings;
    void saveSettings() const;

private:
    void loadSettings();
    void clearAfterTurningOff();
    void refreshDevices(double t);
    void logEvent(double t, const std::string& type, int device, const std::string& detail);
    void writeJump(const JumpMeasurement& jm);
    void writePoseRows(double t, const vr::TrackedDevicePose_t* finalPoses, bool includeReferences);
    void checkCalibrationChange(double t);
    void checkStandingZeroChange(double t);
    void checkBoundaryChange(double t);
    void checkWorldFromDriverChange(double t);
    void runAnalysis(double t, const vr::TrackedDevicePose_t* finalPoses);
    std::string roleLabel(vr::TrackedDeviceIndex_t index) const;

    static ReentryLogger* s_instance;

    bool m_initialised = false;
    bool m_recording = false;
    int m_sessionMinRateHz = 0; // not saved
    double m_sessionStart = 0.0;
    double m_lastSample = -1e9;
    double m_lastReferenceRow = -1e9;
    double m_lastFlush = 0.0;
    bool m_clearChecked = false;
    uint64_t m_poseRows = 0;
    std::filesystem::path m_sessionDir;

    FILE* m_poses = nullptr;
    FILE* m_events = nullptr;
    FILE* m_jumps = nullptr;
    FILE* m_devices = nullptr;
    FILE* m_boundary = nullptr;
    std::string m_lastBoundary;
    double m_lastBoundaryCheck = -1e9;

    DeviceInfo m_devicesInfo[vr::k_unMaxTrackedDeviceCount] = {};
    bool m_devicesDirty = true;
    double m_lastDeviceRefresh = -1e9;

    // analysis
    AnalysisSettings m_analysisSettings;
    std::map<vr::TrackedDeviceIndex_t, TrackerAnalyzer> m_analyzers;
    double m_headMax = 0.0;
    bool m_presenceSeen = false; // has the headset ever reported a user present? if never, we can't rely on it
    vr::EDeviceActivityLevel m_lastActivity = vr::k_EDeviceActivityLevel_Unknown;
    bool m_headTracking = false;
    bool m_posesHidden = false; // SteamVR is withholding tracker poses from apps

    // change detection
    uint32_t m_calibrationEpoch = 0;
    std::string m_lastCalibrationKey;
    double m_lastCalibrationCheck = -1e9;
    std::string m_lastCalibrationTransforms;
    vr::HmdMatrix34_t m_lastStandingZero = {};
    bool m_hasStandingZero = false;
    struct WorldFromDriver {
        bool known = false;
        Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
        Eigen::Vector3d trans = Eigen::Vector3d::Zero();
    };
    WorldFromDriver m_worldFromDriver[vr::k_unMaxTrackedDeviceCount] = {};

public:
    // for the UI
    struct RecentEvent {
        double t;
        std::string text;
    };
    std::deque<RecentEvent> m_recentEvents;
    std::vector<JumpMeasurement> m_jumpHistory;
};

}
