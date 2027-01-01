#pragma once

#include "device_match.h"
#include "ipc_client.h"
#include "openvr.h"
#include "protocol.h"
#include "station_bump.h"
#include "station_hold.h"
#include "stuck_tracker.h"
#include "wake_realign.h"
#include "time_series.h"
#include "vr_core.h"
#include <atomic>
#include <deque>
#include <Eigen/Dense>
#include <thread>

namespace spacecal {

constexpr double k_TICK_RATE_HZ = 20.0; // tick rate spacecal's internal logic runs at
constexpr double k_LIVE_METRIC_INTERVAL_SEC = 0.05; // interval in seconds for live metric updates
constexpr double k_MAX_INVALID_CALIBRATION_TIME_SEC = 60.0; // 60s between invalid calibrations
constexpr double k_IPC_CONNECTION_RETRY_INTERVAL_SEC = 0.25; // 250ms between IPC connection attempts
constexpr double k_AUTO_DETECT_TIMEOUT_SEC = 20.0; // gives up if no two devices were moving together by then
constexpr double k_AUTO_DETECT_CHECK_INTERVAL_SEC = 0.5;
constexpr double k_PLAYSPACE_JUMP_WORLD_FROM_DRIVER_ANGLE_THRESHOLD_RAD = 1.0 * (EIGEN_PI / 180.0); // the angular threshold of movement for detecting sudden playspace jumps from a device
constexpr double k_PLAYSPACE_JUMP_WORLD_FROM_DRIVER_POS_THRESHOLD_METERS = 0.005; // the threshold in metres for detecting sudden playspace jumps from a device

// thresholds and bounds to ensure the underlying mathematical algorithms maintain a high enough accuracy to be useful for real-world use.
constexpr double k_MAX_RETARGETING_RMS_ERROR_THRESHOLD = 0.1;
constexpr double k_MAX_AXIS_VARIANCE_THRESHOLD = 0.001;
constexpr double k_ROTATION_ANGLE_THRESHOLD = 0.4;
constexpr double k_ROTATION_MAGNITUDE_THRESHOLD = 0.1;
constexpr double k_ROTATION_MIN_VARIANCE = 0.15; // @TODO: fine tune
constexpr double k_TRANSLATION_MIN_MOTION_THRESHOLD = 0.01; // @TODO: fine tune
constexpr double k_TRANSLATION_MAX_AMPLIFIED_NOISE_FACTOR = 3.0; // @TODO: fine tune
constexpr size_t k_MIN_DELTA_SAMPLE_COUNT = 200;

constexpr double k_ROTATION_VARIANCE_DUPLICATE_DEGREES = 3.0; // the variance for what are considered duplicates in degrees
constexpr int k_ROTATION_VARIANCE_MAX_DUPLICATES = 5; // maximum amount of duplicates for rotational variance

constexpr double k_ROOM_SAVE_METERS = 0.01; // save the boundary again once it changed by this much
constexpr double k_ROOM_INTERVAL_SEC = 4.0; // how often to look at the room boundary
constexpr double k_ROOM_FAST_INTERVAL_SEC = 0.5; // while it's needed: around a sleep, a restart or a new calibration
constexpr double k_METRIC_HISTORY_TIMESPAN = 60.0; // how much time in seconds we keep track of for the graphs
constexpr double k_CALIBRATION_NOT_TRACKING_TIMEOUT_SEC = 30.0; // a standard calibration stops after this long without both devices tracking
constexpr double k_FAILED_MIN_TURN_RAD = 1.0; // after a failed calibration: less than this from both devices is just not enough movement
constexpr double k_FAILED_BARELY_MOVED_RATIO = 1.0 / 3.0; // and turning this much less than the other one means it wasn't held with it
constexpr double k_WARN_DEVICE_NOT_TRACKING_INTERVAL_SEC = 5.0; // time in seconds between "Device isnt tracking" log msgs

// why the last standard calibration, or auto-detection, didn't work
enum class CalibrationStopReason : uint8_t {
    None,
    ReferenceNotTracking,
    TargetNotTracking,
    // finished, but the result couldn't be used
    ReferenceNotMoving,
    TargetNotMoving,
    NotEnoughTurning,
    NotMovingTogether,
    // auto-detection didn't find a pair
    NothingDetected,
};

enum class CalibrationState : uint8_t {
    // calibration is inactive
    NONE,
    // calibration is starting
    START,
    // collecting samples
    SAMPLE,
    // user is editing calibration
    EDITING,
    // continuous calibration mode
    CONTINUOUS,
    // the calibration was set to continuous in a previous session, but the user hasn't selected it. we won't compute for now
    CONTINUOUS_IDLE,
    // currently auto-detecting devices -> returns to standard calibration once done
    AUTO_DETECT_DEVICES_STANDARD,
    // currently auto-detecting devices -> returns to continuous calibration once done
    AUTO_DETECT_DEVICES_CONTINUOUS,
};

// numeric value corresponds to the sample count for the given speed, the enum is just "naming" and avoids expensive lookup :3
enum class CalibrationSpeed {
    FAST = 100,
    SLOW = 250,
    VERY_SLOW = 500,
};

enum class CalibrationError : uint8_t {
    None,
    LackOfRotationalVariance, // move around more
    LackOfTranslationVariance, // move around more
    RmsErrorTooHigh, // the RMS error was too poor to be worth using
    WorseRmsThanLast, // the RMS error was worse than the last calibration attempt
    AxisVarianceTooHigh, // the axis variance was unacceptably high
    WorseAxisVarianceThanLast, // the axis variance was worse than the last calibration attempt
    BadRelativeCalibration, // maths fucked up, try again soz
    Unknown,
};

struct CalibrationErrorMapping {
    CalibrationError eError;
    std::string szLogString;
    std::string szTranslationKey;
};

CalibrationErrorMapping getCalibrationErrorMapping(CalibrationError eCalibrationError);

// An instantaneous pose, SteamVR poses are mapped to this for ease of use with
// Eigen
struct Pose_t {
    Eigen::Matrix3d rot;
    Eigen::Vector3d trans;
    inline Pose_t() { }
    Pose_t(const vr::HmdMatrix34_t hmdMatrix);
    Pose_t(const Eigen::AffineCompact3d& transform);
    Pose_t(const vr::DriverPose_t& driverPose);
};

// An instantaneous sample. Several of these are collected and passed into the
// Calibration algorithm to create a mapping from the reference device to the
// target device.
struct Sample_t {
    Pose_t reference; // what we are calibrating TO
    Pose_t target; // the object that shall be calibrated
    double timestamp = 0; // @FIXME: seems to be unused with existing algorithm?
    bool isPoseValid = false; // whether or not the pose is usable for calibrating. this is filled based on multiple data points in vr::DriverPose_t for accuracy
};

struct CalibrationDevice {
    vr::TrackedDeviceIndex_t deviceId = vr::k_unTrackedDeviceIndexInvalid;
    ipc::protocol::DeviceQuirks_t quirks = ipc::protocol::DeviceQuirks_t::QUIRK_NONE;
    std::string trackingSystem;
    std::string deviceModel;
    std::string deviceSerialNumber;
};

struct CalibrationErrorMetrics {
    TimeSeries<double> rmsError;
    TimeSeries<double> axisIndependence;

    TimeSeries<Eigen::Vector3d> posOffset_rawComputed;
    TimeSeries<Eigen::Vector3d> posOffset_currentCal;
    TimeSeries<Eigen::Vector3d> posOffset_rmsError;

    TimeSeries<double> pose_ref_velocity_mag;
    TimeSeries<double> pose_tgt_velocity_mag;

    TimeSeries<double> computationTime;

    TimeSeries<bool> calibrationApplied;
};

// where SteamVR thought a base station was when the calibration was made
struct StationReference {
    std::string serial;
    station_hold::Frame frame;
};

// how two base stations sit relative to each other, learned while SteamVR runs. from < to
struct LearnedStationLink {
    std::string from;
    std::string to;
    station_hold::StationLink link;
    double secondsRejected = 0.0; // in a row
};

class CalibrationManager;

// An instance of the calibration algorithm, that handles collecting samples, and
// deducing a mapping between calibrations of two tracking systems. It is
// separated from the Calibration Manager to allow one to generate multiple
// calibrations for multiple combinations of playspaces.
class TrackingSystemCalibration {
public:
    void init();
    void start();
    void startContinuous();
    void reset();
    void clearCurrentCalibration();

    // clears samples and updates cosine threshold (for ill-varied sample rejection)
    inline void clearSamples()
    {
        m_samples.clear();
    }
    // clears metrics data to account for tracking data shifts; should allow the system to escpae from a local minima when a tracking jump occurs to then find the new local minima
    inline void invalidateMetrics()
    {
        m_sampleHistory.clear();
        m_lastRmsError = INFINITY;
        m_lastAxisVariance = 0.0;
    }

    void calibrationTick(const double currentTime);
    void resetCalibrationForDevice(const vr::TrackedDeviceIndex_t deviceIndex); // resets the given device's pose to the raw pose
    void apply(); // applies the calibration to the VR runtime
    [[nodiscard]] bool canBeApplied() const; // whether the devices it needs are tracking

    // finds the device id given props, if and only if device id is invalid
    void assignTarget(CalibrationDevice& device);
    // a device can connect before it tracks, and nothing else applies the calibration once it does
    void applyWhenTracking(double currentTime);
    void tryAssigningTargets();
    // attempts to auto-detect devices
    void autoDetectDevices();
    // marks a device as invalid; space calibrator will attempt reassigning an id next frame to it
    inline void unassignTarget(CalibrationDevice& device)
    {
        device.deviceId = vr::k_unTrackedDeviceIndexInvalid;
    }

    inline const bool devicesAreValid() const
    {
        return referenceDevice.deviceId < vr::k_unMaxTrackedDeviceCount && targetDevice.deviceId < vr::k_unMaxTrackedDeviceCount;
    }

    [[nodiscard]] inline const float getCalibrationProgress() const
    {
        return getSampleCount() == 0 ? 0.0f : (float)((double)m_samples.size() / (double)getSampleCount());
    }

    [[nodiscard]] inline const bool isContinuousCalibration() const
    {
        return state == CalibrationState::CONTINUOUS_IDLE || state == CalibrationState::CONTINUOUS || state == CalibrationState::AUTO_DETECT_DEVICES_CONTINUOUS;
    }

    [[nodiscard]] inline const bool isCalibrating() const
    {
        return state == CalibrationState::START || state == CalibrationState::SAMPLE;
    }

    // whether trackers are being held to the saved base station poses. continuous calibration chases the live estimate, so the two don't mix
    [[nodiscard]] inline const bool isStationHoldActive() const
    {
        return holdBaseStations && !stationReferences.empty() && !isContinuousCalibration();
    }

    [[nodiscard]] inline const bool isValidCalibration() const
    {
        return calibrationError == CalibrationError::None;
    }

    inline void forceNextCalibration()
    {
        m_lastRmsError = INFINITY;
        m_lastAxisVariance = 0.0;
        m_shouldForceCalibrateNextTime = true;
    }

public:
    bool isActive = false; // enabled in the UI
    bool hmdIsInReferenceTrackingSystem = false; // whether the hmd is part of the reference device tracking system
    bool isRelativeCalibration = false; // whether the calibration is stored such that its coordinate system is relative to the reference device. this hides tracking anomalies from the reference device and keeps calibrations "valid" for longer
    bool hideContinuousTracker = false;
    bool autoFixPlayspaceJumps = true; // if set to true, attempts to auto-correct playspace jumps that occur
    bool enforceMinimumRotationVariance = true; // if set to true, enforces a minimum rotation variance threshold
    bool realignAfterSleep = false; // if set to true, puts the trackers back after the headset slept
    bool realignAfterRestart = false; // if set to true, does the same when SteamVR was restarted
    bool realignWithTPose = false; // if set to true, a T-pose can do it when the room boundary can't
    bool realignManualTPose = false; // if set to true, the user can fix them with a T-pose for a while after they could have come off
    bool rememberWornTrackers = false; // if set to true, remembers where they're worn and checks that once after a restart
    bool realignHeight = false; // if set to true, the checks of where they're worn also fix the height
    bool realignWithTouch = false; // if set to true, the user can fix them by touching them with the controllers
    bool realignTurnFromWalk = false; // if set to true, a few steps after a start or a sleep fix trackers that are turned by a lot
    bool realignAnyTimeTPose = false; // if set to true, checks where they're worn after a walk-out and moves them back. named after the T-pose it needed at first
    bool undoHeadsetJumps = false; // if set to true, puts the trackers back when the headset loses its place for a moment and the room jumps
    bool restartStuckTrackers = false; // if set to true, restarts a tracker that came back below the floor after it was out of sight
    wake::Realigner realigner;
    stuck_tracker::Watcher stuckTrackers;
    stuck_tracker::Event stuckTrackerEvent = stuck_tracker::Event::None; // from the last realignTick
    // any of the fixes that move the trackers back by themselves is on
    [[nodiscard]] bool movesTrackersBack() const { return realignAfterSleep || realignAfterRestart || realignAnyTimeTPose || realignManualTPose || rememberWornTrackers || undoHeadsetJumps || realignTurnFromWalk || realignWithTouch; }
    [[nodiscard]] bool canRealign() const;
    void realignTick(double currentTime, const wake::Pose& standing, const std::vector<Eigen::Vector3d>& room, uint64_t roomMap);
    bool holdBaseStations = false; // if set to true, trackers use stationReferences instead of SteamVR's live estimate of where the base stations are
    std::vector<StationReference> stationReferences; // the base station poses the current calibration was computed against. empty if it was made with holdBaseStations off
    bool stationMoved = false; // a base station was bumped or moved since this calibration was made, so it should be calibrated again. only a warning, nothing changes
    CalibrationError calibrationError = CalibrationError::Unknown; // error state of the last calibration, to be used by ui
    CalibrationState state = CalibrationState::NONE;
    CalibrationStopReason stopReason = CalibrationStopReason::None; // to be used by ui
    CalibrationSpeed calibrationSpeed = CalibrationSpeed::FAST;

    CalibrationDevice referenceDevice; // what we are calibrating to (ie this will become the ABSOLUTE ORIGIN)
    CalibrationDevice targetDevice; // what we are calibrating (ie this tracking system will be manipulated to match the ref)

    // the calibrated pose
    Eigen::Quaterniond calibratedRotation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d calibratedTranslation = Eigen::Vector3d::Zero();
    double calibratedScale = 1.0;

    // relative calibration
    Eigen::Quaterniond relativeRotation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d relativeTranslation = Eigen::Vector3d::Zero();

    // for editing
    double editingRotationYawDeg = 0.0;
    double editingRotationPitchDeg = 0.0;
    double editingRotationRollDeg = 0.0;

    double wantedUpdateInterval = 1.0;

    CalibrationErrorMetrics errorMetrics = {};

    // The calibration maths. None of it uses anything else in here, so it's static and can be tested without SteamVR.
    // It's in calibration_solve.cpp

    // a delta sample, used for calibration internal maths
    struct DeltaSample_t {
        bool valid = false;
        Eigen::Vector3d reference;
        Eigen::Vector3d target;
    };

    static inline Eigen::Vector3d axisFromRotationMatrix3(const Eigen::Matrix3d& rot)
    {
        Eigen::AngleAxisd angle_axis(rot);
        return angle_axis.axis() * angle_axis.angle();
    }

    static inline double angleFromRotationMatrix3(const Eigen::Matrix3d& rot)
    {
        double trace_val = (rot.trace() - 1.0) / 2.0;
        return acos(std::clamp(trace_val, -1.0, 1.0));
    }

    static DeltaSample_t deltaRotationSamples(const Sample_t& s1, const Sample_t& s2);
    static Eigen::Quaterniond calibrateRotation(const std::vector<Sample_t>& samples, CalibrationError& eCalibrationError);
    static Eigen::Vector3d calibrateTranslation(const std::vector<Sample_t>& samples, const Eigen::Quaterniond& calibratedRotation, CalibrationError& eCalibrationError);

private:
    Sample_t collectSample(double currentTime) const;
    bool isDeviceTracking(const CalibrationDevice& device) const;
    [[nodiscard]] CalibrationStopReason whyItFailed(CalibrationError error) const;
    void stopNotTracking(); // ends a standard calibration whose devices aren't tracking. the previous calibration is kept
    std::vector<StationReference> captureStationReferences() const;
    inline size_t getSampleCount() const { return (size_t)calibrationSpeed; }
    [[nodiscard]] inline size_t getMaxSampleHistorySize() const { return (size_t)calibrationSpeed * 5; }

    bool makeCalibrationLocal(Eigen::Quaterniond& rotation, Eigen::Vector3d& translation);
    CalibrationError computeCalibrationOneshot(double currentTime, bool bForceCalibration); // computes instantaneous calibration

    Pose_t applyTransform(const Pose_t& originalPose, const Eigen::AffineCompact3d& transform) const;
    double retargetingErrorRMS(const Eigen::Vector3d& hmdToTargetPos, const Eigen::AffineCompact3d& calibration) const;
    Eigen::Vector3d computeRefToTargetOffset(const Eigen::AffineCompact3d& calibration) const;
    Eigen::Vector4d computeAxisVariance(const Eigen::Quaterniond& rotation, const Eigen::Vector3d& translation, bool isRelativeCalibration) const;
    bool validateCalibration(const Eigen::Quaterniond& rotation, const Eigen::Vector3d& translation, double& rmsError, Eigen::Vector3d& posOffset, bool isRelative);
    void updateLiveMetrics(double currentTime);

    bool checkAndUpdateWorldFromDriver(const CalibrationDevice& device, Eigen::Quaterniond& lastRot, Eigen::Vector3d& lastTrans, std::string& lastStation, Eigen::AffineCompact3d& outDelta) const;
    bool checkWorldFromDriverJump();

    // we collect a series of **VALID** calibrations' worth of samples to improve RMS error accuracy
    void trackCollectedSamplesForErrorTracking();
    bool detectCorrelatingDevices(double currentTime);

    bool isSampleVariedEnough(const Sample_t& newSample);

private:
    // the calibration as the realigner left it, to notice when something else changes it
    Eigen::Quaterniond m_realignedRotation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d m_realignedTranslation = Eigen::Vector3d::Constant(NAN);
    bool m_realignNeedsApply = false;
    bool m_realignNeedsSave = false;
    bool m_realignNeedsRoom = false; // the last boundary read may be older than the calibration
    double m_lastApplyRetryTime = 0.0;
    std::vector<Eigen::Vector3d> m_savedRoom;

    double m_lastTick = 0.0;
    double m_lastScan = 0.0;
    double m_lastLiveMetricTime = 0.0;

    double m_xTargetPrev = 0.0;
    double m_yTargetPrev = 0.0;
    double m_zTargetPrev = 0.0;

    double m_xRefPrev = 0.0;
    double m_yRefPrev = 0.0;
    double m_zRefPrev = 0.0;

    // @TODO: required? we recompute each time so maybe not even required ig
    double m_lastRmsError = INFINITY;
    double m_lastAxisVariance = 0.0;
    double m_lastSuccessfulCalibTime = 0.0;

    double m_lastNotTrackingTargetWarnTime = 0.0;
    double m_lastNotTrackingRefWarnTime = 0.0;
    double m_lastNoDevicesWarnTime = 0.0;
    double m_lastBothTrackingTime = NAN; // NAN = new calibration run

    // for auto device detection
    double m_autoDetectStartTime = NAN;
    double m_autoDetectLastCheck = NAN;
    DeviceMatcher m_deviceMatcher;
    bool m_shouldForceCalibrateNextTime = true;

    // for detecting if a device jumps from one playspace to another
    Eigen::Quaterniond m_lastRefWorldFromDriverRot = Eigen::Quaterniond::Identity();
    Eigen::Quaterniond m_lastTargetWorldFromDriverRot = Eigen::Quaterniond::Identity();
    Eigen::Vector3d m_lastRefWorldFromDriverTrans = Eigen::Vector3d::Constant(NAN);
    Eigen::Vector3d m_lastTargetWorldFromDriverTrans = Eigen::Vector3d::Constant(NAN);
    std::string m_lastRefStation; // the base station it was measured from, if that's known
    std::string m_lastTargetStation;

public: // @HACK: i just want something in the ui for now
    std::vector<Sample_t> m_samples;

private:
    std::deque<Sample_t> m_sampleHistory; // used ONLY for RMS validation
    std::vector<StationReference> m_pendingStationReferences; // for the calibration being sampled; replaces stationReferences once it's accepted

    friend class CalibrationManager;
};

// Global manager for calibrations, once instance per VR session
class CalibrationManager {
public:
    explicit CalibrationManager();
    void init();
    void start(); // @FIXME: how do i even define a calibration????
    void shutdown();

    void apply(); // applies all calibrations to all devices

    bool loadConfig();
    void saveConfig() const;
    void updateStationLinks(double currentTime); // learns how the base stations sit relative to each other
    void alignStations(std::vector<StationReference>& stations, size_t anchor) const; // uses that to place the others relative to the anchor
    void updateStationHold(); // tells the driver which base station poses to hold trackers to, if that changed
    void onHeadsetSleepChanged(); // the headset went to sleep or woke up
    void onHeadsetPutOn(); // the headset was put back on
    void updateRealignment(double currentTime); // fixes the trackers after that, if it's turned on
    void updateStationMoveCheck(double currentTime); // notices a base station being bumped, if that's turned on
    // whether the taskbar button should light up, because a base station was moved. true once
    bool takeWindowFlash();

    // handles updating pending calibrations every frame
    void calibrationTick(const double currentTime);

    // @TODO: Better getter? idk how a calibration should be defined in terms of ui
    TrackingSystemCalibration& getCalibration(const size_t index);
    size_t getCalibrationCount() const;

    const double getWantedUpdateInterval() const;

    [[nodiscard]] static inline CalibrationManager* getInstance() { return s_instance; }
    [[nodiscard]] inline ipc::IpcClient& getIpcClient() { return m_ipcClient; }
    // puts the learned base station positions in the configuration, without saving it
    void storeStationLinks() const;
    // whether to read the room boundary now. assumes it's then read
    bool takeRoomDue(double currentTime);

private:
    double m_wantedUpdateInterval = 1.0;
    double m_lastIpcConnectionAttemptTime = 0.0;
    bool m_needToApplyTransformsAfterInit = false;

public:
    vr::DriverPose_t m_poses[vr::k_unMaxTrackedDeviceCount] = {};
    vr::DriverPose_t m_lastPoses[vr::k_unMaxTrackedDeviceCount] = {};

private:
    std::vector<TrackingSystemCalibration> m_calibrations;
    VRState m_vrState;

    ipc::IpcClient m_ipcClient;
    ipc::protocol::SharedData_StationHold m_sentStationHold = {};
    bool m_hasSentStationHold = false;

    [[nodiscard]] bool stationLinksChanged() const;
    std::vector<LearnedStationLink> m_stationLinks;
    double m_lastStationLinkTime = 0.0;
    double m_lastStationLinkSaveTime = 0.0;
    double m_realignBuzzUntil = 0.0;

    enum class RestartState { Idle, Running, Worked, Failed };
    void restartTracker(const std::string& serial); // makes SteamVR work out from scratch where it is, takes about 12 seconds
    void noteRestart(const std::string& what) const; // in the log and the recording
    std::atomic<RestartState> m_restartState = RestartState::Idle;
    std::string m_restartingSerial;
    std::jthread m_restartThread; // after what it uses, so it's stopped first
    station_bump::Detector m_stationMoveDetector;
    Eigen::Quaterniond m_stationMoveRotation = Eigen::Quaterniond::Identity(); // the calibration it was watching with
    Eigen::Vector3d m_stationMoveTranslation = Eigen::Vector3d::Zero();
    bool m_flashWindow = false;
    std::vector<Eigen::Vector3d> m_room; // corners of the room boundary in the headset's own space
    uint64_t m_roomMap = 0;
    double m_lastRoomTime = -1e9;
    Pose_t m_lastStanding { Eigen::AffineCompact3d::Identity() };

    static CalibrationManager* s_instance;
    friend class ::ipc::IpcClient;
    friend class TrackingSystemCalibration;
};
} // namespace spacecal
