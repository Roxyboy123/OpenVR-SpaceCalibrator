#include "reentry_logger.h"

#include "calibration.h"
#include "constants.h"
#include "imgui.h"
#include "imgui_extensions.h"
#include "log.h"
#include "platform.h"
#include "recording_cleanup.h"
#include "util.h"
#include "vr_core.h"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <fstream>
#include <sstream>

namespace spacecal::reentry {

ReentryLogger* ReentryLogger::s_instance = nullptr;

namespace {
    constexpr double k_REFERENCE_ROW_INTERVAL_SEC = 1.0; // base stations barely move; one row a second is plenty
    constexpr double k_FLUSH_INTERVAL_SEC = 1.0;
    constexpr double k_BOUNDARY_INTERVAL_SEC = 2.0;
    constexpr double k_DEVICE_REFRESH_INTERVAL_SEC = 5.0;
    constexpr double k_WORLD_FROM_DRIVER_JUMP_METERS = 0.005;
    constexpr double k_WORLD_FROM_DRIVER_JUMP_RAD = 1.0 * 3.14159265358979323846 / 180.0;
    constexpr double k_STANDING_ZERO_JUMP_METERS = 0.001;
    constexpr size_t k_MAX_RECENT_EVENTS = 40;
    constexpr std::time_t k_CLEAR_AFTER_OFF_SEC = 2 * 24 * 60 * 60; // time to change your mind, or to report a problem
    constexpr double k_CALIBRATION_CHECK_INTERVAL_SEC = 1.0;
    constexpr long k_MAX_RECORDING_BYTES = 1000L * 1024 * 1024; // about 18 hours at 15 samples a second. below k_MAX_PREVIOUS_BYTES, or it wouldn't be kept
    constexpr double k_RAD_TO_DEG = 180.0 / 3.14159265358979323846;

    std::filesystem::path settingsPath()
    {
        return util::getSpaceCalibratorConfigDir() / "reentry_logger.ini";
    }

    std::filesystem::path logsRoot()
    {
        return util::getSpaceCalibratorLogsDir() / "reentry";
    }

    std::string timestampForPath(const std::time_t secondsAgo = 0)
    {
        std::time_t now = std::time(nullptr) - secondsAgo;
        char buf[64] = {};
        std::strftime(buf, sizeof(buf), "%Y-%m-%d_%H-%M-%S", std::localtime(&now));
        return buf;
    }

    std::string wallClock()
    {
        std::time_t now = std::time(nullptr);
        char buf[32] = {};
        std::strftime(buf, sizeof(buf), "%H:%M:%S", std::localtime(&now));
        return buf;
    }

    // CSV-safe: strip commas, quotes and newlines from free text
    std::string csvSafe(std::string s)
    {
        for (char& c : s) {
            if (c == ',' || c == '"' || c == '\n' || c == '\r')
                c = ' ';
        }
        return s;
    }

    Eigen::Quaterniond quatFromMatrix(const vr::HmdMatrix34_t& m)
    {
        Eigen::Matrix3d r;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                r(i, j) = m.m[i][j];
        Eigen::Quaterniond q(r);
        q.normalize();
        return q;
    }

    Eigen::Vector3d posFromMatrix(const vr::HmdMatrix34_t& m)
    {
        return Eigen::Vector3d(m.m[0][3], m.m[1][3], m.m[2][3]);
    }

    bool isFinalPoseTracking(const vr::TrackedDevicePose_t& p)
    {
        return p.bDeviceIsConnected && p.bPoseIsValid && p.eTrackingResult == vr::TrackingResult_Running_OK;
    }

    // While its keyboard is open SteamVR marks every pose but the headset's invalid for other apps, although
    // the devices keep tracking. The tracking result stays Running_OK, unlike in a real loss.
    bool isFinalPoseHidden(const vr::TrackedDevicePose_t& p)
    {
        return p.bDeviceIsConnected && !p.bPoseIsValid && p.eTrackingResult == vr::TrackingResult_Running_OK;
    }

    std::string fmtNum(double v, int decimals)
    {
        if (std::isnan(v))
            return "";
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%.*f", decimals, v);
        return buf;
    }

    const char* activityName(vr::EDeviceActivityLevel level)
    {
        switch (level) {
        case vr::k_EDeviceActivityLevel_Idle:
            return "idle";
        case vr::k_EDeviceActivityLevel_UserInteraction:
            return "user_present";
        case vr::k_EDeviceActivityLevel_UserInteraction_Timeout:
            return "user_interaction_timeout";
        case vr::k_EDeviceActivityLevel_Standby:
            return "standby";
        case vr::k_EDeviceActivityLevel_Idle_Timeout:
            return "idle_timeout";
        default:
            return "unknown";
        }
    }

    // SteamVR events worth keeping: device lifecycle, presence, standby, wireless and every chaperone/universe change
    bool isInterestingEvent(uint32_t type)
    {
        if (type >= vr::VREvent_TrackedDeviceActivated && type <= vr::VREvent_WirelessReconnect) {
            return type != vr::VREvent_PropertyChanged && type != vr::VREvent_IpdChanged && type != vr::VREvent_LensDistortionChanged;
        }
        if (type >= vr::VREvent_ChaperoneDataHasChanged && type < 900) {
            return true;
        }
        return type == vr::VREvent_Input_TrackerActivated;
    }
}

ReentryLogger::ReentryLogger()
{
    s_instance = this;
}

ReentryLogger::~ReentryLogger()
{
    stopRecording();
    if (s_instance == this)
        s_instance = nullptr;
}

void ReentryLogger::init(double currentTime)
{
    if (m_initialised)
        return;
    m_initialised = true;
    loadSettings();
    if (settings.lowerRateLater && !settings.keepBefore.empty()) { // not the first session
        auto* mgr = CalibrationManager::getInstance();
        for (size_t i = 0; mgr && i < mgr->getCalibrationCount(); i++) {
            if (settings.lowerRateLater && !mgr->getCalibration(i).calibratedTranslation.isZero()) {
                settings.lowerRateLater = false;
                settings.sampleRateHz = k_SAMPLE_RATE_HZ;
                saveSettings();
            }
        }
    }
    if (settings.keepBefore.empty()) {
        settings.keepBefore = timestampForPath();
        saveSettings();
    }
    if (settings.autoStart) {
        startRecording(currentTime);
    }
}

void ReentryLogger::shutdown()
{
    stopRecording();
}

void ReentryLogger::loadSettings()
{
    std::ifstream in(settingsPath());
    if (!in) {
        settings.lowerRateLater = true;
        return;
    }
    std::string line;
    while (std::getline(in, line)) {
        const size_t eq = line.find('=');
        if (eq == std::string::npos)
            continue;
        const std::string key = line.substr(0, eq);
        const std::string value = line.substr(eq + 1);
        try {
            if (key == "auto_start")
                settings.autoStart = value == "1";
            else if (key == "delete_old")
                settings.deleteOld = value == "1";
            else if (key == "max_recordings")
                settings.maxRecordings = std::max(std::stoi(value), 0);
            else if (key == "off_since")
                settings.offSince = value;
            else if (key == "keep_before")
                settings.keepBefore = value;
            else if (key == "sample_rate_hz")
                settings.sampleRateHz = std::clamp(std::stoi(value), 5, 90);
            else if (key == "lower_rate_later")
                settings.lowerRateLater = value == "1";
            else if (key == "min_absence_sec")
                settings.minAbsenceSec = std::clamp(std::stod(value), 0.5, 60.0);
        } catch (...) {
            LOG_WARN("Re-entry logger: ignoring bad setting line '{}'", line);
        }
    }
}

void ReentryLogger::clearAfterTurningOff()
{
    if (settings.autoStart != settings.offSince.empty()) {
        settings.offSince = settings.autoStart ? "" : timestampForPath();
        saveSettings();
    }
    if (m_clearChecked)
        return;
    m_clearChecked = true; // once each time Space Calibrator opens is enough
    if (settings.autoStart || !settings.deleteOld || m_recording || settings.keepBefore.empty())
        return;
    if (settings.offSince > timestampForPath(k_CLEAR_AFTER_OFF_SEC))
        return;
    // not the ones started by hand since then
    for (const auto& dir : findRecordingsBefore(logsRoot(), settings.offSince, settings.keepBefore)) {
        LOG_INFO("Re-entry logger: recording is off, deleting {}", dir.filename().string());
        deleteRecording(dir);
    }
}

void ReentryLogger::saveSettings() const
{
    std::ofstream out(settingsPath(), std::ios::trunc);
    if (!out) {
        LOG_WARN("Re-entry logger: couldn't write settings to {}", settingsPath().string());
        return;
    }
    out << "auto_start=" << (settings.autoStart ? 1 : 0) << "\n";
    out << "delete_old=" << (settings.deleteOld ? 1 : 0) << "\n";
    out << "max_recordings=" << settings.maxRecordings << "\n";
    out << "off_since=" << settings.offSince << "\n";
    out << "keep_before=" << settings.keepBefore << "\n";
    out << "sample_rate_hz=" << settings.sampleRateHz << "\n";
    out << "lower_rate_later=" << (settings.lowerRateLater ? 1 : 0) << "\n";
    out << "min_absence_sec=" << settings.minAbsenceSec << "\n";
}

double ReentryLogger::getWantedUpdateInterval() const
{
    return m_recording ? 1.0 / sampleRate() : 1e9;
}

void ReentryLogger::startRecording(double currentTime)
{
    if (m_recording)
        return;

    m_sessionDir = logsRoot() / timestampForPath();
    std::error_code ec;
    std::filesystem::create_directories(m_sessionDir, ec);
    if (ec) {
        LOG_ERROR("Re-entry logger: couldn't create {}: {}", m_sessionDir.string(), ec.message());
        return;
    }

    auto open = [&](const char* name) { return std::fopen((m_sessionDir / name).string().c_str(), "wb"); };
    m_poses = open("poses.csv");
    m_events = open("events.csv");
    m_jumps = open("jumps.csv");
    m_devices = open("devices.csv");
    m_boundary = open("boundary.csv");
    if (!m_poses || !m_events || !m_jumps || !m_devices || !m_boundary) {
        LOG_ERROR("Re-entry logger: couldn't open log files in {}", m_sessionDir.string());
        stopRecording();
        return;
    }

    std::fprintf(m_poses,
        "t,dev,role,connected,valid,result,"
        "px,py,pz,qw,qx,qy,qz,"
        "raw_px,raw_py,raw_pz,raw_qw,raw_qx,raw_qy,raw_qz,"
        "wfd_px,wfd_py,wfd_pz,wfd_qw,wfd_qx,wfd_qy,wfd_qz\n");
    std::fprintf(m_events, "t,wall,type,dev,detail\n");
    std::fprintf(m_jumps,
        "t,wall,dev,role,lost_at,regained_at,absence_s,timed_out,calibration_changed,"
        "calm_dx_m,calm_dy_m,calm_dz_m,calm_horizontal_m,world_dx_m,world_dz_m,calm_dyaw_deg,walk_dyaw_deg,"
        "calm_before_age_s,calm_after_delay_s,walk_before_age_s,walk_after_delay_s,walk_before_rms_m,walk_after_rms_m\n");
    std::fprintf(m_boundary, "t,wall,universe,m00,m01,m02,m03,m10,m11,m12,m13,m20,m21,m22,m23,corners,x0,y0,z0\n");
    std::fprintf(m_devices, "t,dev,role,class,tracking_system,model,serial,controller_type,connected\n");

    {
        std::ofstream info(m_sessionDir / "session.txt");
        std::time_t now = std::time(nullptr);
        char buf[64] = {};
        std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", std::localtime(&now));
        info << "Re-entry log\n";
        info << "started (local time): " << buf << "\n";
        info << "app: Space Calibrator Nova " << SPACECAL_VERSION_STRING << " + re-entry logger\n";
        info << "sample_rate_hz: " << sampleRate() << "\n";
        info << "min_absence_sec: " << settings.minAbsenceSec << "\n";
        info << "t columns are seconds since this session started.\n";
        info << "Positions are metres in the SteamVR standing universe (y up, -z forward). See docs/REENTRY_LOGGER.md.\n";
    }

    m_recording = true;
    m_sessionStart = currentTime;
    m_lastSample = -1e9;
    m_lastReferenceRow = -1e9;
    m_lastFlush = currentTime;
    m_poseRows = 0;
    m_devicesDirty = true;
    m_lastDeviceRefresh = -1e9;
    for (auto& d : m_devicesInfo)
        d = DeviceInfo {};
    m_analyzers.clear();
    m_headMax = 0.0;
    m_presenceSeen = false;
    m_lastActivity = vr::k_EDeviceActivityLevel_Unknown;
    m_headTracking = false;
    m_posesHidden = false;
    m_hasStandingZero = false;
    m_lastBoundary.clear();
    m_lastBoundaryCheck = -1e9;
    m_lastCalibrationKey.clear();
    m_lastCalibrationCheck = -1e9;
    for (auto& w : m_worldFromDriver)
        w.known = false;
    m_analysisSettings = AnalysisSettings {};
    m_analysisSettings.minAbsenceSec = settings.minAbsenceSec;

    LOG_INFO("Re-entry logger: recording to {}", m_sessionDir.string());
    logEvent(0.0, "recording_started", -1, m_sessionDir.filename().string());

    // without keepBefore it isn't known which ones are safe to delete
    if ((settings.deleteOld || settings.maxRecordings > 0) && !settings.keepBefore.empty()) {
        const std::string current = m_sessionDir.filename().string();
        for (const auto& dir : settings.deleteOld ? findOldRecordings(logsRoot(), current, settings.keepBefore) : findRecordingsBeyond(logsRoot(), current, settings.keepBefore, (size_t)settings.maxRecordings)) {
            LOG_INFO("Re-entry logger: deleting old recording {}", dir.filename().string());
            deleteRecording(dir);
        }
    }
}

void ReentryLogger::stopRecording()
{
    if (m_recording && m_events) {
        logEvent(std::max(m_lastSample, 0.0), "recording_stopped", -1, "");
    }
    for (FILE** f : { &m_poses, &m_events, &m_jumps, &m_devices, &m_boundary }) {
        if (*f) {
            std::fclose(*f);
            *f = nullptr;
        }
    }
    if (m_recording) {
        LOG_INFO("Re-entry logger: stopped, {} pose rows", m_poseRows);
    }
    m_recording = false;
}

void ReentryLogger::onDebuggingToggled(const double currentTime)
{
    saveSettings();
    if (settings.autoStart)
        startRecording(currentTime);
    else
        stopRecording();
}

void ReentryLogger::noteEvent(const std::string& type, const std::string& detail)
{
    if (m_recording)
        logEvent(std::max(m_lastSample, 0.0), type, -1, detail);
}

void ReentryLogger::logEvent(double t, const std::string& type, int device, const std::string& detail)
{
    if (m_events) {
        std::fprintf(m_events, "%.4f,%s,%s,%s,%s\n", t, wallClock().c_str(), type.c_str(), device >= 0 ? std::to_string(device).c_str() : "", csvSafe(detail).c_str());
    }
    std::string text = wallClock() + "  " + type;
    if (device >= 0)
        text += " [" + roleLabel((vr::TrackedDeviceIndex_t)device) + "]";
    if (!detail.empty())
        text += "  " + detail;
    m_recentEvents.push_back({ t, text });
    while (m_recentEvents.size() > k_MAX_RECENT_EVENTS)
        m_recentEvents.pop_front();
}

std::string ReentryLogger::roleLabel(vr::TrackedDeviceIndex_t index) const
{
    if (index >= vr::k_unMaxTrackedDeviceCount)
        return "?";
    const DeviceInfo& d = m_devicesInfo[index];
    switch (d.deviceClass) {
    case vr::TrackedDeviceClass_HMD:
        return "hmd";
    case vr::TrackedDeviceClass_Controller: {
        const auto role = VRState::getInstance()->getVrDevice(index).eControllerRole;
        if (role == vr::TrackedControllerRole_LeftHand)
            return "left_hand";
        if (role == vr::TrackedControllerRole_RightHand)
            return "right_hand";
        return "controller";
    }
    case vr::TrackedDeviceClass_GenericTracker: {
        // vive_tracker_waist, vive_tracker_left_foot, ... when a role is set in SteamVR's "Manage trackers"
        const std::string& ct = d.controllerType;
        for (const char* role : { "waist", "left_foot", "right_foot", "chest", "left_knee", "right_knee", "left_elbow", "right_elbow", "left_shoulder", "right_shoulder", "camera", "keyboard" }) {
            if (ct.find(role) != std::string::npos)
                return std::string("tracker_") + role;
        }
        return "tracker";
    }
    case vr::TrackedDeviceClass_TrackingReference:
        return "base_station";
    default:
        return "other";
    }
}

void ReentryLogger::refreshDevices(double t)
{
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        const VRDevice_t dev = VRState::getInstance()->getVrDevice(i);
        DeviceInfo info;
        info.connected = dev.bIsConnected;
        info.deviceClass = dev.eDeviceClass;
        info.trackingSystem = dev.szTrackingSystemId;
        info.model = dev.szModel;
        info.serial = dev.szSerial;
        if (dev.eDeviceClass != vr::TrackedDeviceClass_Invalid) {
            char buf[vr::k_unMaxPropertyStringSize] = {};
            vr::ETrackedPropertyError err = vr::TrackedProp_Success;
            vr::VRSystem()->GetStringTrackedDeviceProperty(i, vr::Prop_ControllerType_String, buf, sizeof(buf), &err);
            if (err == vr::TrackedProp_Success)
                info.controllerType = buf;
        }

        DeviceInfo& old = m_devicesInfo[i];
        const bool changed = old.connected != info.connected || old.deviceClass != info.deviceClass || old.serial != info.serial || old.controllerType != info.controllerType;
        if (!changed)
            continue;

        // a different physical device took this index: start its analysis from scratch
        if (old.serial != info.serial) {
            m_analyzers.erase(i);
            m_worldFromDriver[i].known = false;
        }
        old = info;

        if (info.deviceClass == vr::TrackedDeviceClass_Invalid)
            continue;
        const std::string role = roleLabel(i);
        std::fprintf(m_devices, "%.4f,%u,%s,%d,%s,%s,%s,%s,%d\n", t, i, role.c_str(), (int)info.deviceClass, csvSafe(info.trackingSystem).c_str(),
            csvSafe(info.model).c_str(), csvSafe(info.serial).c_str(), csvSafe(info.controllerType).c_str(), info.connected ? 1 : 0);
        logEvent(t, info.connected ? "device_connected" : "device_disconnected", (int)i, info.trackingSystem + " " + info.model + " " + info.serial);
    }
}

void ReentryLogger::onVrEvent(const vr::VREvent_t& event)
{
    if (!m_recording)
        return;
    if (event.eventType == vr::VREvent_TrackedDeviceActivated || event.eventType == vr::VREvent_TrackedDeviceDeactivated
        || event.eventType == vr::VREvent_TrackedDeviceUpdated || event.eventType == vr::VREvent_TrackedDeviceRoleChanged
        || event.eventType == vr::VREvent_Input_TrackerActivated) {
        m_devicesDirty = true;
    }
    if (!isInterestingEvent(event.eventType))
        return;
    const char* name = vr::VRSystem() ? vr::VRSystem()->GetEventTypeNameFromEnum((vr::EVREventType)event.eventType) : nullptr;
    const double t = m_lastSample > 0 ? m_lastSample : 0.0;
    const int dev = event.trackedDeviceIndex < vr::k_unMaxTrackedDeviceCount ? (int)event.trackedDeviceIndex : -1;
    logEvent(t, "steamvr_event", dev, name ? name : std::to_string(event.eventType));
}

void ReentryLogger::checkCalibrationChange(double t)
{
    if (t - m_lastCalibrationCheck < k_CALIBRATION_CHECK_INTERVAL_SEC)
        return;
    m_lastCalibrationCheck = t;
    auto* mgr = CalibrationManager::getInstance();
    std::ostringstream key;
    std::ostringstream transforms;
    bool anyContinuous = false;
    for (size_t i = 0; i < mgr->getCalibrationCount(); i++) {
        const auto& c = mgr->getCalibration(i);
        const Eigen::Vector3d euler = c.calibratedRotation.toRotationMatrix().canonicalEulerAngles(2, 1, 0) * k_RAD_TO_DEG;
        char buf[256];
        std::snprintf(buf, sizeof(buf), "#%zu %s active=%d continuous=%d pos=(%.4f %.4f %.4f) ypr=(%.3f %.3f %.3f) scale=%.5f; ", i, c.targetDevice.trackingSystem.c_str(), c.isActive ? 1 : 0,
            c.isContinuousCalibration() ? 1 : 0, c.calibratedTranslation.x(), c.calibratedTranslation.y(), c.calibratedTranslation.z(), euler[0], euler[1], euler[2], c.calibratedScale);
        key << buf;
        // turning the hold on or off moves the trackers just like a new calibration would
        key << "hold_stations=" << (c.isStationHoldActive() ? c.stationReferences.size() : 0) << "; ";
        transforms << c.isStationHoldActive() << " ";
        std::snprintf(buf, sizeof(buf), "%.4f %.4f %.4f %.3f %.3f %.3f %.5f; ", c.calibratedTranslation.x(), c.calibratedTranslation.y(), c.calibratedTranslation.z(), euler[0], euler[1], euler[2], c.calibratedScale);
        transforms << buf;
        anyContinuous |= c.isActive && c.isContinuousCalibration();
    }
    const std::string k = key.str();
    if (k == m_lastCalibrationKey)
        return;
    const bool first = m_lastCalibrationKey.empty();
    m_lastCalibrationKey = k;
    // Space Calibrator marks a calibration inactive whenever its tracker goes out of range, but the driver
    // keeps applying it. Only a change of the transform itself makes before and after incomparable.
    if (!first && transforms.str() != m_lastCalibrationTransforms)
        m_calibrationEpoch++;
    m_lastCalibrationTransforms = transforms.str();
    logEvent(t, first ? "calibration_at_start" : "calibration_changed", -1, k + (anyContinuous ? " WARNING continuous calibration is on" : ""));
}

void ReentryLogger::checkStandingZeroChange(double t)
{
    const vr::HmdMatrix34_t m = vr::VRSystem()->GetRawZeroPoseToStandingAbsoluteTrackingPose();
    if (m_hasStandingZero) {
        const Eigen::Vector3d dp = posFromMatrix(m) - posFromMatrix(m_lastStandingZero);
        const double angle = quatFromMatrix(m).angularDistance(quatFromMatrix(m_lastStandingZero));
        if (dp.norm() > k_STANDING_ZERO_JUMP_METERS || angle > k_WORLD_FROM_DRIVER_JUMP_RAD) {
            char buf[160];
            std::snprintf(buf, sizeof(buf), "moved (%.3f %.3f %.3f) m, rotated %.2f deg", dp.x(), dp.y(), dp.z(), angle * k_RAD_TO_DEG);
            logEvent(t, "standing_zero_changed", -1, buf);
        }
    }
    m_lastStandingZero = m;
    m_hasStandingZero = true;
}

// The room boundary and where it is in the headset's own space. When a sleep moves that space, comparing the two
// boundaries would give the exact move.
void ReentryLogger::checkBoundaryChange(double t)
{
    if (t - m_lastBoundaryCheck < k_BOUNDARY_INTERVAL_SEC || !vr::VRChaperoneSetup())
        return;
    m_lastBoundaryCheck = t;
    const uint64_t universe = vr::VRSystem()->GetUint64TrackedDeviceProperty(vr::k_unTrackedDeviceIndex_Hmd, vr::Prop_CurrentUniverseId_Uint64);
    std::string row = std::to_string(universe);
    const vr::HmdMatrix34_t m = vr::VRSystem()->GetRawZeroPoseToStandingAbsoluteTrackingPose();
    for (const auto& line : m.m)
        for (const float v : line)
            row += "," + fmtNum(v, 4);
    uint32_t count = 0;
    vr::VRChaperoneSetup()->GetLiveCollisionBoundsInfo(nullptr, &count);
    std::vector<vr::HmdQuad_t> quads(count);
    if (count > 0 && !vr::VRChaperoneSetup()->GetLiveCollisionBoundsInfo(quads.data(), &count))
        count = 0;
    quads.resize(std::min<size_t>(quads.size(), count));
    row += "," + std::to_string(quads.size()); // one wall each, this is where it starts
    for (const auto& q : quads)
        for (const float v : q.vCorners[0].v)
            row += "," + fmtNum(v, 3);
    if (row == m_lastBoundary)
        return;
    m_lastBoundary = row;
    std::fprintf(m_boundary, "%.4f,%s,%s\n", t, wallClock().c_str(), row.c_str());
}

void ReentryLogger::checkWorldFromDriverChange(double t)
{
    auto* mgr = CalibrationManager::getInstance();
    if (!mgr->getIpcClient().IsConnected())
        return;
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        const auto cls = m_devicesInfo[i].deviceClass;
        if (cls != vr::TrackedDeviceClass_HMD && cls != vr::TrackedDeviceClass_Controller && cls != vr::TrackedDeviceClass_GenericTracker)
            continue;
        const vr::DriverPose_t& p = mgr->m_poses[i];
        if (!p.poseIsValid)
            continue;
        const Eigen::Quaterniond rot(p.qWorldFromDriverRotation.w, p.qWorldFromDriverRotation.x, p.qWorldFromDriverRotation.y, p.qWorldFromDriverRotation.z);
        const Eigen::Vector3d trans(p.vecWorldFromDriverTranslation[0], p.vecWorldFromDriverTranslation[1], p.vecWorldFromDriverTranslation[2]);
        WorldFromDriver& w = m_worldFromDriver[i];
        if (w.known) {
            const double dp = (trans - w.trans).norm();
            const double da = rot.angularDistance(w.rot);
            if (dp > k_WORLD_FROM_DRIVER_JUMP_METERS || da > k_WORLD_FROM_DRIVER_JUMP_RAD) {
                char buf[160];
                std::snprintf(buf, sizeof(buf), "%s moved %.3f m, rotated %.2f deg", m_devicesInfo[i].trackingSystem.c_str(), dp, da * k_RAD_TO_DEG);
                logEvent(t, "world_from_driver_jump", (int)i, buf);
            }
        }
        w.known = true;
        w.rot = rot;
        w.trans = trans;
    }
}

void ReentryLogger::writePoseRows(double t, const vr::TrackedDevicePose_t* finalPoses, bool includeReferences)
{
    auto* mgr = CalibrationManager::getInstance();
    const bool haveRaw = mgr->getIpcClient().IsConnected();
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        const DeviceInfo& d = m_devicesInfo[i];
        const bool isBody = d.deviceClass == vr::TrackedDeviceClass_HMD || d.deviceClass == vr::TrackedDeviceClass_Controller || d.deviceClass == vr::TrackedDeviceClass_GenericTracker;
        const bool isRef = d.deviceClass == vr::TrackedDeviceClass_TrackingReference;
        if (!(isBody || (isRef && includeReferences)) || !d.connected)
            continue;

        const vr::TrackedDevicePose_t& fp = finalPoses[i];
        const Eigen::Vector3d p = posFromMatrix(fp.mDeviceToAbsoluteTracking);
        const Eigen::Quaterniond q = quatFromMatrix(fp.mDeviceToAbsoluteTracking);
        std::fprintf(m_poses, "%.4f,%u,%s,%d,%d,%d,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f", t, i, roleLabel(i).c_str(), fp.bDeviceIsConnected ? 1 : 0, fp.bPoseIsValid ? 1 : 0,
            (int)fp.eTrackingResult, p.x(), p.y(), p.z(), q.w(), q.x(), q.y(), q.z());
        if (haveRaw) {
            const vr::DriverPose_t& r = mgr->m_poses[i];
            std::fprintf(m_poses, ",%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f\n", r.vecPosition[0], r.vecPosition[1], r.vecPosition[2], r.qRotation.w,
                r.qRotation.x, r.qRotation.y, r.qRotation.z, r.vecWorldFromDriverTranslation[0], r.vecWorldFromDriverTranslation[1], r.vecWorldFromDriverTranslation[2],
                r.qWorldFromDriverRotation.w, r.qWorldFromDriverRotation.x, r.qWorldFromDriverRotation.y, r.qWorldFromDriverRotation.z);
        } else {
            std::fprintf(m_poses, ",,,,,,,,,,,,,,\n");
        }
        m_poseRows++;
    }
}

void ReentryLogger::runAnalysis(double t, const vr::TrackedDevicePose_t* finalPoses)
{
    // headset presence (proximity sensor). If the headset never reports a user, we can't use it, so treat it as worn.
    const vr::EDeviceActivityLevel activity = vr::VRSystem()->GetTrackedDeviceActivityLevel(vr::k_unTrackedDeviceIndex_Hmd);
    if (activity != m_lastActivity) {
        logEvent(t, "headset_activity", (int)vr::k_unTrackedDeviceIndex_Hmd, activityName(activity));
        m_lastActivity = activity;
    }
    if (activity == vr::k_EDeviceActivityLevel_UserInteraction)
        m_presenceSeen = true;
    const bool present = !m_presenceSeen || activity == vr::k_EDeviceActivityLevel_UserInteraction;

    const vr::TrackedDevicePose_t& hp = finalPoses[vr::k_unTrackedDeviceIndex_Hmd];
    const bool headTracking = isFinalPoseTracking(hp);
    if (headTracking != m_headTracking) {
        logEvent(t, headTracking ? "headset_tracking_regained" : "headset_tracking_lost", (int)vr::k_unTrackedDeviceIndex_Hmd, "");
        m_headTracking = headTracking;
    }

    HeadSample head;
    head.t = t;
    head.valid = headTracking && present;
    head.pos = posFromMatrix(hp.mDeviceToAbsoluteTracking);
    head.rot = quatFromMatrix(hp.mDeviceToAbsoluteTracking);
    if (head.valid && head.pos.y() < 2.4) {
        m_headMax = std::max(m_headMax, head.pos.y());
    }

    bool anyHidden = false;
    std::vector<TrackerEvent> events;
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        if (m_devicesInfo[i].deviceClass != vr::TrackedDeviceClass_GenericTracker)
            continue;
        auto it = m_analyzers.find(i);
        if (it == m_analyzers.end()) {
            it = m_analyzers.emplace(i, TrackerAnalyzer(i, m_analysisSettings)).first;
        }
        TrackerSample s;
        s.valid = m_devicesInfo[i].connected && isFinalPoseTracking(finalPoses[i]);
        s.hidden = m_devicesInfo[i].connected && isFinalPoseHidden(finalPoses[i]);
        anyHidden |= s.hidden;
        s.pos = posFromMatrix(finalPoses[i].mDeviceToAbsoluteTracking);
        s.rot = quatFromMatrix(finalPoses[i].mDeviceToAbsoluteTracking);
        it->second.update(head, s, m_headMax, m_calibrationEpoch, events);
    }

    if (anyHidden != m_posesHidden) {
        logEvent(t, anyHidden ? "poses_hidden" : "poses_shown", -1, anyHidden ? "SteamVR is hiding tracker poses (keyboard open?)" : "");
        m_posesHidden = anyHidden;
    }

    for (const TrackerEvent& e : events) {
        std::string detail;
        if (e.type == TrackerEventType::Dropout || e.type == TrackerEventType::Regained) {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "absent %.2f s (result %d)", e.absenceSec, (int)finalPoses[e.trackerId].eTrackingResult);
            detail = buf;
        } else if (e.type == TrackerEventType::Lost) {
            detail = "result " + std::to_string((int)finalPoses[e.trackerId].eTrackingResult);
        } else if (e.type == TrackerEventType::JumpMeasured && e.jump) {
            const JumpMeasurement& j = *e.jump;
            char buf[200];
            std::snprintf(buf, sizeof(buf), "horizontal %s cm, height %s cm, yaw %s deg (walking %s deg)%s%s", fmtNum(j.calmHorizontal * 100.0, 1).c_str(), fmtNum(j.calmDy * 100.0, 1).c_str(),
                fmtNum(j.calmDyawDeg, 1).c_str(), fmtNum(j.walkDyawDeg, 1).c_str(), j.timedOut ? " [partial: timed out]" : "", j.calibrationChangedBetween ? " [calibration changed in between]" : "");
            detail = buf;
            writeJump(j);
            m_jumpHistory.push_back(j);
        }
        logEvent(e.t, toString(e.type), (int)e.trackerId, detail);
    }
}

void ReentryLogger::writeJump(const JumpMeasurement& j)
{
    auto age = [](const auto& snap, double ref) { return snap ? ref - snap->t : NAN; };
    auto delay = [](const auto& snap, double ref) { return snap ? snap->t - ref : NAN; };
    std::fprintf(m_jumps, "%.4f,%s,%u,%s,%.4f,%.4f,%.3f,%d,%d,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n", j.measuredAt, wallClock().c_str(), j.trackerId, roleLabel(j.trackerId).c_str(), j.lostAt,
        j.regainedAt, j.regainedAt - j.lostAt, j.timedOut ? 1 : 0, j.calibrationChangedBetween ? 1 : 0, fmtNum(j.calmDx, 4).c_str(), fmtNum(j.calmDy, 4).c_str(), fmtNum(j.calmDz, 4).c_str(),
        fmtNum(j.calmHorizontal, 4).c_str(), fmtNum(j.worldDx, 4).c_str(), fmtNum(j.worldDz, 4).c_str(), fmtNum(j.calmDyawDeg, 3).c_str(), fmtNum(j.walkDyawDeg, 3).c_str(),
        fmtNum(age(j.calmBefore, j.lostAt), 2).c_str(), fmtNum(delay(j.calmAfter, j.regainedAt), 2).c_str(), fmtNum(age(j.fitBefore, j.lostAt), 2).c_str(),
        fmtNum(delay(j.fitAfter, j.regainedAt), 2).c_str(), fmtNum(j.fitBefore ? j.fitBefore->rms : NAN, 4).c_str(), fmtNum(j.fitAfter ? j.fitAfter->rms : NAN, 4).c_str());
    std::fflush(m_jumps);
}

void ReentryLogger::tick(double currentTime)
{
    if (m_initialised)
        clearAfterTurningOff();
    if (!m_recording || !vr::VRSystem())
        return;

    const double t = currentTime - m_sessionStart;
    if (t - m_lastSample < 1.0 / sampleRate() - 1e-4)
        return;
    m_lastSample = t;

    // device info changes are usually announced by events, but re-check now and then in case one was missed
    if (m_devicesDirty || t - m_lastDeviceRefresh >= k_DEVICE_REFRESH_INTERVAL_SEC) {
        m_devicesDirty = false;
        m_lastDeviceRefresh = t;
        refreshDevices(t);
    }

    vr::TrackedDevicePose_t finalPoses[vr::k_unMaxTrackedDeviceCount] = {};
    vr::VRSystem()->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseStanding, 0.0f, finalPoses, vr::k_unMaxTrackedDeviceCount);

    checkCalibrationChange(t);
    checkStandingZeroChange(t);
    checkBoundaryChange(t);
    checkWorldFromDriverChange(t);

    const bool includeReferences = t - m_lastReferenceRow >= k_REFERENCE_ROW_INTERVAL_SEC;
    if (includeReferences)
        m_lastReferenceRow = t;
    writePoseRows(t, finalPoses, includeReferences);
    runAnalysis(t, finalPoses);

    if (currentTime - m_lastFlush >= k_FLUSH_INTERVAL_SEC) {
        m_lastFlush = currentTime;
        for (FILE* f : { m_poses, m_events, m_devices, m_boundary })
            std::fflush(f);
        if (std::ftell(m_poses) >= k_MAX_RECORDING_BYTES) {
            LOG_INFO("Re-entry logger: stopping, the recording is as large as it may get");
            logEvent(t, "size_limit_reached", -1, "");
            stopRecording();
        }
    }
}

// ---------------------------------------------------------------------------------------------
// UI page (desktop window and dashboard overlay). Plain English strings for now; this page is a
// developer tool for the alignment project, not a finished user feature.

void ReentryLogger::drawPage(double currentTime)
{
    ImGui::TextTitle("Re-entry logger (for debugging only)");
    ImGui::TextWrapped("This only helps track down problems, so it's safe to turn off. None of the fixes on the Tracking Fixes page depend on it. It's also fine to leave on: on the 16-core PC it was tested on, all of Space Calibrator used under 1%% of the processor while recording.");
    if (ImGui::Checkbox("Toggle debugging", &settings.autoStart)) {
        onDebuggingToggled(currentTime);
    }
    ImGui::Spacing();
    ImGui::TextWrapped("Records both tracking systems while you play, and measures how far the base-station trackers jump relative to the headset each time they lose tracking and come back.");
    ImGui::Spacing();

    auto* mgr = CalibrationManager::getInstance();
    bool anyContinuous = false;
    for (size_t i = 0; i < mgr->getCalibrationCount(); i++) {
        const auto& c = mgr->getCalibration(i);
        anyContinuous |= c.isActive && c.isContinuousCalibration();
    }
    if (anyContinuous) {
        ImGui::TextWrappedColored(ImVec4(0.92f, 0.8f, 0.55f, 1.0f), "Continuous calibration is on. It keeps moving the offset, which hides the jumps we want to measure. Turn it off while logging.");
    }
    if (!mgr->getIpcClient().IsConnected()) {
        ImGui::TextWrappedColored(ImVec4(0.92f, 0.8f, 0.55f, 1.0f), "The Space Calibrator driver isn't connected, so raw driver poses are missing from the log. Final poses and jump measurements still work.");
    }

    if (m_recording) {
        if (ImGui::Button("Stop recording")) {
            stopRecording();
        }
        if (m_recording) {
            const double t = currentTime - m_sessionStart;
            ImGui::SameLine();
            ImGui::Text("Recording for %02d:%02d:%02d, %llu pose rows", (int)(t / 3600), (int)std::fmod(t / 60, 60), (int)std::fmod(t, 60), (unsigned long long)m_poseRows);
        }
    } else {
        if (ImGui::Button("Start recording")) {
            startRecording(currentTime);
        }
        ImGui::SameLine();
        ImGui::TextUnformatted("Not recording");
    }
    ImGui::SameLine();
    if (ImGui::Button("Open log folder")) {
        std::error_code ec;
        std::filesystem::create_directories(logsRoot(), ec);
        platform::launchDirInFileBrowser(m_sessionDir.empty() ? logsRoot() : m_sessionDir);
    }

    bool changed = false;
    ImGui::SetNextItemWidth(200.0f);
    if (ImGui::SliderInt("Samples per second", &settings.sampleRateHz, 5, 90)) {
        settings.lowerRateLater = false;
        m_sessionMinRateHz = 0;
        changed = true;
    }
    ImGui::SetNextItemWidth(200.0f);
    float minAbsence = (float)settings.minAbsenceSec;
    if (ImGui::SliderFloat("Seconds lost before it counts as a re-entry", &minAbsence, 0.5f, 15.0f, "%.1f s")) {
        settings.minAbsenceSec = minAbsence;
        changed = true;
    }
    if (changed) {
        saveSettings();
    }
    if (m_recording && settings.minAbsenceSec != m_analysisSettings.minAbsenceSec) {
        ImGui::TextDisabled("The re-entry threshold applies from the next recording.");
    }

    if (!m_recording) {
        return;
    }

    ImGui::SeparatorText("Live");
    const double now = currentTime - m_sessionStart;
    ImGui::Text("Headset: %s, %s. Tallest head height so far: %.2f m", m_headTracking ? "tracking" : "not tracking", activityName(m_lastActivity), m_headMax);

    if (ImGui::BeginTable("reentry_trackers", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupColumn("Tracker");
        ImGui::TableSetupColumn("Serial");
        ImGui::TableSetupColumn("Status");
        ImGui::TableSetupColumn("Dropouts / min");
        ImGui::TableSetupColumn("Walking yaw error");
        ImGui::TableHeadersRow();
        for (const auto& [index, analyzer] : m_analyzers) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(roleLabel(index).c_str());
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(m_devicesInfo[index].serial.c_str());
            ImGui::TableNextColumn();
            if (!analyzer.isTracking())
                ImGui::TextUnformatted("lost");
            else if (analyzer.isWaitingForAfter())
                ImGui::TextUnformatted("back, measuring (stand still, then walk)");
            else
                ImGui::TextUnformatted("tracking");
            ImGui::TableNextColumn();
            ImGui::Text("%d", analyzer.dropoutsInLastMinute(now));
            ImGui::TableNextColumn();
            if (analyzer.lastFit())
                ImGui::Text("%.1f deg (%.0f s ago)", analyzer.lastFit()->yaw * k_RAD_TO_DEG, now - analyzer.lastFit()->t);
            else
                ImGui::TextDisabled("walk around");
        }
        ImGui::EndTable();
    }

    ImGui::SeparatorText("Re-entry jumps this session");
    if (m_jumpHistory.empty()) {
        ImGui::TextWrapped("None yet. Leave base-station coverage for a few seconds and come back, then stand still for a moment and walk a few steps.");
    } else {
        if (ImGui::BeginTable("reentry_jumps", 7, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupColumn("Tracker");
            ImGui::TableSetupColumn("Away");
            ImGui::TableSetupColumn("Horizontal");
            ImGui::TableSetupColumn("Height");
            ImGui::TableSetupColumn("Yaw (standing)");
            ImGui::TableSetupColumn("Yaw (walking)");
            ImGui::TableSetupColumn("Notes");
            ImGui::TableHeadersRow();
            for (auto it = m_jumpHistory.rbegin(); it != m_jumpHistory.rend(); ++it) {
                const JumpMeasurement& j = *it;
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(roleLabel(j.trackerId).c_str());
                ImGui::TableNextColumn();
                ImGui::Text("%.0f s", j.regainedAt - j.lostAt);
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(std::isnan(j.calmHorizontal) ? "-" : (fmtNum(j.calmHorizontal * 100.0, 1) + " cm").c_str());
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(std::isnan(j.calmDy) ? "-" : (fmtNum(j.calmDy * 100.0, 1) + " cm").c_str());
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(std::isnan(j.calmDyawDeg) ? "-" : (fmtNum(j.calmDyawDeg, 1) + " deg").c_str());
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(std::isnan(j.walkDyawDeg) ? "-" : (fmtNum(j.walkDyawDeg, 1) + " deg").c_str());
                ImGui::TableNextColumn();
                std::string notes;
                if (j.timedOut)
                    notes += "partial ";
                if (j.calibrationChangedBetween)
                    notes += "recalibrated ";
                if (j.noMatchingStance)
                    notes += "never stood the same way before and after ";
                else if (!j.calmBefore)
                    notes += "no 'before' snapshot ";
                ImGui::TextUnformatted(notes.c_str());
            }
            ImGui::EndTable();
        }

        // quick consistency read: is the jump about the same every time? (world axes, so facing doesn't matter)
        std::vector<const JumpMeasurement*> usable;
        for (const auto& j : m_jumpHistory) {
            if (!std::isnan(j.worldDx) && !j.calibrationChangedBetween)
                usable.push_back(&j);
        }
        if (usable.size() >= 3) {
            auto sd = [&](auto get) {
                double mean = 0.0;
                for (auto* j : usable)
                    mean += get(*j);
                mean /= (double)usable.size();
                double var = 0.0;
                for (auto* j : usable)
                    var += (get(*j) - mean) * (get(*j) - mean);
                return std::sqrt(var / (double)(usable.size() - 1));
            };
            const double sdX = sd([](const JumpMeasurement& j) { return j.worldDx; });
            const double sdZ = sd([](const JumpMeasurement& j) { return j.worldDz; });
            const double sdY = sd([](const JumpMeasurement& j) { return j.calmDy; });
            const double sdYaw = sd([](const JumpMeasurement& j) { return j.calmDyawDeg; });
            ImGui::Text("Spread across %zu measurements: %.1f cm sideways, %.1f cm height, %.1f deg yaw", usable.size(), std::hypot(sdX, sdZ) * 100.0, sdY * 100.0, sdYaw);
            if (std::hypot(sdX, sdZ) < 0.05 && sdYaw < 3.0)
                ImGui::TextWrapped("The jumps look consistent so far. A saved offset applied on re-entry might be enough.");
            else
                ImGui::TextWrapped("The jumps vary from one re-entry to the next, so a single saved offset won't cover them.");
        } else {
            ImGui::TextDisabled("Need at least 3 complete measurements to judge whether the jump is consistent.");
        }
    }

    ImGui::SeparatorText("Recent events");
    for (auto it = m_recentEvents.rbegin(); it != m_recentEvents.rend(); ++it) {
        ImGui::TextUnformatted(it->text.c_str());
    }
}

}
