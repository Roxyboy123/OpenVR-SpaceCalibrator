#pragma once

// Re-entry analysis: pure geometry, no OpenVR, so it can be unit tested on its own.
//
// It watches the headset (from the headset's own tracking system, e.g. the Steam Frame) and
// each body tracker (from SteamVR base-station tracking), and measures how much the alignment
// between the two systems changed when a tracker lost base-station tracking for a while and
// then came back ("re-entry").
//
// All positions are in the same world space SteamVR apps see (standing universe, with the
// current Space Calibrator calibration applied). If the calibration stays fixed, any change in
// where a tracker sits relative to the head between "before" and "after" is the offset jump.
//
// Two independent estimates are produced for each re-entry:
//   1. Calm standing snapshot: while the user stands still and upright, record where the tracker
//      is relative to the head (position in the head's yaw frame, and yaw relative to head yaw).
//      Jump = first snapshot after re-entry minus the latest ones before the loss that were taken
//      in the same stance (same head height and gaze pitch). Bending or looking down moves the head
//      relative to the trackers, which would otherwise be mistaken for a jump.
//   2. Walking fit: over a few seconds of walking, the head's horizontal path and the tracker's
//      horizontal path should have the same shape. The yaw that best rotates the head path
//      onto the tracker path is the alignment yaw error. Jump = fit after minus fit before.
//
// Sign convention: every jump is reported as how far the base-station trackers moved relative to
// the head. The correction to apply is the opposite.

#include <Eigen/Dense>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace spacecal::reentry {

struct AnalysisSettings {
    double minAbsenceSec = 3.0; // a loss shorter than this is a dropout, not a re-entry
    double measureTimeoutSec = 180.0; // give up waiting for an "after" measurement after this long

    // calm standing snapshot
    double calmDurationSec = 1.0; // must be calm for this long
    double calmMaxHeadSpeed = 0.15; // m/s
    double calmMaxTrackerSpeed = 0.20; // m/s
    double standingHeadFraction = 0.85; // head must be at least this fraction of the tallest head height seen
    double minStandingHeadHeight = 1.0; // m; tallest head height must exceed this before anything counts as standing
    double minHeadAboveTracker = 0.30; // m; the head must be well above the tracker
    double stanceMaxHeadHeightDiff = 0.03; // m; before and after snapshots must have the head this close in height
    double stanceMaxPitchDiffDeg = 12.0; // and the gaze this close in pitch
    size_t stanceMaxBefore = 5; // take the median of up to this many matching "before" snapshots

    // walking fit
    double fitWindowSec = 3.0; // seconds of continuous walking needed
    double fitMinHeadSpeed = 0.30; // m/s; slower than this (standing, turning on the spot) breaks the walking window
    double fitMinHeadPath = 0.6; // m of horizontal head travel inside the window
    double fitMinSpread = 0.15; // m, RMS horizontal spread of the head path around its centre
    double fitMaxRms = 0.25; // m, residual after the fit; above this the fit is rejected
    double fitIntervalSec = 0.5; // how often to recompute the fit
};

// One tick of input for one body tracker, along with the head.
struct HeadSample {
    double t = 0.0;
    bool valid = false; // tracking OK and (if known) the user is wearing the headset
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
    Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
};

struct TrackerSample {
    bool valid = false; // base-station tracking OK (TrackingResult_Running_OK)
    bool hidden = false; // still tracking, but SteamVR is withholding the pose (its keyboard is open): neither a loss nor usable
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
    Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
};

struct CalmSnapshot {
    double t = 0.0;
    Eigen::Vector3d offsetHeadFrame = Eigen::Vector3d::Zero(); // tracker - head, rotated into head yaw frame
    double relYaw = 0.0; // tracker yaw - head yaw, wrapped to [-pi, pi]
    double headYaw = 0.0; // world yaw of the head at the snapshot
    double headHeight = 0.0; // mean head height over the snapshot
    double headPitch = 0.0; // mean gaze pitch over the snapshot, radians, up is positive
    Eigen::Vector3d headPos = Eigen::Vector3d::Zero(); // world position of the head at the snapshot
    uint32_t calibrationEpoch = 0;
};

struct WalkFit {
    double t = 0.0;
    double yaw = 0.0; // rotation (radians about +Y) that maps the head path onto the tracker path
    double rms = 0.0; // residual, metres
    double headPath = 0.0; // metres travelled by the head in the window
    uint32_t calibrationEpoch = 0;
};

struct JumpMeasurement {
    uint32_t trackerId = 0;
    double lostAt = 0.0;
    double regainedAt = 0.0;
    double measuredAt = 0.0;

    std::optional<CalmSnapshot> calmBefore, calmAfter;
    std::optional<WalkFit> fitBefore, fitAfter;

    // derived; NaN when not available
    double calmDx = NAN, calmDy = NAN, calmDz = NAN; // metres, in the head frame after re-entry (x right, z back)
    double calmHorizontal = NAN; // metres
    double worldDx = NAN, worldDz = NAN; // the same jump in world axes (what a saved world offset would have to undo)
    double calmDyawDeg = NAN;
    double walkDyawDeg = NAN;

    bool calibrationChangedBetween = false; // the user recalibrated in between: compare with care
    bool timedOut = false; // after-measurement never arrived
    bool noMatchingStance = false; // there were snapshots before and after, but never in the same stance
};

enum class TrackerEventType {
    Lost,
    Dropout, // regained after less than minAbsenceSec
    Regained, // regained after a real absence: a re-entry
    JumpMeasured,
};

struct TrackerEvent {
    TrackerEventType type = TrackerEventType::Lost;
    uint32_t trackerId = 0;
    double t = 0.0;
    double absenceSec = 0.0; // for Dropout / Regained
    std::optional<JumpMeasurement> jump; // for JumpMeasured
};

// wraps an angle to [-pi, pi]
double wrapAngle(double a);
// yaw (rotation about +Y) of a direction, measured so that rotating (0,0,-1) by yaw about +Y gives
// the direction's horizontal part. Matches rotateYaw() below.
double yawOfDirection(const Eigen::Vector3d& dir);
// yaw of a rotation, using the given local axis (0 = X, 1 = Y, 2 = -Z / forward)
double yawFromRotation(const Eigen::Quaterniond& q, int localAxis = 2);
// the local axis of q that lies closest to horizontal (most reliable for yaw)
int mostHorizontalAxis(const Eigen::Quaterniond& q);
// rotates v about +Y by yaw radians
Eigen::Vector3d rotateYaw(const Eigen::Vector3d& v, double yaw);
// best 2D rotation about +Y mapping centred path `from` onto centred path `to` (x/z only).
// Returns false if either path is degenerate. rmsOut is the residual after rotation + translation.
bool fitYaw2D(const std::vector<Eigen::Vector3d>& from, const std::vector<Eigen::Vector3d>& to, double& yawOut, double& rmsOut);

// Tracks one body tracker against the head.
class TrackerAnalyzer {
public:
    TrackerAnalyzer(uint32_t trackerId, const AnalysisSettings& settings)
        : m_id(trackerId)
        , m_settings(settings)
    {
    }

    // standingHeadMax: tallest head height seen so far this session (for the standing gate)
    void update(const HeadSample& head, const TrackerSample& tracker, double standingHeadMax, uint32_t calibrationEpoch, std::vector<TrackerEvent>& eventsOut);

    [[nodiscard]] bool isTracking() const { return m_tracking; }
    [[nodiscard]] uint32_t id() const { return m_id; }
    [[nodiscard]] int dropoutsInLastMinute(double now) const;
    [[nodiscard]] const std::optional<CalmSnapshot>& lastCalm() const { return m_lastCalm; }
    [[nodiscard]] const std::optional<WalkFit>& lastFit() const { return m_lastFit; }
    [[nodiscard]] bool isWaitingForAfter() const { return m_pending.has_value(); }

private:
    void updateCalm(const HeadSample& head, const TrackerSample& tracker, double standingHeadMax, uint32_t epoch);
    void updateFit(const HeadSample& head, const TrackerSample& tracker, uint32_t epoch);
    [[nodiscard]] std::optional<CalmSnapshot> matchStance(const CalmSnapshot& after) const;
    void finishPending(double now, bool timedOut, std::vector<TrackerEvent>& eventsOut);

    uint32_t m_id;
    AnalysisSettings m_settings;

    int m_yawAxis = -1; // tracker local axis used for yaw, chosen once per session
    bool m_tracking = false;
    bool m_everTracked = false;
    double m_lostAt = 0.0;

    // calm detection
    struct CalmPoint {
        double t;
        Eigen::Vector3d offsetHeadFrame;
        double relYaw;
        double headHeight;
        double headPitch;
    };
    std::deque<CalmPoint> m_calmWindow;
    // recent positions for speed estimates; speeds are taken over ~0.25 s so per-frame jitter doesn't count as motion
    struct SpeedPoint {
        double t;
        Eigen::Vector3d head;
        Eigen::Vector3d tracker;
    };
    std::deque<SpeedPoint> m_speedWindow;
    double m_headSpeed = 0.0; // horizontal, m/s, NaN until known

    // walking fit
    struct PathPoint {
        double t;
        Eigen::Vector3d head;
        Eigen::Vector3d tracker;
    };
    std::deque<PathPoint> m_path;
    double m_lastFitTime = -1e9;

    std::optional<CalmSnapshot> m_lastCalm;
    std::deque<CalmSnapshot> m_calmHistory; // since the last re-entry, oldest first
    std::deque<CalmSnapshot> m_beforeCandidates; // m_calmHistory as it was at the pending re-entry
    std::optional<WalkFit> m_lastFit;

    // a re-entry waiting for its "after" measurements
    std::optional<JumpMeasurement> m_pending;
    std::deque<double> m_dropoutTimes;
};

const char* toString(TrackerEventType type);

}
