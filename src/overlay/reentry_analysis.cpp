#include "reentry_analysis.h"

#include <algorithm>
#include <cmath>

namespace spacecal::reentry {

namespace {
    constexpr double k_PI = 3.14159265358979323846;
    constexpr double k_RAD_TO_DEG = 180.0 / k_PI;
    constexpr double k_MAX_SAMPLE_GAP_SEC = 0.5; // a longer gap between samples breaks calm/walk windows
    constexpr double k_SPEED_BASELINE_SEC = 0.25; // speeds are measured over this span
    constexpr size_t k_MAX_CALM_HISTORY = 300;

    double horizontalDistance(const Eigen::Vector3d& a, const Eigen::Vector3d& b)
    {
        return std::hypot(a.x() - b.x(), a.z() - b.z());
    }

    // mean of angles on the circle
    double circularMean(double sumSin, double sumCos)
    {
        return std::atan2(sumSin, sumCos);
    }

    double median(std::vector<double> v)
    {
        std::sort(v.begin(), v.end());
        const size_t n = v.size();
        return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
    }
}

double wrapAngle(double a)
{
    a = std::fmod(a + k_PI, 2.0 * k_PI);
    if (a < 0)
        a += 2.0 * k_PI;
    return a - k_PI;
}

double yawOfDirection(const Eigen::Vector3d& dir)
{
    // rotateYaw((0,0,-1), yaw) = (-sin(yaw), 0, -cos(yaw))
    return std::atan2(-dir.x(), -dir.z());
}

Eigen::Vector3d rotateYaw(const Eigen::Vector3d& v, double yaw)
{
    const double c = std::cos(yaw), s = std::sin(yaw);
    return Eigen::Vector3d(c * v.x() + s * v.z(), v.y(), -s * v.x() + c * v.z());
}

static Eigen::Vector3d localAxisVector(int localAxis)
{
    switch (localAxis) {
    case 0:
        return Eigen::Vector3d::UnitX();
    case 1:
        return Eigen::Vector3d::UnitY();
    default:
        return -Eigen::Vector3d::UnitZ();
    }
}

double yawFromRotation(const Eigen::Quaterniond& q, int localAxis)
{
    return yawOfDirection(q * localAxisVector(localAxis));
}

int mostHorizontalAxis(const Eigen::Quaterniond& q)
{
    int best = 2;
    double bestVertical = 2.0;
    for (int axis = 0; axis < 3; axis++) {
        const double vertical = std::abs((q * localAxisVector(axis)).y());
        if (vertical < bestVertical) {
            bestVertical = vertical;
            best = axis;
        }
    }
    return best;
}

bool fitYaw2D(const std::vector<Eigen::Vector3d>& from, const std::vector<Eigen::Vector3d>& to, double& yawOut, double& rmsOut)
{
    const size_t n = from.size();
    if (n < 3 || to.size() != n)
        return false;

    Eigen::Vector2d meanFrom = Eigen::Vector2d::Zero(), meanTo = Eigen::Vector2d::Zero();
    for (size_t i = 0; i < n; i++) {
        meanFrom += Eigen::Vector2d(from[i].x(), from[i].z());
        meanTo += Eigen::Vector2d(to[i].x(), to[i].z());
    }
    meanFrom /= (double)n;
    meanTo /= (double)n;

    // maximise sum(b . Ry(theta) a); Ry maps (x, z) -> (c x + s z, -s x + c z)
    double C = 0.0, S = 0.0, spreadFrom = 0.0, spreadTo = 0.0;
    for (size_t i = 0; i < n; i++) {
        const Eigen::Vector2d a = Eigen::Vector2d(from[i].x(), from[i].z()) - meanFrom;
        const Eigen::Vector2d b = Eigen::Vector2d(to[i].x(), to[i].z()) - meanTo;
        C += a.x() * b.x() + a.y() * b.y();
        S += a.y() * b.x() - a.x() * b.y();
        spreadFrom += a.squaredNorm();
        spreadTo += b.squaredNorm();
    }
    if (spreadFrom < 1e-6 || spreadTo < 1e-6)
        return false;

    const double yaw = std::atan2(S, C);
    double sq = 0.0;
    for (size_t i = 0; i < n; i++) {
        const Eigen::Vector3d a(from[i].x() - meanFrom.x(), 0.0, from[i].z() - meanFrom.y());
        const Eigen::Vector3d r = rotateYaw(a, yaw);
        const double dx = r.x() - (to[i].x() - meanTo.x());
        const double dz = r.z() - (to[i].z() - meanTo.y());
        sq += dx * dx + dz * dz;
    }
    yawOut = yaw;
    rmsOut = std::sqrt(sq / (double)n);
    return true;
}

int TrackerAnalyzer::dropoutsInLastMinute(double now) const
{
    return (int)std::count_if(m_dropoutTimes.begin(), m_dropoutTimes.end(), [now](double t) { return now - t <= 60.0; });
}

void TrackerAnalyzer::update(const HeadSample& head, const TrackerSample& tracker, double standingHeadMax, uint32_t calibrationEpoch, std::vector<TrackerEvent>& eventsOut)
{
    const double t = head.t;

    // tracking state transitions. A hidden tracker keeps whatever state it had.
    if (tracker.hidden) {
    } else if (tracker.valid && !m_tracking) {
        if (m_everTracked) {
            const double absence = t - m_lostAt;
            if (absence >= m_settings.minAbsenceSec) {
                if (m_pending) {
                    // the previous re-entry never got its "after" measurement; record it as timed out
                    finishPending(t, true, eventsOut);
                }
                eventsOut.push_back({ .type = TrackerEventType::Regained, .trackerId = m_id, .t = t, .absenceSec = absence });
                JumpMeasurement jm;
                jm.trackerId = m_id;
                jm.lostAt = m_lostAt;
                jm.regainedAt = t;
                jm.fitBefore = m_lastFit;
                m_pending = jm;
                // anything measured before this jump must not serve as the "before" of the next re-entry
                m_beforeCandidates = std::move(m_calmHistory);
                m_calmHistory.clear();
                m_lastCalm.reset();
                m_lastFit.reset();
            } else {
                eventsOut.push_back({ .type = TrackerEventType::Dropout, .trackerId = m_id, .t = t, .absenceSec = absence });
                m_dropoutTimes.push_back(t);
            }
        }
        m_tracking = true;
        m_everTracked = true;
        m_calmWindow.clear();
        m_path.clear();
        m_speedWindow.clear();
    } else if (!tracker.valid && m_tracking) {
        eventsOut.push_back({ .type = TrackerEventType::Lost, .trackerId = m_id, .t = t });
        m_tracking = false;
        m_lostAt = t;
        m_calmWindow.clear();
        m_path.clear();
        m_speedWindow.clear();
    }

    while (!m_dropoutTimes.empty() && t - m_dropoutTimes.front() > 60.0) {
        m_dropoutTimes.pop_front();
    }

    if (m_tracking && head.valid && !tracker.hidden) {
        updateCalm(head, tracker, standingHeadMax, calibrationEpoch);
        updateFit(head, tracker, calibrationEpoch);
    } else {
        // the head is off, or the tracker is lost or hidden: any calm or walking window is broken
        m_calmWindow.clear();
        m_path.clear();
        m_speedWindow.clear();
    }

    if (m_pending) {
        if (!m_pending->calmAfter && m_lastCalm && m_lastCalm->t > m_pending->regainedAt) {
            if (auto before = matchStance(*m_lastCalm)) {
                m_pending->calmBefore = before;
                m_pending->calmAfter = m_lastCalm;
                m_pending->noMatchingStance = false;
            } else if (!m_beforeCandidates.empty()) {
                m_pending->noMatchingStance = true; // keep waiting for one that matches
            }
        }
        if (!m_pending->fitAfter && m_lastFit && m_lastFit->t > m_pending->regainedAt) {
            m_pending->fitAfter = m_lastFit;
        }
        if (m_pending->calmAfter && m_pending->fitAfter) {
            finishPending(t, false, eventsOut);
        } else if (t - m_pending->regainedAt > m_settings.measureTimeoutSec) {
            finishPending(t, true, eventsOut);
        }
    }
}

void TrackerAnalyzer::updateCalm(const HeadSample& head, const TrackerSample& tracker, double standingHeadMax, uint32_t epoch)
{
    const double t = head.t;
    if (!m_speedWindow.empty() && t - m_speedWindow.back().t > k_MAX_SAMPLE_GAP_SEC) {
        m_speedWindow.clear();
    }
    m_speedWindow.push_back({ .t = t, .head = head.pos, .tracker = tracker.pos });
    while (m_speedWindow.size() > 2 && t - m_speedWindow[1].t >= k_SPEED_BASELINE_SEC) {
        m_speedWindow.pop_front();
    }

    bool calm = false;
    m_headSpeed = NAN;
    const double span = t - m_speedWindow.front().t;
    if (span >= 0.8 * k_SPEED_BASELINE_SEC) {
        const double headSpeed = horizontalDistance(head.pos, m_speedWindow.front().head) / span;
        m_headSpeed = headSpeed;
        const double trackerSpeed = (tracker.pos - m_speedWindow.front().tracker).norm() / span;
        // vertical head motion counts too: bending down is not calm
        const double headSpeed3D = (head.pos - m_speedWindow.front().head).norm() / span;
        calm = headSpeed3D <= m_settings.calmMaxHeadSpeed && trackerSpeed <= m_settings.calmMaxTrackerSpeed;
    }

    const bool standing = standingHeadMax >= m_settings.minStandingHeadHeight
        && head.pos.y() >= m_settings.standingHeadFraction * standingHeadMax
        && head.pos.y() - tracker.pos.y() >= m_settings.minHeadAboveTracker;

    if (!calm || !standing) {
        m_calmWindow.clear();
        return;
    }

    if (m_yawAxis < 0) {
        m_yawAxis = mostHorizontalAxis(tracker.rot);
    }

    const double headYaw = yawFromRotation(head.rot, 2);
    const double trackerYaw = yawFromRotation(tracker.rot, m_yawAxis);
    m_calmWindow.push_back({
        .t = t,
        .offsetHeadFrame = rotateYaw(tracker.pos - head.pos, -headYaw),
        .relYaw = wrapAngle(trackerYaw - headYaw),
        .headHeight = head.pos.y(),
        .headPitch = std::asin(std::clamp((head.rot * -Eigen::Vector3d::UnitZ()).y(), -1.0, 1.0)),
    });

    if (t - m_calmWindow.front().t < m_settings.calmDurationSec) {
        return;
    }

    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    double sumSin = 0.0, sumCos = 0.0, sumHeight = 0.0, sumPitch = 0.0;
    for (const auto& p : m_calmWindow) {
        sum += p.offsetHeadFrame;
        sumHeight += p.headHeight;
        sumPitch += p.headPitch;
        sumSin += std::sin(p.relYaw);
        sumCos += std::cos(p.relYaw);
    }
    m_lastCalm = CalmSnapshot {
        .t = t,
        .offsetHeadFrame = sum / (double)m_calmWindow.size(),
        .relYaw = circularMean(sumSin, sumCos),
        .headYaw = yawFromRotation(head.rot, 2),
        .headHeight = sumHeight / (double)m_calmWindow.size(),
        .headPitch = sumPitch / (double)m_calmWindow.size(),
        .headPos = head.pos,
        .calibrationEpoch = epoch,
    };
    m_calmHistory.push_back(*m_lastCalm);
    if (m_calmHistory.size() > k_MAX_CALM_HISTORY) {
        m_calmHistory.pop_front();
    }
    // start a fresh window so we get roughly one snapshot per calm period length
    m_calmWindow.clear();
}

// median of the latest "before" snapshots taken in the same stance as `after`, so one odd snapshot
// (a tracker still being put on, a foot held up) can't skew the result
std::optional<CalmSnapshot> TrackerAnalyzer::matchStance(const CalmSnapshot& after) const
{
    std::optional<CalmSnapshot> result;
    std::vector<double> xs, ys, zs, yaws;
    for (auto it = m_beforeCandidates.rbegin(); it != m_beforeCandidates.rend() && xs.size() < m_settings.stanceMaxBefore; ++it) {
        // never mix snapshots from before and after a recalibration
        if (it->calibrationEpoch != m_beforeCandidates.back().calibrationEpoch)
            break;
        if (std::abs(it->headHeight - after.headHeight) > m_settings.stanceMaxHeadHeightDiff
            || std::abs(it->headPitch - after.headPitch) * k_RAD_TO_DEG > m_settings.stanceMaxPitchDiffDeg)
            continue;
        if (!result)
            result = *it;
        xs.push_back(it->offsetHeadFrame.x());
        ys.push_back(it->offsetHeadFrame.y());
        zs.push_back(it->offsetHeadFrame.z());
        yaws.push_back(wrapAngle(it->relYaw - result->relYaw)); // relative to the first, so wrapping is harmless
    }
    if (result) {
        result->offsetHeadFrame = Eigen::Vector3d(median(xs), median(ys), median(zs));
        result->relYaw = wrapAngle(result->relYaw + median(yaws));
    }
    return result;
}

void TrackerAnalyzer::updateFit(const HeadSample& head, const TrackerSample& tracker, uint32_t epoch)
{
    const double t = head.t;
    // only fit on actual walking; standing still or turning on the spot moves the head and the tracker
    // differently (they are offset from each other on the body) and would bias the yaw
    if (std::isnan(m_headSpeed) || m_headSpeed < m_settings.fitMinHeadSpeed) {
        m_path.clear();
        return;
    }
    if (!m_path.empty() && t - m_path.back().t > k_MAX_SAMPLE_GAP_SEC) {
        m_path.clear();
    }
    m_path.push_back({ .t = t, .head = head.pos, .tracker = tracker.pos });
    while (!m_path.empty() && t - m_path.front().t > m_settings.fitWindowSec) {
        m_path.pop_front();
    }

    if (t - m_lastFitTime < m_settings.fitIntervalSec)
        return;
    if (m_path.size() < 5 || t - m_path.front().t < 0.9 * m_settings.fitWindowSec)
        return;
    m_lastFitTime = t;

    double headPath = 0.0;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < m_path.size(); i++) {
        if (i > 0)
            headPath += horizontalDistance(m_path[i].head, m_path[i - 1].head);
        mean += m_path[i].head;
    }
    mean /= (double)m_path.size();
    double spreadSq = 0.0;
    for (const auto& p : m_path) {
        const double d = horizontalDistance(p.head, mean);
        spreadSq += d * d;
    }
    const double spread = std::sqrt(spreadSq / (double)m_path.size());
    if (headPath < m_settings.fitMinHeadPath || spread < m_settings.fitMinSpread)
        return;

    std::vector<Eigen::Vector3d> from, to;
    from.reserve(m_path.size());
    to.reserve(m_path.size());
    for (const auto& p : m_path) {
        // head path -> tracker path: the yaw is how far the base-station system is rotated relative to the headset's
        from.push_back(p.head);
        to.push_back(p.tracker);
    }
    double yaw = 0.0, rms = 0.0;
    if (!fitYaw2D(from, to, yaw, rms) || rms > m_settings.fitMaxRms)
        return;

    m_lastFit = WalkFit { .t = t, .yaw = yaw, .rms = rms, .headPath = headPath, .calibrationEpoch = epoch };
}

void TrackerAnalyzer::finishPending(double now, bool timedOut, std::vector<TrackerEvent>& eventsOut)
{
    JumpMeasurement jm = *m_pending;
    m_pending.reset();
    jm.measuredAt = now;
    jm.timedOut = timedOut;

    if (jm.calmBefore && jm.calmAfter) {
        const Eigen::Vector3d d = jm.calmAfter->offsetHeadFrame - jm.calmBefore->offsetHeadFrame;
        jm.calmDx = d.x();
        jm.calmDy = d.y();
        jm.calmDz = d.z();
        jm.calmHorizontal = std::hypot(d.x(), d.z());
        const Eigen::Vector3d w = rotateYaw(d, jm.calmAfter->headYaw);
        jm.worldDx = w.x();
        jm.worldDz = w.z();
        jm.calmDyawDeg = wrapAngle(jm.calmAfter->relYaw - jm.calmBefore->relYaw) * k_RAD_TO_DEG;
        if (jm.calmAfter->calibrationEpoch != jm.calmBefore->calibrationEpoch)
            jm.calibrationChangedBetween = true;
    }
    if (jm.fitBefore && jm.fitAfter) {
        jm.walkDyawDeg = wrapAngle(jm.fitAfter->yaw - jm.fitBefore->yaw) * k_RAD_TO_DEG;
        if (jm.fitAfter->calibrationEpoch != jm.fitBefore->calibrationEpoch)
            jm.calibrationChangedBetween = true;
    }

    eventsOut.push_back({ .type = TrackerEventType::JumpMeasured, .trackerId = m_id, .t = now, .absenceSec = jm.regainedAt - jm.lostAt, .jump = jm });
}

const char* toString(TrackerEventType type)
{
    switch (type) {
    case TrackerEventType::Lost:
        return "tracking_lost";
    case TrackerEventType::Dropout:
        return "dropout";
    case TrackerEventType::Regained:
        return "reentry";
    case TrackerEventType::JumpMeasured:
        return "jump_measured";
    }
    return "unknown";
}

}
