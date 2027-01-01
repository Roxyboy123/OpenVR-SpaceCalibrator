#include "wake_realign.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <map>

namespace spacecal::wake {

namespace {
    constexpr double k_PI = 3.14159265358979323846;
    constexpr double k_DEG = k_PI / 180.0;

    // learning
    constexpr double k_LEARN_INTERVAL_SEC = 0.2;
    constexpr double k_LEARN_MEMORY_SEC = 600.0;
    constexpr double k_LEARN_MIN_SAMPLES = 240.0; // same as k_ENOUGH_SAMPLES
    constexpr double k_SITTING = 0.8; // how far the trackers are below the head, compared with standing
    constexpr int k_LEARN_STANDING_SAMPLES = 120;
    constexpr double k_MODEL_KEEP_INTERVAL_SEC = 30.0;
    constexpr double k_TALL = 0.8; // the share of the time they stand less tall than what counts as standing straight
    constexpr double k_NECK_DOWN_METERS = 0.09, k_NECK_BACK_METERS = 0.11; // from the headset to the top of the neck
    constexpr double k_TALL_BIN_METERS = 0.005;
    constexpr int k_TALL_FIRST_BIN = 44; // most of the room is for slouching
    constexpr int k_TALL_FAR_SAMPLES = 25; // in a row, 5 seconds or more
    constexpr double k_STRAIGHT_METERS = 0.05; // this close to standing straight counts as standing
    constexpr size_t k_MODELS_KEPT = 3;

    // sleeping
    constexpr double k_HEAD_LOST_SEC = 5.0; // counts as a sleep
    constexpr double k_HEAD_BACK_SEC = 2.0; // the headset can wake and doze off again

    // comparing room boundaries
    constexpr double k_ROOM_MIN_SIZE_METERS = 0.3;
    constexpr double k_ROOM_MAX_MISFIT_METERS = 0.02;
    constexpr double k_ROOM_SETTLE_SEC = 1.0;
    constexpr double k_ROOM_SAME_METERS = 0.005;
    constexpr double k_ROOM_SAME_TURN = 0.2 * k_DEG;
    constexpr int k_ROOM_AGREE_SAMPLES = 5;
    constexpr int k_ROOM_DISAGREE_SAMPLES = 50;
    constexpr double k_WORN_METERS = 0.35;
    constexpr double k_NEAR_BODY_METERS = 0.50; // when it doesn't know yet how they're worn
    constexpr double k_HAND_REACH_METERS = 0.90;
    constexpr double k_HAND_ABOVE_HEAD_METERS = 0.70;
    constexpr int k_RECENTER_SAMPLES = 10; // with the trackers on, at 10 a second
constexpr int k_RECENTER_MAX_SAMPLES = 100;
constexpr double k_RECENTER_CLEAR_METERS = 0.10; // how much nearer to the body one of the two has to put the trackers
constexpr double k_ROOM_GIVE_UP_SEC = 30.0;
    constexpr double k_ROOM_HEAD_START_SEC = 6.0; // a T-pose right after waking up shouldn't beat the exact answer

    // T-pose. generous on purpose, nobody holds a perfect one. distances scale with the head's height
    constexpr double k_POSE_HOLD_SEC = 1.5;
    constexpr double k_POSE_MIN_SPAN = 0.62;
    constexpr double k_POSE_MAX_HAND_DIFFERENCE = 0.20;
    constexpr double k_POSE_HAND_BELOW_HEAD = 0.38;
    constexpr double k_POSE_HAND_ABOVE_HEAD = 0.10;
    constexpr double k_POSE_MAX_OFF_CENTER = 0.22;
    constexpr double k_POSE_MAX_HEAD_TURN = 30.0 * k_DEG;
    constexpr double k_POSE_CHECK_SEC = 5.0; // of movement before it, to notice a head that's turned to the side
    constexpr double k_POSE_HEAD_SWAY_METERS = 0.10;
    constexpr double k_POSE_HAND_SWAY_METERS = 0.20;

    // the check after a walk-out
    constexpr double k_CHECK_GONE_SEC = 3.0;
    constexpr double k_CHECK_SAMPLE_SEC = 0.5;
    constexpr size_t k_CHECK_SAMPLES = 40; // 20 seconds of standing
    constexpr size_t k_CHECK_AGAIN_SAMPLES = 24;
    constexpr double k_CHECK_MIN_SAMPLES = 90.0; // of knowing how they're worn, 45 seconds
    constexpr double k_CHECK_MIN_HEIGHT = 0.93; // of standing upright
    constexpr double k_CHECK_MIN_HEIGHT_STRAIGHT_LEGS = 0.88; // the floor can be what's off
    constexpr double k_CHECK_MAX_LOOK = 20.0 * k_DEG;
    constexpr double k_CHECK_OFF_METERS = 0.09;
    constexpr double k_CHECK_MAX_DISAGREEMENT_METERS = 0.075;
    constexpr double k_CHECK_MAX_CHANGE_METERS = 0.06;
    constexpr double k_CHECK_MAX_HEIGHT_MISS_METERS = 0.20;
    constexpr double k_CHECK_TOO_LOW_METERS = 0.03;
    constexpr double k_CHECK_TOO_HIGH_METERS = 0.05; // slouching looks like that too, so it takes more
    constexpr double k_CHECK_MAX_HEIGHT_CHANGE_METERS = 0.03; // between the legs and the waist, and during the check
    constexpr double k_CHECK_MAX_OFF_HEIGHT_METERS = 0.40;
    constexpr double k_CHECK_ROOM_MARGIN_METERS = 0.015;
    constexpr double k_BEFORE_LOSS_KEEP_SEC = 1800.0;
    constexpr double k_BELOW_KNEE = 0.25; // of the height of the head
    constexpr double k_BELOW_HIP = 0.45;

    // a T-pose when something looks off
    constexpr double k_MANUAL_WINDOW_SEC = 300.0;
    constexpr double k_MANUAL_HOLD_SEC = 2.5;
    constexpr double k_MANUAL_SLIP_SEC = 0.5;
    constexpr double k_MANUAL_OFF_METERS = 0.075; // below this it's as likely to be the pose
    constexpr double k_MANUAL_MAX_DISAGREEMENT_METERS = 0.10;
    constexpr double k_MANUAL_MAX_HEIGHT_DISAGREEMENT_METERS = 0.05;
    constexpr double k_MANUAL_ROOM_MOVED_METERS = 0.02; // the floor or the room was set again. less than this is the headset by itself
    constexpr double k_MANUAL_ROOM_MOVED_TURN = 1.0 * k_DEG;

    // and what's kept of it for the next run
    constexpr double k_WORN_MIN_SAMPLES = 900.0; // 3 minutes
    constexpr double k_WORN_INTERVAL_SEC = 900.0;
    constexpr double k_WORN_WAIT_SEC = 600.0; // for the check to finish
    constexpr double k_WORN_MAX_CHANGE_METERS = 0.04;
    constexpr double k_WORN_MAX_SHAPE_CHANGE_METERS = 0.06; // in height, one tracker against another. worn ones stayed within 4.5 cm
    constexpr double k_WORN_SAME_HEIGHT = 0.10; // of standing upright. otherwise it's someone else, or they're sitting
    constexpr double k_WORN_MAX_SPREAD_METERS = 0.13; // compared with the head. one lying around changes a lot more
    constexpr double k_WORN_MAX_SPREAD_LEGS_METERS = 0.25;
    constexpr double k_WORN_MAX_OFF_METERS = 0.80;

    // undoing a jump. nobody moves their head this far this fast
    constexpr double k_JUMP_METERS = 0.25;
    constexpr double k_JUMP_METERS_PER_SEC = 3.0;
    constexpr double k_JUMP_TOGETHER_SEC = 2.0; // the headset and the room. SteamVR took 0.7 s once, and updates can be 0.5 s apart
    constexpr double k_JUMP_MAX_TILT = 2.0 * k_DEG; // both have a level floor

    // how far off the trackers have to be before a T-pose moves them. below this it's as likely to be the pose
    constexpr double k_OFF_METERS = 0.18;
    constexpr double k_SLIGHTLY_OFF_METERS = 0.10;
    constexpr double k_OFF_VERTICAL_METERS = 0.05;
    constexpr double k_OFF_TURN = 35.0 * k_DEG;
    constexpr double k_MAX_MISFIT_METERS = 0.50; // trackers that still don't fit aren't being worn
    constexpr double k_FLOOR_AGREES_METERS = 0.10;

    // refining
    constexpr double k_REFINE_SEC = 900.0;
    constexpr double k_REFINE_MIN_SEC = 30.0;
    constexpr double k_REFINE_SOLVE_INTERVAL_SEC = 5.0;
    constexpr double k_REFINE_METERS_PER_SEC = 0.01;
    constexpr double k_REFINE_TURN_PER_SEC = 0.5 * k_DEG;
    constexpr double k_REFINE_MIN_STEP_METERS = 0.002;
    constexpr double k_REFINE_MIN_STEP_TURN = 0.2 * k_DEG;
    constexpr double k_NOT_TURNED = 10.0 * k_DEG;
    constexpr double k_CHECK_SEC = 60.0; // of normal movement showing the trackers are fine

    constexpr double k_POSITION_NOISE_METERS = 0.08;
    constexpr double k_FACING_NOISE = 3.0 * k_DEG;
    constexpr double k_SAMPLES_PER_INDEPENDENT_SAMPLE = 30.0;

    // the turn from a few steps
    constexpr double k_WALK_LISTEN_SEC = 600.0; // after a start or a sleep
    constexpr double k_WALK_SEC = 8.0;
    constexpr double k_WALK_MAX_GAP_SEC = 1.2;
    constexpr double k_WALK_MIN_METERS = 0.30; // how far from the middle of the path, on average. about two steps out and back
    constexpr double k_WALK_AGREE = 0.99; // how well the two paths have to fit. waving a tracker about doesn't get close
    constexpr double k_WALK_NEARBY_METERS = 0.60;
    constexpr double k_WALK_MAX_STRETCH = 1.18; // one path can't be longer than the other
    constexpr double k_WALK_OFF_TURN = 12.0 * k_DEG; // a good calibration read up to 6 in the recordings, 8 with elbow trackers
    constexpr double k_WALK_TRACKERS_AGREE = 10.0 * k_DEG;

    // touching them with the controllers
    constexpr double k_TOUCH_HOLD_SEC = 2.0;
    constexpr double k_TOUCH_HOLD_WAIST_SEC = 3.0; // hands come to rest around the waist by accident too, mostly for less than this
    constexpr double k_TOUCH_MAX_GAP_SEC = 0.7;
    constexpr double k_TOUCH_STILL_METERS = 0.015; // against the tracker. hands that only hover move more than that
    constexpr double k_TOUCH_HELD_METERS = 0.001; // a hand is never this still. put down controllers don't move at all
    constexpr double k_TOUCH_MIN_APART_METERS = 0.15; // with a tracker in between. from the middle of a controller to the middle of a tracker is about 10 cm
    constexpr double k_TOUCH_MAX_APART_METERS = 0.30;
    constexpr double k_TOUCH_TOP_METERS = 0.07; // from the middle of a tracker to the middle of a controller on top of it. measured with trackers lying on the floor
    constexpr double k_TOUCH_FEET_MISFIT_METERS = 0.06;
    constexpr double k_TOUCH_FEET_MIN_APART_METERS = 0.12;
    constexpr double k_TOUCH_MAX_OFF_METERS = 0.30; // further than this they're more likely in the lap
    constexpr double k_TOUCH_OFF_METERS = 0.05;
    constexpr double k_TOUCH_OFF_HEIGHT_METERS = 0.10; // depends on which part of the controller touches
    constexpr double k_TOUCH_MAX_FROM_BODY_METERS = 0.18; // while standing, compared with how they're usually worn
    constexpr double k_TOUCH_MAX_FROM_VIEW = 110.0 * k_DEG; // not behind them, where the headset can't see the controllers. up to here they were tracked as well as in front
    constexpr double k_TOUCH_LET_GO_METERS = 0.05;

    double wrap(double a)
    {
        return std::atan2(std::sin(a), std::cos(a));
    }

    Eigen::Quaterniond turned(double yaw)
    {
        return Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitY()));
    }

    double horizontal(const Eigen::Vector3d& v)
    {
        return std::hypot(v.x(), v.z());
    }

    // yaw that turns +x into this direction
    double yawOf(const Eigen::Vector3d& right)
    {
        return std::atan2(-right.z(), right.x());
    }

    // the head's right hand side stays level when looking up or down, unlike its forward
    std::optional<double> headYaw(const Pose& head)
    {
        const Eigen::Vector3d right = head.rot * Eigen::Vector3d::UnitX();
        if (horizontal(right) < 0.9)
            return std::nullopt;
        return yawOf(right);
    }

    // How high the top of the neck is. The headset sits in front of it, so it goes up and down when only the head tilts.
    // Measured with two people on two kinds of headsets, and they came out the same
    double neckHeight(const Pose& head)
    {
        return (head.pos + head.rot * Eigen::Vector3d(0.0, -k_NECK_DOWN_METERS, k_NECK_BACK_METERS)).y();
    }

    // the part of a rotation that is about the vertical
    std::optional<double> twist(const Eigen::Quaterniond& q)
    {
        if (std::hypot(q.w(), q.y()) < 0.3)
            return std::nullopt;
        return wrap(2.0 * std::atan2(q.y(), q.w()));
    }
}

bool hasSize(const std::vector<Eigen::Vector3d>& room)
{
    return std::any_of(room.begin(), room.end(), [&](const auto& corner) { return horizontal(corner - room.front()) > k_ROOM_MIN_SIZE_METERS; });
}

static bool isCircle(const std::vector<Eigen::Vector3d>& room)
{
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    for (const auto& corner : room)
        center += corner / (double)room.size();
    const double radius = horizontal(room.front() - center);
    return std::all_of(room.begin(), room.end(), [&](const auto& corner) { return std::abs(horizontal(corner - center) - radius) < k_ROOM_MAX_MISFIT_METERS; });
}

void Realigner::TrackerModel::learnTall(const double below, const double forget)
{
    // how often it was how far below, in steps of half a centimeter. an average of the steps wouldn't do, as the first
    // minutes after calibrating have to be right already
    const int size = (int)tallCounts.size();
    int bin = (int)std::floor((below - tallLowest) / k_TALL_BIN_METERS);
    // Much further below than everything it has seen: worn somewhere else now, if it stays there. One moment like that
    // is a tracker that lost its place, and it comes back. Starting over at once would be wrong for good, as all that
    // follows would fall off the low end and count as slouching. So it takes a few seconds, and what it had is kept:
    // a tracker that was lost for longer finds it back the same way. Sitting or lying down is far off the low end too,
    // that never starts anything over
    const bool further = tallSamples > 0.0 && bin >= 2 * size;
    const int binBefore = tallBefore ? (int)std::floor((below - tallBefore->lowest) / k_TALL_BIN_METERS) : -1;
    const bool back = tallSamples > 0.0 && bin < -size && binBefore >= 0 && binBefore < size;
    if ((further || back) && ++tallFar < k_TALL_FAR_SAMPLES)
        return;
    tallFar = 0;
    if (back) {
        tall = tallBefore->tall;
        tallSamples = tallBefore->samples;
        tallLowest = tallBefore->lowest;
        tallCounts = tallBefore->counts;
        tallBefore.reset();
        bin = binBefore;
    } else if (tallSamples == 0.0 || further) {
        if (further)
            tallBefore = TallCount { tall, tallSamples, tallLowest, tallCounts };
        tallCounts.fill(0.f);
        tallSamples = 0.0;
        tallLowest = below - k_TALL_FIRST_BIN * k_TALL_BIN_METERS;
        bin = k_TALL_FIRST_BIN;
    }
    if (bin >= size) {
        // make room at the top. what falls off the low end stays counted there
        const int up = bin - size + 1;
        float fallen = 0.f;
        for (int i = 0; i < size; i++) {
            if (i < up)
                fallen += tallCounts[i];
            tallCounts[i] = i + up < size ? tallCounts[i + up] : 0.f;
        }
        tallCounts[0] += fallen;
        tallLowest += up * k_TALL_BIN_METERS;
        bin = (int)std::floor((below - tallLowest) / k_TALL_BIN_METERS);
    }
    bin = std::clamp(bin, 0, size - 1);
    tallSamples += 1.0;
    const auto keep = (float)(1.0 - forget);
    double total = 0.0;
    for (float& count : tallCounts)
        total += count *= keep;
    tallCounts[bin] += 1.f;
    total += 1.0;
    double left = k_TALL * total;
    for (int i = 0; i < size; i++) {
        if (left <= tallCounts[i] || i == size - 1) {
            tall = tallLowest + (i + std::clamp(left / std::max((double)tallCounts[i], 1e-9), 0.0, 1.0)) * k_TALL_BIN_METERS;
            break;
        }
        left -= tallCounts[i];
    }
}

void Realigner::reset()
{
    const Options kept = options;
    *this = Realigner {};
    options = kept;
}

void Realigner::forgetExceptWorn()
{
    Worn worn = std::move(m_worn);
    const bool unchecked = m_wornUnchecked;
    const bool walkArmed = m_walkArmed;
    const double walkUntil = m_walkUntil;
    reset();
    m_worn = std::move(worn);
    m_wornUnchecked = unchecked;
    m_walkArmed = walkArmed;
    m_walkUntil = walkUntil;
}

void Realigner::startWorn(Worn worn)
{
    m_worn = std::move(worn);
    if (!m_worn.fromNeck) {
        for (auto& [serial, offset] : m_worn.trackers)
            offset.y() += k_NECK_DOWN_METERS; // close enough to tell who's wearing what, not to compare heights
    }
    m_wornUnchecked = !m_worn.trackers.empty();
}

void Realigner::giveUp()
{
    forgetExceptWorn();
    m_gaveUp = true;
    m_event = Event::CannotTell;
}

void Realigner::startFrom(std::vector<Eigen::Vector3d> room, const uint64_t roomMap)
{
    reset();
    if (room.size() < 3 || !hasSize(room))
        return;
    m_room = std::move(room);
    m_roomMap = roomMap;
    m_startingUp = true;
    m_state = State::Asleep;
}

void Realigner::onSleep()
{
    if (m_state == State::Learning) {
        if (!m_olderModels.empty())
            m_model = m_olderModels.front().second;
        m_olderModels.clear();
    }
    m_state = State::Asleep;
    m_misses.clear();
    m_firstLook.reset();
    m_listenAfterWake = true;
    m_walkArmed = true;
    m_steps.clear();
    m_gaveUp = false;
    m_headBackSince = NAN;
    m_recent.clear();
    m_fit = {};
    m_roomMove.reset();
    m_roomMoveSince = NAN;
    m_moveBeforeRecenter.reset();
    forgetStaleRoom();
    m_roomAgrees = m_roomDisagrees = 0;
    m_roomUnknownSince = NAN;
}

bool Realigner::learnedEnough(const Model& model, const double samples)
{
    return std::any_of(model.begin(), model.end(), [&](const auto& m) { return m.second.samples >= samples; });
}

double Realigner::wantedUpdateInterval() const
{
    switch (m_state) {
    case State::Learning:
        return m_recent.empty() && m_touching.empty() ? 0.5 : 0.1; // arms out, or hands near the trackers
    case State::WaitingForPose:
        return 0.1;
    case State::Refining:
        return 0.2;
    default:
        return 0.5;
    }
}

bool Realigner::satBefore(const std::map<std::string, Eigen::Vector3d>& before, const std::map<std::string, Eigen::Vector3d>& now)
{
    // only the lowest ones tell. from the head, the chest is where it is while standing
    int lower = 0;
    double lowest = 0.0;
    for (const auto& [serial, offset] : now)
        lowest = std::min(lowest, offset.y());
    for (const auto& [serial, offset] : now) {
        if (offset.y() > k_SITTING * lowest)
            continue;
        const auto it = before.find(serial);
        if (it == before.end() || offset.y() > it->second.y() / k_SITTING)
            return false;
        lower++;
    }
    return lower >= 2;
}

void Realigner::learn(const Snapshot& now)
{
    if (!now.head || now.trackers.empty())
        return;
    const double elapsed = now.time - m_lastLearnTime;
    if (elapsed < k_LEARN_INTERVAL_SEC)
        return;
    m_lastLearnTime = now.time;

    // only from standing, or whatever is upright for this person
    const double height = now.head->pos.y() - now.floor;
    m_uprightHeight += (height > m_uprightHeight ? 0.05 : 0.0002) * (height - m_uprightHeight);
    const auto yaw = headYaw(*now.head);
    if (!yaw || height < 0.9 * m_uprightHeight)
        return;

    // someone who sat at first and then stands is worn differently, so start over once that lasts
    std::map<std::string, Eigen::Vector3d> before, current;
    for (const auto& [serial, m] : m_model)
        before[serial] = m.offset;
    for (const auto& [serial, pose] : now.trackers)
        current[serial] = pose.pos - now.head->pos;
    if (satBefore(before, current) && ++m_standingSamples >= k_LEARN_STANDING_SAMPLES) {
        m_model.clear();
        m_olderModels.clear();
        m_standingSamples = 0;
    }

    const Eigen::Quaterniond toHead = turned(-*yaw);
    const bool looksAhead = std::abs((now.head->rot * Eigen::Vector3d::UnitZ()).y()) < std::sin(k_CHECK_MAX_LOOK);
    const double step = std::isnan(elapsed) ? k_LEARN_INTERVAL_SEC : std::min(elapsed, 1.0);
    for (const auto& [serial, pose] : now.trackers) {
        TrackerModel& m = m_model[serial];
        if (looksAhead) {
            // people slouch a lot, but never stand taller than they are
            const double below = neckHeight(*now.head) - pose.pos.y();
            m.learnTall(below, step / k_LEARN_MEMORY_SEC);
            // the head's height above the floor says who's standing there, but only while the legs are straight
            if (below > m.tall - k_STRAIGHT_METERS) {
                m.standingSamples += 1.0;
                m.standing += std::max(1.0 / m.standingSamples, step / k_LEARN_MEMORY_SEC) * (height - m.standing);
            }
        }
        Eigen::Vector3d d = toHead * (pose.pos - now.head->pos) - m.offset;
        const double limit = 2.5 * std::sqrt(std::max(m.varHorizontal, 0.04 * 0.04));
        if (m.samples >= k_LEARN_MIN_SAMPLES && d.norm() > limit)
            d *= limit / d.norm();
        m.samples += 1.0;
        const double a = std::max(1.0 / m.samples, step / k_LEARN_MEMORY_SEC);
        m.offset += a * d;
        m.varHorizontal += a * (0.5 * (1.0 - a) * (d.x() * d.x() + d.z() * d.z()) - m.varHorizontal);
        m.varVertical += a * ((1.0 - a) * d.y() * d.y() - m.varVertical);
        if (const auto facing = twist(toHead * pose.rot)) {
            m.yawCos += a * (std::cos(*facing) - m.yawCos);
            m.yawSin += a * (std::sin(*facing) - m.yawSin);
        }
    }

    if (m_olderModels.empty() || now.time - m_olderModels.back().first >= k_MODEL_KEEP_INTERVAL_SEC) {
        m_olderModels.emplace_back(now.time, m_model);
        while (m_olderModels.size() > k_MODELS_KEPT)
            m_olderModels.pop_front();
    }
}

bool Realigner::isTPose(const Snapshot& s, const bool handsAreOff) const
{
    if (!s.head || !s.leftHand || !s.rightHand)
        return false;
    const auto yaw = headYaw(*s.head);
    if (!yaw)
        return false;
    // the height is clamped so a floor that's badly off can't make this impossible
    const double height = std::clamp(s.head->pos.y() - s.floor, 1.0, 2.0);
    const Eigen::Vector3d across = *s.rightHand - *s.leftHand;
    const double up = handsAreOff ? m_floorMoved : 0.0;
    const double left = s.leftHand->y() + up - s.head->pos.y();
    const double right = s.rightHand->y() + up - s.head->pos.y();
    return horizontal(across) > k_POSE_MIN_SPAN * height
        && std::abs(across.y()) < k_POSE_MAX_HAND_DIFFERENCE * height
        && std::min(left, right) > -k_POSE_HAND_BELOW_HEAD * height
        && std::max(left, right) < k_POSE_HAND_ABOVE_HEAD * height
        && (handsAreOff
            || (horizontal(0.5 * (*s.leftHand + *s.rightHand) - s.head->pos) < k_POSE_MAX_OFF_CENTER * height
                && std::abs(wrap(yawOf(across) - *yaw)) < k_POSE_MAX_HEAD_TURN));
}

std::optional<Snapshot> Realigner::poseFrom(const Snapshot& now, bool& handsAreOff) const
{
    // the headset's own controllers say more, but they can be lying around while others are held
    Snapshot pose = now;
    handsAreOff = !isTPose(now, false);
    if (handsAreOff) {
        pose.leftHand = now.leftHandWithTrackers;
        pose.rightHand = now.rightHandWithTrackers;
        if (!isTPose(pose, true))
            return std::nullopt;
    }
    return pose;
}

bool Realigner::isHeldStill(const double seconds) const
{
    if (m_recent.size() < 5 || m_recent.back().time - m_recent.front().time < seconds)
        return false;
    const Snapshot& last = m_recent.back();
    return std::all_of(m_recent.begin(), m_recent.end(), [&](const Snapshot& s) {
        if ((s.head->pos - last.head->pos).norm() > k_POSE_HEAD_SWAY_METERS || (*s.leftHand - *last.leftHand).norm() > k_POSE_HAND_SWAY_METERS || (*s.rightHand - *last.rightHand).norm() > k_POSE_HAND_SWAY_METERS)
            return false;
        // a tracker that just came back can still be settling
        return std::all_of(last.trackers.begin(), last.trackers.end(), [&](const auto& t) {
            const auto it = s.trackers.find(t.first);
            return it != s.trackers.end() && (it->second.pos - t.second.pos).norm() < k_POSE_HEAD_SWAY_METERS;
        });
    });
}

// `base` takes the trackers back to the calibration the fit is relative to, `guess` is the best answer so far
void Realigner::addToFit(Fit& fit, const Snapshot& now, const double bodyYaw, const Correction& base, const Correction& guess) const
{
    const Eigen::Quaterniond body = turned(bodyYaw);
    for (const auto& [serial, pose] : now.trackers) {
        const auto it = m_model.find(serial);
        if (it == m_model.end() || it->second.samples < k_LEARN_MIN_SAMPLES)
            continue;
        const TrackerModel& m = it->second;
        const Eigen::Vector3d from = base.apply(pose.pos);
        const Eigen::Vector3d to = now.head->pos + body * m.offset;
        const double miss = horizontal(guess.apply(from) - to) / k_POSITION_NOISE_METERS;
        // trackers that move a lot compared with the head say less. far off samples are the person, not the calibration
        const double w = k_POSITION_NOISE_METERS * k_POSITION_NOISE_METERS / (m.varHorizontal + 0.03 * 0.03) / (1.0 + miss * miss);
        fit.weight += w;
        fit.from += w * from;
        fit.to += w * to;
        // in the sense of a turn about +y
        fit.dot += w * (from.x() * to.x() + from.z() * to.z());
        fit.cross += w * (from.z() * to.x() - from.x() * to.z());
        fit.fromSquared += w * (from.x() * from.x() + from.z() * from.z());
        const double certainty = std::hypot(m.yawCos, m.yawSin);
        if (const auto facing = twist(turned(-bodyYaw + base.turn) * pose.rot); facing && certainty > 0.5) {
            const double spread = std::max(1.0 - certainty, 0.005);
            const double a = wrap(std::atan2(m.yawSin, m.yawCos) - *facing);
            fit.faceCos += std::cos(a) / spread;
            fit.faceSin += std::sin(a) / spread;
        }
    }
    if (std::isnan(fit.firstTime))
        fit.firstTime = now.time;
    fit.lastTime = now.time;
}

// horizontal only
std::optional<Correction> Realigner::solve(const Fit& fit) const
{
    if (fit.weight <= 0.0)
        return std::nullopt;
    const Eigen::Vector3d from = fit.from / fit.weight;
    const Eigen::Vector3d to = fit.to / fit.weight;
    const double dot = fit.dot - fit.weight * (from.x() * to.x() + from.z() * to.z());
    const double cross = fit.cross - fit.weight * (from.z() * to.x() - from.x() * to.z());
    double c = 0.0, s = 0.0;
    if (const double strength = std::hypot(dot, cross); strength > 1e-9) {
        const double info = strength / (k_POSITION_NOISE_METERS * k_POSITION_NOISE_METERS) / k_SAMPLES_PER_INDEPENDENT_SAMPLE;
        c += info * dot / strength;
        s += info * cross / strength;
    }
    if (const double strength = std::hypot(fit.faceCos, fit.faceSin); strength > 1e-9) {
        const double info = 1.0 / (k_FACING_NOISE * k_FACING_NOISE);
        c += info * fit.faceCos / strength;
        s += info * fit.faceSin / strength;
    }
    if (std::hypot(c, s) < 1e-9)
        return std::nullopt;
    Correction result;
    result.turn = std::atan2(s, c);
    result.shift = to - result.rotation() * from;
    result.shift.y() = 0.0;
    return result;
}

Eigen::Vector3d Realigner::trackerCenter(const Snapshot& now) const
{
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    double weight = 0.0;
    for (const auto& [serial, pose] : now.trackers) {
        const auto it = m_model.find(serial);
        if (it == m_model.end() || it->second.samples < k_LEARN_MIN_SAMPLES)
            continue;
        const double w = 1.0 / (it->second.varHorizontal + 0.03 * 0.03);
        sum += w * pose.pos;
        weight += w;
    }
    return weight > 0.0 ? Eigen::Vector3d(sum / weight) : now.head->pos;
}

std::optional<Correction> Realigner::solveTPose() const
{
    const auto bodyYaw = [this](const Snapshot& s) {
        if (m_recentHandsAreOff)
            return *headYaw(*s.head);
        // the arms and the head each give the direction, neither exactly. the arms are better at it
        const double head = *headYaw(*s.head);
        return head + 0.75 * wrap(yawOf(*s.rightHand - *s.leftHand) - head);
    };

    std::optional<Correction> result;
    for (int pass = 0; pass < 3; pass++) {
        // the first pass can't tell which trackers are far off, so it trusts none of them less for it
        Fit fit;
        for (const Snapshot& s : m_recent) {
            if (pass == 0) {
                Fit one;
                addToFit(one, s, bodyYaw(s), {}, {});
                const auto facing = std::atan2(one.faceSin, one.faceCos);
                Correction start;
                start.turn = one.faceCos == 0.0 && one.faceSin == 0.0 ? 0.0 : facing;
                // line up the steadiest tracker
                const TrackerModel* best = nullptr;
                for (const auto& [serial, pose] : s.trackers) {
                    const auto it = m_model.find(serial);
                    if (it == m_model.end() || it->second.samples < k_LEARN_MIN_SAMPLES || (best && best->varHorizontal <= it->second.varHorizontal))
                        continue;
                    best = &it->second;
                    start.shift = s.head->pos + turned(bodyYaw(s)) * best->offset - start.rotation() * pose.pos;
                }
                if (!best)
                    return std::nullopt;
                addToFit(fit, s, bodyYaw(s), {}, start);
            } else {
                addToFit(fit, s, bodyYaw(s), {}, *result);
            }
        }
        result = solve(fit);
        if (!result)
            return std::nullopt;
    }

    // height: how far the floor moved is exact, as long as it agrees with the body
    double up = 0.0, weight = 0.0;
    const Snapshot& last = m_recent.back();
    for (const auto& [serial, pose] : last.trackers) {
        const auto it = m_model.find(serial);
        if (it == m_model.end() || it->second.samples < k_LEARN_MIN_SAMPLES)
            continue;
        const double w = 1.0 / (it->second.varVertical + 0.02 * 0.02);
        up += w * (last.head->pos.y() + it->second.offset.y() - pose.pos.y());
        weight += w;
    }
    up /= weight;
    result->shift.y() = std::abs(up - m_floorMoved) < k_FLOOR_AGREES_METERS ? m_floorMoved : up;

    // if it still doesn't look like a person wearing the trackers, leave them alone
    for (const auto& [serial, pose] : last.trackers) {
        const auto it = m_model.find(serial);
        if (it == m_model.end() || it->second.samples < k_LEARN_MIN_SAMPLES)
            continue;
        const Eigen::Vector3d expected = last.head->pos + turned(bodyYaw(last)) * it->second.offset;
        if ((result->apply(pose.pos) - expected).norm() > k_MAX_MISFIT_METERS)
            return std::nullopt;
    }
    if (m_recentHandsAreOff) {
        // now it can tell where the hands really are
        Snapshot moved = last;
        moved.leftHand = result->apply(*last.leftHand);
        moved.rightHand = result->apply(*last.rightHand);
        if (!isTPose(moved, false))
            return std::nullopt;
    }
    return result;
}

std::optional<Correction> Realigner::compareRooms(const Snapshot& snapshot) const
{
    return compareRooms(m_room, snapshot);
}

std::optional<Correction> Realigner::compareRooms(const std::vector<Eigen::Vector3d>& old, const Snapshot& snapshot) const
{
    const auto& now = snapshot.room;
    if (old.size() < 3 || now.size() != old.size())
        return std::nullopt;
    // a circle the headset drew by itself has the same shape in every room
    if (m_roomMap && snapshot.roomMap && m_roomMap != snapshot.roomMap && isCircle(old))
        return std::nullopt;
    Eigen::Vector3d from = Eigen::Vector3d::Zero(), to = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < now.size(); i++) {
        from += old[i] / (double)now.size();
        to += now[i] / (double)now.size();
    }
    double dot = 0.0, cross = 0.0;
    for (size_t i = 0; i < now.size(); i++) {
        const Eigen::Vector3d a = old[i] - from, b = now[i] - to;
        dot += a.x() * b.x() + a.z() * b.z();
        cross += a.z() * b.x() - a.x() * b.z();
    }
    if (std::hypot(dot, cross) < 1e-6)
        return std::nullopt;
    Correction c { std::atan2(cross, dot), {} };
    c.shift = to - c.rotation() * from;
    for (size_t i = 0; i < now.size(); i++) {
        if ((c.apply(old[i]) - now[i]).norm() > k_ROOM_MAX_MISFIT_METERS)
            return std::nullopt; // it was redrawn, or it's a placeholder
    }
    return c;
}

std::optional<bool> Realigner::looksWorn(const Snapshot& now, const Correction& c) const
{
    // the hands can be anywhere within reach, so controllers say less than trackers do. the boundary already matches though
    const auto inHands = [&]() -> std::optional<bool> {
        if (!now.leftHandWithTrackers && !now.rightHandWithTrackers)
            return std::nullopt;
        const auto held = [&](const std::optional<Eigen::Vector3d>& hand) {
            if (!hand)
                return true;
            const Eigen::Vector3d p = c.apply(*hand);
            return horizontal(p - now.head->pos) < k_HAND_REACH_METERS && p.y() > now.floor - 0.15 && p.y() < now.head->pos.y() + k_HAND_ABOVE_HEAD_METERS;
        };
        return held(now.leftHandWithTrackers) && held(now.rightHandWithTrackers);
    };
    if (m_startingUp || !hasLearnedEnough()) {
        if (now.trackers.empty())
            return inHands();
        // one of them can be off or lying around
        const auto worn = std::count_if(now.trackers.begin(), now.trackers.end(), [&](const auto& t) {
            const Eigen::Vector3d p = c.apply(t.second.pos);
            return horizontal(p - now.head->pos) < k_NEAR_BODY_METERS && p.y() > now.floor - 0.15 && p.y() < now.head->pos.y() + 0.2;
        });
        return 2 * worn > (std::ptrdiff_t)now.trackers.size();
    }
    const auto yaw = headYaw(*now.head);
    if (!yaw || now.head->pos.y() - now.floor < 0.9 * m_uprightHeight)
        return std::nullopt;
    const TrackerModel* best = nullptr;
    double miss = 0.0;
    for (const auto& [serial, pose] : now.trackers) {
        const auto it = m_model.find(serial);
        if (it == m_model.end() || it->second.samples < k_LEARN_MIN_SAMPLES || (best && best->varHorizontal <= it->second.varHorizontal))
            continue;
        best = &it->second;
        miss = (c.apply(pose.pos) - (now.head->pos + turned(*yaw) * best->offset)).norm();
    }
    if (!best) {
        // the trackers it knows are off. controllers lying around don't make the boundary wrong
        const auto held = inHands();
        return held && *held ? held : std::nullopt;
    }
    return miss < k_WORN_METERS;
}

void Realigner::forgetStaleRoom()
{
    m_roomIfStale.clear();
    m_staleCloser = 0.0;
    m_staleSamples = 0;
}

bool Realigner::followRecenter(const Snapshot& now, std::optional<Correction>& move)
{
    // undoJump has just looked at the standing zero of this same update
    if (m_standingMovedAt == now.time && !m_moveBeforeRecenter && m_roomMove && now.time - m_roomMoveSince >= k_ROOM_SETTLE_SEC) {
        m_moveBeforeRecenter = m_roomMove;
        m_recenteredAt = now.time;
    }
    if (!m_moveBeforeRecenter)
        return false;
    const Correction before = *m_moveBeforeRecenter;
    const bool unclear = now.time - m_recenteredAt <= k_JUMP_TOGETHER_SEC;
    if (move && horizontal(move->shift - before.shift) <= k_ROOM_MAX_MISFIT_METERS && std::abs(wrap(move->turn - before.turn)) <= k_ROOM_SAME_TURN * 5.0) {
        if (!unclear)
            m_moveBeforeRecenter.reset(); // the boundary stayed where it is, only the zero moved
        return false;
    }
    if (unclear)
        return true; // if the headset jumps too, then it found its place in the map, and the boundary is right
    m_moveBeforeRecenter.reset();
    if (!move || m_headJumpedAt >= m_recenteredAt - k_JUMP_TOGETHER_SEC)
        return false;
    // the height stays up to the new one, as recentering also measures the floor again
    const Correction back = before.inverse();
    if (m_roomIfStale.empty())
        m_roomIfStale = m_room;
    for (size_t i = 0; i < m_room.size(); i++) {
        const Eigen::Vector3d corner = back.apply(now.room[i]);
        m_room[i].x() = corner.x();
        m_room[i].z() = corner.z();
    }
    move = compareRooms(now);
    return false;
}

std::optional<Correction> Realigner::pickAfterRecenter(const Snapshot& now, const Correction& followed)
{
    const auto stale = compareRooms(m_roomIfStale, now);
    if (!stale || now.trackers.empty())
        return followed;
    // the middle of the worn trackers is below the head, give or take some leaning
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    for (const auto& [serial, pose] : now.trackers)
        center += pose.pos / (double)now.trackers.size();
    const double ifFollowed = horizontal(followed.apply(center) - now.head->pos), ifStale = horizontal(stale->apply(center) - now.head->pos);
    if (std::min(ifFollowed, ifStale) < k_NEAR_BODY_METERS) { // or nobody is wearing them yet
        m_staleCloser += ifFollowed - ifStale;
        m_staleSamples++;
    }
    if (m_staleSamples < k_RECENTER_SAMPLES)
        return std::nullopt;
    const double closer = m_staleCloser / m_staleSamples;
    const bool farApart = horizontal(followed.apply(center) - stale->apply(center)) > k_RECENTER_CLEAR_METERS;
    if (farApart && std::abs(closer) < k_RECENTER_CLEAR_METERS && m_staleSamples < k_RECENTER_MAX_SAMPLES)
        return std::nullopt;
    return closer > 0.0 ? *stale : followed;
}

std::optional<Correction> Realigner::updateRoom(const Snapshot& now)
{
    if (m_roomDisagrees >= k_ROOM_DISAGREE_SAMPLES)
        return std::nullopt; // the boundary is wrong about this one, leave it to the T-pose
    auto c = compareRooms(now);
    if (followRecenter(now, c))
        return std::nullopt;
    if (!c) {
        m_roomMove.reset();
        return std::nullopt;
    }
    // the map can still be loading
    if (!m_roomMove || (c->shift - m_roomMove->shift).norm() > k_ROOM_MAX_MISFIT_METERS || std::abs(wrap(c->turn - m_roomMove->turn)) > k_ROOM_SAME_TURN * 5.0) {
        m_roomMove = c;
        m_roomMoveSince = now.time;
        m_roomAgrees = 0;
    }
    if (now.time - m_roomMoveSince < k_ROOM_SETTLE_SEC)
        return std::nullopt;
    if (!m_roomIfStale.empty() && !(c = pickAfterRecenter(now, *c)))
        return std::nullopt;
    const auto worn = looksWorn(now, *c);
    if (!worn)
        return std::nullopt;
    if (m_startingUp || !hasLearnedEnough())
        m_roomAgrees = *worn ? m_roomAgrees + 1 : 0; // maybe nobody is wearing them yet
    else
        (*worn ? m_roomAgrees : m_roomDisagrees)++;
    if (m_roomAgrees < k_ROOM_AGREE_SAMPLES)
        return std::nullopt;

    const Eigen::Vector3d center = trackerCenter(now);
    const bool same = (c->apply(center) - center).norm() < k_ROOM_SAME_METERS && std::abs(wrap(c->turn)) < k_ROOM_SAME_TURN;
    m_state = State::Learning;
    m_event = same ? Event::NotNeeded : Event::RoomRealigned;
    m_followedRoom |= !same;
    m_room = now.room;
    m_roomMap = now.roomMap;
    forgetStaleRoom();
    m_startingUp = false;
    m_floorMoved = 0.0;
    m_recent.clear();
    m_fit = {};
    return same ? std::nullopt : c;
}

void Realigner::startRefining(const Snapshot& now, const Eigen::Vector3d& pivot)
{
    m_state = State::Refining;
    m_fit = {};
    m_floorMoved = 0.0;
    m_refineStart = now.time;
    m_lastFitTime = m_lastStepTime = m_lastSolveTime = NAN;
    m_pivot = pivot;
    m_turn = m_targetTurn = 0.0;
    m_move = m_targetMove = Eigen::Vector3d::Zero();
}

std::optional<Correction> Realigner::refine(const Snapshot& now)
{
    const auto around = [&](double turn, const Eigen::Vector3d& move) {
        Correction c { turn, {} };
        c.shift = m_pivot + move - c.rotation() * m_pivot;
        return c;
    };
    const Correction current = around(m_turn, m_move);

    if (now.head && !now.trackers.empty() && !(now.time - m_lastFitTime < k_LEARN_INTERVAL_SEC)) {
        m_lastFitTime = now.time;
        const auto yaw = headYaw(*now.head);
        if (yaw && now.head->pos.y() - now.floor > 0.9 * m_uprightHeight)
            addToFit(m_fit, now, *yaw, current.inverse(), around(m_targetTurn, m_targetMove));
    }

    const double elapsed = now.time - m_refineStart;
    if (elapsed >= k_REFINE_MIN_SEC && elapsed < k_REFINE_SEC && !(now.time - m_lastSolveTime < k_REFINE_SOLVE_INTERVAL_SEC)) {
        m_lastSolveTime = now.time;
        if (const auto c = solve(m_fit)) {
            // the T-pose counts for something too, mostly at the start
            const double trust = elapsed / (elapsed + k_REFINE_MIN_SEC);
            m_targetTurn = trust * c->turn;
            m_targetMove = trust * (c->apply(m_pivot) - m_pivot);
        }
    }

    // ease towards it, slowly enough not to be felt
    const double dt = std::isnan(m_lastStepTime) ? 0.0 : std::clamp(now.time - m_lastStepTime, 0.0, 1.0);
    m_lastStepTime = now.time;
    const double turnLeft = m_targetTurn - m_turn;
    const Eigen::Vector3d moveLeft = m_targetMove - m_move;
    const bool settled = std::abs(turnLeft) < k_REFINE_MIN_STEP_TURN && moveLeft.norm() < k_REFINE_MIN_STEP_METERS;
    if (elapsed >= k_REFINE_SEC && settled) {
        m_state = State::Learning;
        m_event = Event::Refined;
        m_olderModels.clear();
        m_fit = {};
        return std::nullopt;
    }
    if (settled || dt <= 0.0)
        return std::nullopt;
    m_turn += std::clamp(turnLeft, -k_REFINE_TURN_PER_SEC * dt, k_REFINE_TURN_PER_SEC * dt);
    m_move += moveLeft * std::min(1.0, k_REFINE_METERS_PER_SEC * dt / std::max(moveLeft.norm(), 1e-9));
    return around(m_turn, m_move).after(current.inverse());
}

int Realigner::levelOf(const Eigen::Vector3d& offset, const double headHeight)
{
    const double height = 1.0 + offset.y() / headHeight;
    return height < k_BELOW_KNEE ? 0 : height < k_BELOW_HIP ? 1 : 2;
}

Realigner::Heights Realigner::byHeight(const std::map<std::string, Eigen::Vector3d>& offsets, const std::map<std::string, Eigen::Vector3d>& values, const double headHeight)
{
    std::map<int, int> known;
    std::map<int, std::pair<Eigen::Vector3d, int>> sums;
    for (const auto& [serial, offset] : offsets) {
        const int level = levelOf(offset, headHeight);
        known[level]++;
        if (const auto it = values.find(serial); it != values.end()) {
            auto& [sum, n] = sums.try_emplace(level, Eigen::Vector3d::Zero(), 0).first->second;
            sum += it->second;
            n++;
        }
    }
    Heights result;
    for (const auto& [level, sum] : sums) {
        // one leg alone moves around too much
        if (level == 2 || (sum.second == known[level] && sum.second >= 2))
            result[level] = sum.first / sum.second;
    }
    return result;
}

std::map<std::string, Eigen::Vector3d> Realigner::alsoIn(const std::map<std::string, Eigen::Vector3d>& offsets, const std::map<std::string, Eigen::Vector3d>& others)
{
    std::map<std::string, Eigen::Vector3d> both;
    for (const auto& [serial, offset] : offsets) {
        if (others.contains(serial))
            both.emplace(serial, offset);
    }
    return both;
}

std::map<std::string, Eigen::Vector3d> Realigner::learned(const Model& model, const double minSamples, const double headHeight)
{
    std::map<std::string, Eigen::Vector3d> offsets;
    for (const auto& [serial, m] : model) {
        const bool isWorn = std::sqrt(m.varHorizontal) < (1.0 + m.offset.y() / headHeight < k_BELOW_HIP ? k_WORN_MAX_SPREAD_LEGS_METERS : k_WORN_MAX_SPREAD_METERS);
        if (m.samples >= minSamples && m.tallSamples >= 0.5 * minSamples && isWorn)
            offsets[serial] = { m.offset.x(), -m.tall, m.offset.z() };
    }
    return offsets;
}

std::optional<double> Realigner::standingHeight(const Model& model, const std::map<std::string, Eigen::Vector3d>& offsets)
{
    // the feet, if they wear any there. the waist is as far below the head on a chair as it is standing
    const auto lowest = std::min_element(offsets.begin(), offsets.end(), [](const auto& a, const auto& b) { return a.second.y() < b.second.y(); });
    if (lowest == offsets.end())
        return std::nullopt;
    const auto it = model.find(lowest->first);
    if (it == model.end() || it->second.standingSamples < k_CHECK_MIN_SAMPLES)
        return std::nullopt;
    return it->second.standing;
}

void Realigner::updateWorn(const Snapshot& now)
{
    if (!options.rememberWorn || m_modelBeforeLoss || (m_checkPending && now.time - m_checkSince < k_WORN_WAIT_SEC) || m_olderModels.empty() || now.time - m_lastWornTime < k_WORN_INTERVAL_SEC)
        return; // or while they may be off
    auto offsets = learned(m_olderModels.front().second, k_WORN_MIN_SAMPLES, m_uprightHeight);
    if (satBefore(m_worn.trackers, offsets)) {
        m_worn = {};
        m_wornUnchecked = false;
    }
    if (m_wornUnchecked || offsets.size() < 2 || offsets.size() < m_worn.trackers.size())
        return;
    // the first one is what the height gets compared with from then on, so not while they may be off
    if (m_checkPending && m_worn.trackers.empty())
        return;
    m_lastWornTime = now.time;
    // somewhere else than before, with the same calibration: maybe nothing noticed them being off. Only the ones that
    // were remembered already can tell: a chest tracker that was switched on later would change the average of the
    // waist's height by itself
    const auto known = alsoIn(offsets, m_worn.trackers);
    const auto before = byHeight(known, m_worn.trackers, m_uprightHeight), after = byHeight(known, known, m_uprightHeight);
    Eigen::Vector3d change = Eigen::Vector3d::Zero();
    for (const auto& [level, offset] : before)
        change += (offset - after.at(level)) / (double)before.size();
    if (horizontal(change) >= k_WORN_MAX_CHANGE_METERS)
        return;
    // A body keeps its shape. After a sleep or a restart the trackers can all be higher or lower than they were, by the
    // same amount. But if one changed its height compared with the others, that isn't how they're worn: they were
    // taken off and lie on a desk while the headset is still on, or the legs were up on a couch for a while. Remembering
    // that would leave the check after the next start with nothing it can use
    if (m_worn.fromNeck && !known.empty()) {
        const auto [least, most] = std::minmax_element(known.begin(), known.end(), [&](const auto& a, const auto& b) { return a.second.y() - m_worn.trackers.at(a.first).y() < b.second.y() - m_worn.trackers.at(b.first).y(); });
        if ((most->second.y() - m_worn.trackers.at(most->first).y()) - (least->second.y() - m_worn.trackers.at(least->first).y()) > k_WORN_MAX_SHAPE_CHANGE_METERS)
            return;
    }
    // The height stays what it was right after calibrating. Every sleep and restart can add a bit of an error to it, and
    // following along would add them all up
    if (options.checkHeight && m_worn.fromNeck) {
        for (auto& [serial, offset] : offsets) {
            const int level = levelOf(offset, m_uprightHeight);
            if (const auto it = before.find(level); it != before.end())
                offset.y() += (it->second - after.at(level)).y();
        }
    }
    // not m_uprightHeight: that one follows them down when they sit for long, and up at once when the floor is set lower
    const double headHeight = standingHeight(m_olderModels.front().second, offsets).value_or(m_uprightHeight);
    m_worn = { headHeight, std::move(offsets), true };
    m_wornChanged = true;
}

std::optional<Realigner::Look> Realigner::lookNow(const Snapshot& now, const double yaw, const bool armsOut) const
{
    const bool fromLastRun = m_wornUnchecked || (armsOut && m_poseUsesWorn);
    const double upright = fromLastRun ? m_worn.headHeight : m_uprightHeight;
    auto offsets = fromLastRun ? m_worn.trackers : learned(m_modelBeforeLoss ? m_modelBeforeLoss->second : m_model, m_modelBeforeLoss ? k_CHECK_MIN_SAMPLES : k_LEARN_MIN_SAMPLES, m_uprightHeight);
    // the lowest one above the legs, that's the waist or the hip
    const auto isBody = [&](const auto& o) { return 1.0 + o.second.y() / upright >= k_BELOW_HIP; };
    auto waist = offsets.end();
    for (auto it = offsets.begin(); it != offsets.end(); ++it)
        if (isBody(*it) && now.trackers.contains(it->first) && (waist == offsets.end() || it->second.y() < waist->second.y()))
            waist = it;
    if (waist == offsets.end())
        return std::nullopt;
    const Eigen::Quaterniond torso = now.trackers.at(waist->first).rot;
    if (armsOut) // that moves the elbows
        std::erase_if(offsets, [&, serial = waist->first](const auto& o) { return isBody(o) && o.first != serial; });
    std::map<std::string, Eigen::Vector3d> perTracker;
    for (const auto& [serial, pose] : now.trackers) {
        if (const auto it = offsets.find(serial); it != offsets.end())
            perTracker[serial] = Eigen::Vector3d(now.head->pos.x(), neckHeight(*now.head), now.head->pos.z()) + turned(yaw) * it->second - pose.pos;
    }
    // the legs and the body have to agree. one alone can also be off because of how they stand, or by being worn differently
    Heights misses = byHeight(offsets, perTracker, upright);
    if (misses.size() < 2)
        return std::nullopt;
    if (options.checkHeight && !fromLastRun && m_worn.fromNeck) {
        const auto known = alsoIn(offsets, m_worn.trackers); // like with like, see updateWorn
        const auto calibrated = byHeight(known, m_worn.trackers, upright), recent = byHeight(known, known, upright);
        for (auto& [level, miss] : misses)
            if (const auto it = calibrated.find(level); it != calibrated.end())
                miss.y() += (it->second - recent.at(level)).y();
    }
    return Look { std::move(misses), torso };
}

std::optional<Correction> Realigner::manualPose(const Snapshot& now)
{
    if (!(now.time < m_poseUntil) || !now.head || now.trackers.empty()) {
        m_recent.clear();
        return std::nullopt;
    }
    bool handsAreOff = false;
    auto pose = poseFrom(now, handsAreOff);
    if (m_armsDownNeeded) {
        m_armsDownNeeded = pose.has_value();
        return std::nullopt;
    }
    // looking far up or down, the head isn't over the body
    const double upright = m_wornUnchecked || m_poseUsesWorn ? m_worn.headHeight : m_uprightHeight;
    if (pose && std::abs(now.head->pos.y() - now.floor - upright) > k_WORN_SAME_HEIGHT * upright)
        pose.reset(); // sitting
    if (pose && std::abs((now.head->rot * Eigen::Vector3d::UnitZ()).y()) > std::sin(k_CHECK_MAX_LOOK))
        pose.reset();
    if (!pose && !m_recent.empty() && now.time - m_recent.back().time < k_MANUAL_SLIP_SEC)
        return std::nullopt;
    if (!pose || handsAreOff != m_recentHandsAreOff)
        m_recent.clear();
    m_recentHandsAreOff = handsAreOff;
    if (!pose)
        return std::nullopt;
    m_recent.push_back(*pose);
    while (m_recent.size() > 2 && now.time - m_recent[1].time >= k_MANUAL_HOLD_SEC)
        m_recent.pop_front();
    if (!isHeldStill(k_MANUAL_HOLD_SEC))
        return std::nullopt;

    Heights sum;
    for (const Snapshot& s : m_recent) {
        const double head = *headYaw(*s.head);
        const double body = handsAreOff ? head : head + 0.75 * wrap(yawOf(*s.rightHand - *s.leftHand) - head); // the arms are better at it
        const auto look = lookNow(s, body, true);
        if (!look || (!sum.empty() && sum.size() != look->misses.size()))
            return std::nullopt;
        for (const auto& [level, miss] : look->misses)
            sum.try_emplace(level, Eigen::Vector3d::Zero()).first->second += miss / (double)m_recent.size();
    }
#ifdef POSE_DEBUG
    printf("MISS %.0f waist %.1f h %.1f since %.0f\n", now.time, 100 * horizontal(sum.rbegin()->second), 100 * sum.rbegin()->second.y(), now.time - DBG_SINCE);
#endif
    m_recent.clear();
    m_armsDownNeeded = true;
    // the waist says it best, the feet can be anywhere. but they have to be about right, or it isn't someone standing with these on
    Eigen::Vector3d shift = sum.rbegin()->second;
    for (const auto& [level, miss] : sum) {
        if (horizontal(miss - shift) > k_MANUAL_MAX_DISAGREEMENT_METERS || std::abs((miss - shift).y()) > k_MANUAL_MAX_HEIGHT_DISAGREEMENT_METERS)
            return std::nullopt;
    }
    if (shift.norm() > k_WORN_MAX_OFF_METERS)
        return std::nullopt;
    if (horizontal(shift) < k_MANUAL_OFF_METERS)
        shift.x() = shift.z() = 0.0;
    if (std::abs(shift.y()) < k_MANUAL_OFF_METERS)
        shift.y() = 0.0;
    if (shift.isZero()) {
        m_event = Event::PoseNotNeeded;
        return std::nullopt;
    }
    m_event = Event::PoseRealigned;
    checkDone(true);
    return Correction { 0.0, shift };
}

void Realigner::watchForBreaks(const Snapshot& now)
{
    const int seen = (int)now.trackers.size();
    const bool gone = seen == 0 && m_trackersSeen > 0;
    if (gone)
        m_trackersGoneSince = now.time;
    const bool cameBack = seen > 0 && m_trackersSeen == 0 && now.time - m_trackersGoneSince >= k_CHECK_GONE_SEC;
    m_trackersSeen = seen;
    const bool mayBeOff = cameBack || (m_listenAfterWake && now.head);
    if (mayBeOff) {
        m_listenAfterWake = false;
        m_checkPending = true;
        m_checkSince = now.time;
        m_poseUntil = now.time + k_MANUAL_WINDOW_SEC;
        m_misses.clear();
        m_firstLook.reset();
    } else if (m_wornUnchecked && std::isnan(m_poseUntil) && seen > 0 && now.head && now.head->pos.y() - now.floor > 0.9 * m_worn.headHeight) {
        m_poseUntil = now.time + k_MANUAL_WINDOW_SEC; // started up, and they're standing
    }
    if (gone || mayBeOff) {
        // without a check since the last time, what it learned in between may already be off. so keep the older one
        const bool keep = m_modelBeforeLoss && now.time - m_modelBeforeLoss->first <= k_BEFORE_LOSS_KEEP_SEC;
        if (!keep && learnedEnough(m_model, k_CHECK_MIN_SAMPLES)) {
            const bool older = !m_olderModels.empty() && learnedEnough(m_olderModels.front().second, k_CHECK_MIN_SAMPLES);
            m_modelBeforeLoss = { now.time, older ? m_olderModels.front().second : m_model };
        }
        if (!m_wornUnchecked)
            m_poseUsesWorn = false;
    }
    if (m_modelBeforeLoss && (now.time - std::fmax(m_modelBeforeLoss->first, m_trackersGoneSince) > k_BEFORE_LOSS_KEEP_SEC || (seen > 0 && !m_checkPending && !(now.time < m_poseUntil))))
        m_modelBeforeLoss.reset();
}

bool Realigner::isOff(const Eigen::Vector3d& shift)
{
    return horizontal(shift) >= k_CHECK_OFF_METERS || shift.y() >= k_CHECK_TOO_LOW_METERS || shift.y() <= -k_CHECK_TOO_HIGH_METERS;
}

std::optional<Correction> Realigner::checkAfterWalkOut(const Snapshot& now)
{
    // no time limit, they could sit or lie down first, or not wear the trackers yet
    if (!m_checkPending && !m_wornUnchecked)
        return std::nullopt;
    if (!now.head || now.trackers.empty() || (!m_wornUnchecked && !m_modelBeforeLoss && !hasLearnedEnough()) || now.time - m_lastMissTime < 0.9 * k_CHECK_SAMPLE_SEC)
        return std::nullopt;

    // only while standing and looking ahead. looking far up or down, the head isn't over the body
    const auto yaw = headYaw(*now.head);
    const double height = now.head->pos.y() - now.floor;
    const double upright = m_wornUnchecked ? m_worn.headHeight : m_uprightHeight;
    // After a restart the floor can be somewhere else, or set lower for sitting in bed. What's remembered from the neck
    // tells by itself that they stand straight: the waist and the feet are both as far below the head as they were
    const bool byBody = m_wornUnchecked && m_worn.fromNeck;
    const bool rightHeight = height >= k_CHECK_MIN_HEIGHT * upright && (!m_wornUnchecked || height <= (1.0 + k_WORN_SAME_HEIGHT) * upright);
    if (!yaw || (!byBody && !rightHeight && (m_wornUnchecked || height < k_CHECK_MIN_HEIGHT_STRAIGHT_LEGS * upright)) || std::abs((now.head->rot * Eigen::Vector3d::UnitZ()).y()) > std::sin(k_CHECK_MAX_LOOK))
        return std::nullopt;
    auto look = lookNow(now, *yaw, false);
    if (!look)
        return std::nullopt;
    auto& misses = look->misses;
    const auto [lowest, highest] = std::minmax_element(misses.begin(), misses.end(), [](const auto& a, const auto& b) { return a.second.y() < b.second.y(); });
    if (!rightHeight && highest->second.y() - lowest->second.y() > k_CHECK_MAX_HEIGHT_CHANGE_METERS)
        return std::nullopt;
    if (!m_misses.empty() && !std::equal(misses.begin(), misses.end(), m_misses.front().begin(), m_misses.front().end(), [](const auto& a, const auto& b) { return a.first == b.first; }))
        m_misses.clear();
    if (m_misses.empty() && !m_firstLook)
        m_looked = {};
    if (m_looked.samples == 0)
        m_looked.torso = look->torso;
    const auto torsoTurn = twist(look->torso * m_looked.torso.conjugate());
    if (!torsoTurn)
        return std::nullopt; // bent over
    for (const auto& [level, miss] : misses) {
        m_looked.inRoom += miss / (double)misses.size();
        m_looked.fromBody += turned(-*torsoTurn) * miss / (double)misses.size();
    }
    m_looked.samples++;
    m_lastMissTime = now.time;
    m_misses.push_back(std::move(misses));
    if (m_misses.size() < (m_firstLook ? k_CHECK_AGAIN_SAMPLES : k_CHECK_SAMPLES))
        return std::nullopt;

    bool heightKnown = false;
    auto shift = agreedShift(heightKnown);
    m_misses.clear();
    if (!shift)
        return std::nullopt; // can't tell from this, so look again
    // Hunching over for half a minute looks like trackers that are too high, at the waist and the feet alike. So that
    // only counts when something says they moved: the boundary came back somewhere else, the headset woke up with its
    // floor at another height, SteamVR was restarted, or they're off sideways too
    const bool floorMoved = std::abs(m_floorMoved) >= k_OFF_VERTICAL_METERS;
    if (shift->y() < 0.0 && !m_followedRoom && !floorMoved && !m_wornUnchecked && horizontal(*shift) < k_CHECK_OFF_METERS)
        shift->y() = 0.0;
    // before moving anything, look a second time. it could have been the way they stood
    if (isOff(*shift) || m_firstLook) {
        if (!m_firstLook || horizontal(*m_firstLook - *shift) > k_CHECK_MAX_CHANGE_METERS || std::abs((*m_firstLook - *shift).y()) > k_CHECK_MAX_HEIGHT_CHANGE_METERS) {
            if (std::exchange(m_firstLook, shift))
                m_looked = {}; // starts over
            return std::nullopt;
        }
        shift = 0.5 * (*m_firstLook + *shift);
        // Trackers that are off stay off to the same side of the room when the person turns. Someone who's leaning or
        // sitting on something high stays off to the same side of themselves. Until they turned, it looks the same. That
        // goes by the waist, as the head turns on its own
        const double inRoom = horizontal(m_looked.inRoom) / m_looked.samples, fromBody = horizontal(m_looked.fromBody) / m_looked.samples;
        if (horizontal(*shift) >= k_CHECK_OFF_METERS && inRoom * inRoom - fromBody * fromBody < k_CHECK_ROOM_MARGIN_METERS * k_CHECK_ROOM_MARGIN_METERS)
            return std::nullopt;
    }
    const bool off = isOff(*shift);
    if (horizontal(*shift) < k_CHECK_OFF_METERS)
        shift->x() = shift->z() = 0.0;
    if (shift->y() < k_CHECK_TOO_LOW_METERS && shift->y() > -k_CHECK_TOO_HIGH_METERS)
        shift->y() = 0.0;
    const double poseUntil = m_poseUntil;
    checkDone(off);
    if (off && shift->x() == 0.0 && shift->z() == 0.0)
        m_poseUntil = poseUntil; // sideways it found them fine, and that doesn't end the T-pose either
    m_event = off ? Event::WalkOutRealigned : Event::WalkOutFine;
    m_heightChecked = heightKnown;
    if (!off)
        return std::nullopt;
    return Correction { 0.0, *shift };
}

void Realigner::checkDone(const bool moved)
{
    m_misses.clear();
    m_firstLook.reset();
    m_checkPending = false;
    m_followedRoom = false;
    m_keepRoom = false;
    const bool atStartup = std::exchange(m_wornUnchecked, false);
    if (moved) {
        if (atStartup || m_poseUsesWorn)
            m_model.clear(); // all of it was learned while they were off
        else if (m_modelBeforeLoss)
            m_model = m_modelBeforeLoss->second;
        m_olderModels.clear();
        m_modelBeforeLoss.reset();
        m_poseUntil = NAN;
        m_poseUsesWorn = false;
    } else if (atStartup) {
        m_poseUsesWorn = true;
    }
}

std::optional<Eigen::Vector3d> Realigner::agreedShift(bool& heightKnown) const
{
    heightKnown = false;
    // the whole look, and each third of it: a person who's leaning or dancing doesn't stay off by the same amount
    std::array<Eigen::Vector3d, 3> parts;
    parts.fill(Eigen::Vector3d::Zero());
    Heights perHeight; // the average
    for (size_t i = 0; i < m_misses.size(); i++) {
        const size_t part = i * parts.size() / m_misses.size();
        const double partSize = (double)std::count_if(m_misses.begin(), m_misses.end(), [&, j = size_t(0)](const auto&) mutable { return j++ * parts.size() / m_misses.size() == part; });
        for (const auto& [level, miss] : m_misses[i]) {
            parts[part] += miss / (double)m_misses[i].size() / partSize;
            perHeight.try_emplace(level, Eigen::Vector3d::Zero()).first->second += miss / (double)m_misses.size();
        }
    }
    Eigen::Vector3d shift = Eigen::Vector3d::Zero();
    for (const auto& part : parts)
        shift += part / (double)parts.size();
    for (const auto& part : parts)
        if (std::any_of(parts.begin(), parts.end(), [&](const auto& other) { return horizontal(part - other) > k_CHECK_MAX_CHANGE_METERS; }))
            return std::nullopt;
    // Straight legs and a straight back keep the distances between the head, the waist and the feet. So if the waist and
    // the feet are both off from the head by the same height, it's the trackers. The floor doesn't matter for this, that
    // one can be wrong by itself
    Heights tall = perHeight;
    for (auto& [level, miss] : tall) {
        std::vector<double> heights;
        for (const auto& sample : m_misses)
            heights.push_back(sample.at(level).y());
        const auto it = heights.begin() + (std::ptrdiff_t)(k_TALL * (double)heights.size());
        std::nth_element(heights.begin(), it, heights.end());
        miss.y() = *it;
    }
    shift.y() = 0.0;
    for (const auto& [level, miss] : tall)
        shift.y() += miss.y() / (double)tall.size();
    const auto [lowest, highest] = std::minmax_element(tall.begin(), tall.end(), [](const auto& a, const auto& b) { return a.second.y() < b.second.y(); });
    // what an older version remembered can't tell, it measured from the headset
    const bool sameHeight = options.checkHeight && (!m_wornUnchecked || m_worn.fromNeck) && std::abs(shift.y()) <= k_CHECK_MAX_OFF_HEIGHT_METERS && highest->second.y() - lowest->second.y() <= k_CHECK_MAX_HEIGHT_CHANGE_METERS;
    for (const auto& [level, miss] : perHeight) {
        // at the wrong height, or too far away: not being worn
        if ((!sameHeight && std::abs(miss.y()) > k_CHECK_MAX_HEIGHT_MISS_METERS) || std::any_of(perHeight.begin(), perHeight.end(), [&](const auto& other) { return horizontal(miss - other.second) > k_CHECK_MAX_DISAGREEMENT_METERS; }))
            return std::nullopt;
    }
    if (horizontal(shift) > (m_wornUnchecked ? k_WORN_MAX_OFF_METERS : k_MAX_MISFIT_METERS))
        return std::nullopt;
    if (!sameHeight)
        shift.y() = 0.0;
    heightKnown = sameHeight;
    return shift;
}

std::optional<Correction> Realigner::undoJump(const Snapshot& now)
{
    if (now.head) {
        if (m_lastHead && (now.head->pos - m_lastHead->second).norm() > k_JUMP_METERS + k_JUMP_METERS_PER_SEC * (now.time - m_lastHead->first))
            m_headJumpedAt = now.time;
        m_lastHead = { now.time, now.head->pos };
    }
    if (now.standing) {
        if (m_standing && !(m_standing->pos.isApprox(now.standing->pos, 1e-6) && m_standing->rot.isApprox(now.standing->rot, 1e-6))) {
            if (!m_standingBefore)
                m_standingBefore = m_standing;
            m_standingMovedAt = now.time;
            // A headset keeps measuring its floor again, a few millimetres at a time and hundreds of times in an
            // evening. That isn't the room moving, and it would keep the T-pose listening all evening
            if ((m_standing->pos - now.standing->pos).norm() > k_MANUAL_ROOM_MOVED_METERS || m_standing->rot.angularDistance(now.standing->rot) > k_MANUAL_ROOM_MOVED_TURN)
                m_poseUntil = now.time + k_MANUAL_WINDOW_SEC;
        }
        m_standing = now.standing;
    }
    // a sleep is up to the boundary
    if (!options.undoJumps || (m_state != State::Learning && m_state != State::Refining)) {
        m_standingBefore.reset();
        return std::nullopt;
    }
    if (!m_standingBefore)
        return std::nullopt;
    if (!now.head) {
        m_standingMovedAt = now.time; // where the headset comes back will tell
        return std::nullopt;
    }
    if (std::isnan(m_headJumpedAt) || std::abs(m_headJumpedAt - m_standingMovedAt) > k_JUMP_TOGETHER_SEC) {
        if (now.time - m_standingMovedAt > k_JUMP_TOGETHER_SEC)
            m_standingBefore.reset(); // the user did it
        return std::nullopt;
    }

    const Pose before = *m_standingBefore;
    m_standingBefore.reset();
    const Eigen::Quaterniond back = m_standing->rot.conjugate();
    const Eigen::Quaterniond rot = back * before.rot;
    const auto turn = twist(rot);
    if (!turn || rot.angularDistance(turned(*turn)) > k_JUMP_MAX_TILT)
        return std::nullopt;
    const Correction c { *turn, back * (before.pos - m_standing->pos) };
    const Eigen::Vector3d center = now.trackers.empty() ? now.head->pos : trackerCenter(now);
    if ((c.apply(center) - center).norm() < k_ROOM_SAME_METERS && std::abs(c.turn) < k_ROOM_SAME_TURN)
        return std::nullopt;
    for (auto& corner : m_room)
        corner = c.apply(corner);
    m_state = State::Learning; // what it was easing out was measured before the jump
    m_fit = {};
    m_misses.clear();
    m_firstLook.reset();
    m_event = Event::JumpUndone;
    return c;
}

std::optional<Correction> Realigner::checkWorn(const Snapshot& now)
{
    if (!options.rememberWorn)
        m_wornUnchecked = false;
    if (!options.afterWalkOut && !options.manualPose && !options.touch && !m_wornUnchecked)
        return std::nullopt;
    watchForBreaks(now);
    auto c = options.afterWalkOut || m_wornUnchecked ? checkAfterWalkOut(now) : std::nullopt;
    if (options.manualPose && m_event == Event::None && !(m_state == State::WaitingForPose && options.tPose))
        c = manualPose(now);
    return c;
}

std::optional<Correction> Realigner::turnFromWalk(const Snapshot& now)
{
    if (!options.turnFromWalk) {
        m_steps.clear();
        m_walkArmed = false;
        m_walkUntil = NAN;
        return std::nullopt;
    }
    // not while something else is working out where they belong
    const bool settled = m_state == State::Learning || (m_state == State::WaitingForPose && !m_roomMove);
    if (!settled || !now.head || now.trackers.empty()) {
        m_steps.clear();
        return std::nullopt;
    }
    if (m_walkArmed) {
        m_walkArmed = false;
        m_walkUntil = now.time + k_WALK_LISTEN_SEC;
    }
    if (!(now.time < m_walkUntil)) {
        m_steps.clear();
        return std::nullopt;
    }
    if (!m_steps.empty() && now.time - m_steps.back().time > k_WALK_MAX_GAP_SEC)
        m_steps.clear();
    Step step { now.time, now.head->pos, headYaw(*now.head), now.head->pos + now.head->rot * Eigen::Vector3d(0.0, -k_NECK_DOWN_METERS, k_NECK_BACK_METERS), {} };
    for (const auto& [serial, pose] : now.trackers)
        step.trackers[serial] = pose.pos;
    m_steps.push_back(std::move(step));
    while (now.time - m_steps.front().time > k_WALK_SEC)
        m_steps.pop_front();
    if (now.time - m_steps.front().time < k_WALK_SEC - k_WALK_MAX_GAP_SEC)
        return std::nullopt;

    // On the floor, as complex numbers: turning one path onto the other is then one multiplication. `sum` is the path
    // of a point about its own middle, multiplied with the head's
    using Point = std::complex<double>;
    const auto onFloor = [](const Eigen::Vector3d& p) { return Point(p.x(), p.z()); };
    const double count = (double)m_steps.size();
    Point headMiddle = 0.0;
    for (const auto& s : m_steps)
        headMiddle += onFloor(s.head) / count;
    double headSquared = 0.0;
    for (const auto& s : m_steps)
        headSquared += std::norm(onFloor(s.head) - headMiddle);
    struct Path {
        Point middle = 0.0;
        Point sum = 0.0;
        double squared = 0.0;
    };
    const auto pathOf = [&](const auto& where) {
        Path path;
        for (const auto& s : m_steps)
            path.middle += where(s) / count;
        for (const auto& s : m_steps) {
            const Point p = where(s) - path.middle;
            path.sum += (onFloor(s.head) - headMiddle) * std::conj(p);
            path.squared += std::norm(p);
        }
        return path;
    };
    // the trackers that were there all along, and went along. one on a desk didn't
    std::map<std::string, Path> paths;
    double furthest = 0.0;
    for (const auto& [serial, position] : m_steps.front().trackers) {
        if (!std::all_of(m_steps.begin(), m_steps.end(), [&](const Step& s) { return s.trackers.contains(serial); }))
            continue;
        const Path path = pathOf([&](const Step& s) { return onFloor(s.trackers.at(serial)); });
        furthest = std::max(furthest, path.squared);
        paths[serial] = path;
    }
    // One that stayed put where they walked is a foot on the floor: leaning far over moves the head and a chest
    // tracker like a walk does, but not the feet. One that lies further away doesn't count
    for (const auto& [serial, path] : paths)
        if (path.squared < 0.25 * furthest && std::abs(path.middle - headMiddle) < k_WALK_NEARBY_METERS)
            return std::nullopt;
    const size_t there = paths.size();
    std::erase_if(paths, [&](const auto& p) { return p.second.squared < 0.25 * furthest; });
    // one of several is a tracker carried in the hand
    if (paths.empty() || (paths.size() == 1 && there > 1))
        return std::nullopt;
    const Path all = pathOf([&](const Step& s) {
        Point p = 0.0;
        for (const auto& [serial, path] : paths)
            p += onFloor(s.trackers.at(serial)) / (double)paths.size();
        return p;
    });
    if (all.squared / count < k_WALK_MIN_METERS * k_WALK_MIN_METERS || headSquared <= 0.0)
        return std::nullopt;
    if (std::abs(all.sum) < k_WALK_AGREE * std::sqrt(all.squared * headSquared))
        return std::nullopt;
    const double stretch = std::sqrt(headSquared / all.squared);
    if (stretch > k_WALK_MAX_STRETCH || stretch < 1.0 / k_WALK_MAX_STRETCH)
        return std::nullopt;
    // a turn about the vertical by `a` multiplies a point on the floor with exp(-i a)
    const double turn = -std::arg(all.sum);
    for (const auto& [serial, path] : paths)
        if (std::abs(wrap(-std::arg(path.sum) - turn)) > k_WALK_TRACKERS_AGREE)
            return std::nullopt;

    // one walk is the answer, whatever it says
    const std::deque<Step> steps = std::exchange(m_steps, {});
    m_walkUntil = NAN;
    if (std::abs(turn) < k_WALK_OFF_TURN)
        return std::nullopt;

    // Turned by this much, they're only in the right place at one spot, if at all. So this also puts their middle
    // back where it's worn from the head, or under the neck when that isn't known
    Correction c { turn, Eigen::Vector3d::Zero() };
    const Eigen::Vector3d from(all.middle.real(), 0.0, all.middle.imag());
    Eigen::Vector3d to = Eigen::Vector3d::Zero();
    const bool known = std::all_of(paths.begin(), paths.end(), [&](const auto& p) { return m_worn.trackers.contains(p.first); })
        && std::all_of(steps.begin(), steps.end(), [](const Step& s) { return s.yaw.has_value(); });
    Eigen::Vector3d worn = Eigen::Vector3d::Zero();
    if (known) {
        for (const auto& [serial, path] : paths)
            worn += m_worn.trackers.at(serial) / (double)paths.size();
    }
    for (const auto& s : steps)
        to += (known ? s.head + turned(*s.yaw) * worn : s.neck) / count;
    c.shift = to - c.rotation() * from;
    c.shift.y() = 0.0;

    // all of it was learned while they were turned
    m_model.clear();
    m_olderModels.clear();
    m_modelBeforeLoss.reset();
    m_misses.clear();
    m_firstLook.reset();
    m_fit = {};
    m_recent.clear();
    // and where they're worn gets compared once more, now that the turn is out of the way. that's also what fixes the height
    m_wornUnchecked = options.rememberWorn && !m_worn.trackers.empty();
    if (m_state != State::Learning) {
        // the boundary it still waits for is compared with where the trackers are now
        for (auto* room : { &m_room, &m_roomIfStale }) {
            for (auto& corner : *room)
                corner = c.apply(corner);
        }
    }
    // A boundary kept from before a sleep belonged to where the trackers were. Now they go with the boundary of today,
    // or the next restart turns them once more
    m_keepRoom = false;
    m_event = Event::WalkTurnRealigned;
    return c;
}

Eigen::Vector3d topOf(const Pose& shown)
{
    return shown.pos - shown.rot * Eigen::Vector3d(0.0, 0.0, k_TOUCH_TOP_METERS); // +Z is the side with the screw hole, which is against the foot
}

void Realigner::findTouchable()
{
    // right after they were moved nothing is learned, but it's still the same trackers
    auto offsets = learned(m_model, k_CHECK_MIN_SAMPLES, m_uprightHeight);
    double upright = m_uprightHeight;
    if (offsets.empty()) {
        offsets = m_worn.trackers;
        upright = m_worn.headHeight;
    }
    if (offsets.empty())
        return;
    m_waist.clear();
    m_feet = {};
    size_t feet = 0;
    double lowest = INFINITY;
    for (const auto& [serial, offset] : offsets) {
        const int level = levelOf(offset, upright);
        if (level == 0 && feet++ < m_feet.size())
            m_feet[feet - 1] = serial;
        if (level == 2 && offset.y() < lowest) {
            lowest = offset.y();
            m_waist = serial;
        }
    }
    if (feet != m_feet.size())
        m_feet = {};
}

std::optional<Correction> Realigner::touch(const Snapshot& now)
{
    if (!options.touch || m_state == State::Asleep || !now.head || !now.leftHand || !now.rightHand) {
        m_touching.clear();
        return std::nullopt;
    }
    const std::array hands { *now.leftHand, *now.rightHand };
    const Eigen::Vector3d between = hands[1] - hands[0];
    if (m_touchedApart && (between - *m_touchedApart).norm() > k_TOUCH_LET_GO_METERS)
        m_touchedApart.reset();
    const Eigen::Vector3d forward = now.head->rot * -Eigen::Vector3d::UnitZ();
    const bool seen = std::all_of(hands.begin(), hands.end(), [&](const auto& hand) {
        return (hand - now.head->pos).normalized().dot(forward) > std::cos(k_TOUCH_MAX_FROM_VIEW);
    });
    if (m_touchedApart || !seen) {
        m_touching.clear();
        return std::nullopt;
    }
    findTouchable();

    // which hand is on what
    std::array<const Pose*, 2> touched {};
    std::array<const Eigen::Vector3d*, 2> tops {};
    bool feet = false;
    const auto off = [&] {
        if (feet)
            return Eigen::Vector3d(0.5 * (*now.leftHandShown + *now.rightHandShown - *tops[0] - *tops[1]));
        return Eigen::Vector3d(0.5 * (hands[0] + hands[1] - touched[0]->pos - touched[1]->pos));
    };
    const auto isNear = [&] { return touched[0] && off().norm() < k_TOUCH_MAX_OFF_METERS; };
    // Both feet: they're all off by the same amount, so the tops of the trackers are as far apart as the hands on
    // them, and in the same direction. Hands that do something else hardly ever are
    const auto a = now.trackers.find(m_feet[0]), b = now.trackers.find(m_feet[1]);
    const auto topA = now.trackerTops.find(m_feet[0]), topB = now.trackerTops.find(m_feet[1]);
    if (a != now.trackers.end() && b != now.trackers.end() && topA != now.trackerTops.end() && topB != now.trackerTops.end() && now.leftHandShown && now.rightHandShown
        && (a->second.pos - b->second.pos).norm() > k_TOUCH_FEET_MIN_APART_METERS) {
        const Eigen::Vector3d betweenShown = *now.rightHandShown - *now.leftHandShown;
        for (const bool swapped : { false, true }) {
            const auto *left = swapped ? &topB->second : &topA->second, *right = swapped ? &topA->second : &topB->second;
            if ((betweenShown - (*right - *left)).norm() < k_TOUCH_FEET_MISFIT_METERS) {
                touched = swapped ? std::array { &b->second, &a->second } : std::array { &a->second, &b->second };
                tops = { left, right };
                feet = true;
            }
        }
    }
    const auto waist = now.trackers.find(m_waist);
    if (!isNear() && waist != now.trackers.end() && between.norm() > k_TOUCH_MIN_APART_METERS && between.norm() < k_TOUCH_MAX_APART_METERS) {
        touched = { &waist->second, &waist->second };
        feet = false;
    }
    if (!isNear()) {
        m_touching.clear();
        return std::nullopt;
    }

    Touching t { now.time, {}, hands, { feet, off(), between.norm() } };
    for (size_t i = 0; i < hands.size(); i++)
        t.hands[i] = hands[i] - touched[i]->pos;
    if (!m_touching.empty() && (m_touching.back().touch.feet != feet || now.time - m_touching.back().time > k_TOUCH_MAX_GAP_SEC))
        m_touching.clear();
    while (!m_touching.empty() && std::any_of(m_touching.begin(), m_touching.end(), [&](const Touching& other) { return (other.hands[0] - t.hands[0]).norm() > k_TOUCH_STILL_METERS || (other.hands[1] - t.hands[1]).norm() > k_TOUCH_STILL_METERS; }))
        m_touching.pop_front();
    m_touching.push_back(t);
    if (now.time - m_touching.front().time < (feet ? k_TOUCH_HOLD_SEC : k_TOUCH_HOLD_WAIST_SEC))
        return std::nullopt;

    // trackers and controllers lying side by side on the floor aren't being touched
    for (size_t i = 0; i < hands.size(); i++) {
        if (std::all_of(m_touching.begin(), m_touching.end(), [&](const Touching& s) { return (s.inRoom[i] - hands[i]).norm() < k_TOUCH_HELD_METERS; }))
            return std::nullopt;
    }

    Touch result { feet };
    for (const auto& s : m_touching) {
        result.shift += s.touch.shift / (double)m_touching.size();
        result.apart += s.touch.apart / (double)m_touching.size();
    }
    // While standing there's more to go by. Hands folded in front of the belly are still, too
    const double upright = m_wornUnchecked ? m_worn.headHeight : m_uprightHeight;
    if (const auto yaw = headYaw(*now.head); yaw && upright > 0.0 && now.head->pos.y() - now.floor > k_CHECK_MIN_HEIGHT * upright) {
        if (const auto look = lookNow(now, *yaw, false); look && (look->misses.rbegin()->second - result.shift).norm() > k_TOUCH_MAX_FROM_BODY_METERS)
            return std::nullopt;
    }
    m_touching.clear();
    m_touchedApart = between;
    m_lastTouch = result;

    Eigen::Vector3d shift = result.shift;
    if (horizontal(shift) < k_TOUCH_OFF_METERS)
        shift.x() = shift.z() = 0.0;
    if (std::abs(shift.y()) < k_TOUCH_OFF_HEIGHT_METERS)
        shift.y() = 0.0;
    if (shift.isZero()) {
        m_event = Event::TouchNotNeeded;
        return std::nullopt;
    }
    const Correction c { 0.0, shift };
    m_event = Event::TouchRealigned;
    m_recent.clear();
    m_fit = {};
    if (m_state == State::WaitingForPose) {
        // The room may also have turned, and touching them can't tell. So it keeps waiting for what can, from here on
        for (auto* room : { &m_room, &m_roomIfStale }) {
            for (auto& corner : *room)
                corner = c.apply(corner);
        }
        m_roomMove.reset();
        m_misses.clear();
        m_firstLook.reset();
        if (shift.y() != 0.0)
            m_floorMoved = 0.0;
        return c;
    }
    m_state = State::Learning;
    const bool knowsBefore = m_modelBeforeLoss.has_value();
    checkDone(true);
    if (!knowsBefore)
        m_model.clear(); // nothing says since when they were off
    return c;
}

std::optional<Correction> Realigner::update(const Snapshot& now)
{
    auto c = updateChecks(now);
    if (!c && m_event == Event::None)
        c = touch(now);
    if (c) {
        m_steps.clear(); // the trackers just moved
        m_touching.clear();
        return c;
    }
    if (m_event != Event::None)
        return c;
    return turnFromWalk(now);
}

std::optional<Correction> Realigner::updateChecks(const Snapshot& now)
{
    m_event = Event::None;
    if (m_startingUp && !options.afterRestart)
        forgetExceptWorn();

    if (now.head) {
        m_headLostSince = NAN;
        if (m_state != State::Asleep)
            m_lastFloor = now.floor;
    } else {
        if (std::isnan(m_headLostSince))
            m_headLostSince = now.time;
        m_headBackSince = NAN;
        if (m_state != State::Asleep && now.time - m_headLostSince >= k_HEAD_LOST_SEC)
            onSleep();
    }

    if (const auto c = undoJump(now))
        return c;

    switch (m_state) {
    case State::Learning:
        if (now.head && !now.room.empty() && !m_keepRoom && !m_standingBefore) {
            m_room = now.room;
            m_roomMap = now.roomMap;
        }
        learn(now);
        updateWorn(now);
        return checkWorn(now);

    case State::Asleep:
        // the trackers may be off from here on, and the old boundary still belongs to the calibration. keeping it
        // lets the next restart fix this. The fixes that work by themselves carry on once the headset is back: taking
        // it off for a moment shouldn't end them until the next calibration
        if (!m_startingUp && !options.afterSleep) {
            if ((!options.afterWalkOut && !options.manualPose && !options.undoJumps && !options.turnFromWalk && !options.touch) || !now.head)
                return std::nullopt;
            m_state = State::Learning;
            if (hasLearnedEnough() && !m_modelBeforeLoss)
                m_modelBeforeLoss = { now.time, m_model };
            m_keepRoom = true;
            return std::nullopt;
        }
        if (!now.head)
            return std::nullopt;
        if (std::isnan(m_headBackSince))
            m_headBackSince = now.time;
        if (now.time - m_headBackSince < k_HEAD_BACK_SEC)
            return std::nullopt;
        if (!hasLearnedEnough() && !m_startingUp && m_room.empty()) {
            giveUp(); // nothing to compare with
            return std::nullopt;
        }
        m_state = State::WaitingForPose;
        if (!std::isnan(m_lastFloor))
            m_floorMoved += now.floor - m_lastFloor;
        m_lastFloor = now.floor;
        m_event = Event::Waiting;
        return std::nullopt;

    case State::WaitingForPose: {
        if (!now.head)
            return std::nullopt;

        if (const auto c = updateRoom(now))
            return c;
        if (m_state != State::WaitingForPose)
            return std::nullopt;
        if (m_startingUp || !hasLearnedEnough()) {
            // The headset can start without knowing its room, and then it can take minutes to get a boundary. Until then
            // there's only how they were worn. If the boundary still comes, it's compared with the corrected one
            if (m_startingUp && m_wornUnchecked && options.rememberWorn && now.room.empty()) {
                const auto c = checkAfterWalkOut(now);
                if (c) {
                    for (auto& corner : m_room)
                        corner = c->apply(corner);
                }
                if (m_event != Event::None)
                    return c;
            }
            // SteamVR and the app can start long before the trackers are on and worn, so there's no limit on that.
            // only a different boundary ends it: carry on with the calibration as it is
            if (now.room.empty() || m_roomMove)
                m_roomUnknownSince = NAN;
            else if (std::isnan(m_roomUnknownSince))
                m_roomUnknownSince = now.time;
            else if (now.time - m_roomUnknownSince > k_ROOM_GIVE_UP_SEC)
                giveUp();
            return std::nullopt;
        }
        if (m_roomMove && now.time - m_roomMoveSince < k_ROOM_HEAD_START_SEC && m_roomDisagrees < k_ROOM_DISAGREE_SAMPLES)
            return std::nullopt;

        // maybe nothing moved
        if (!now.trackers.empty()) {
            if (const auto yaw = headYaw(*now.head); yaw && now.head->pos.y() - now.floor > 0.9 * m_uprightHeight)
                addToFit(m_fit, now, *yaw, {}, {});
            if (!options.afterWalkOut && m_fit.lastTime - m_fit.firstTime >= k_CHECK_SEC) {
                const auto c = solve(m_fit);
                const Eigen::Vector3d center = trackerCenter(now);
                if (c && horizontal(c->apply(center) - center) < 0.08 && std::abs(c->turn) < k_NOT_TURNED && std::abs(m_floorMoved) < k_OFF_VERTICAL_METERS) {
                    m_floorMoved = 0.0;
                    m_state = State::Learning;
                    m_event = Event::NotNeeded;
                    return std::nullopt;
                }
                m_fit = {};
            }
        }

        m_heightChecked = false;
        // a verdict that isn't used below must not cost what it was made from: what's remembered from the last run and
        // what was learned since are all the T-pose has to go by
        const bool unchecked = m_wornUnchecked;
        std::optional<Model> learnedSoFar;
        if (unchecked)
            learnedSoFar = m_model;
        if (const auto c = checkWorn(now); m_event != Event::None) {
            if (m_event != Event::PoseNotNeeded) {
                // it only sees sideways moves. moving them for a turn would only be right in one spot. A floor that came
                // back at another height is left to the T-pose too, unless this check compared the height itself: then
                // it's right whatever the floor did, and nobody has to hold a pose for it
                const auto average = solve(std::exchange(m_fit, {}));
                if (average && std::abs(average->turn) < k_NOT_TURNED && (std::abs(m_floorMoved) < k_OFF_VERTICAL_METERS || m_heightChecked)) {
                    m_floorMoved = 0.0;
                    m_state = State::Learning;
                    m_recent.clear();
                    return c;
                }
                m_checkPending = true;
                // Their height is another matter. It's measured from the neck down, and that's the same whichever way the
                // headset came back turned. So that part is used now, and the floor's own move isn't added on top of it.
                // The T-pose is still wanted for the rest
                const bool heightOnly = m_heightChecked && (!c || (c->shift.x() == 0.0 && c->shift.z() == 0.0));
                if (heightOnly)
                    m_floorMoved = 0.0;
                if (unchecked) {
                    m_wornUnchecked = true;
                    m_model = std::move(*learnedSoFar);
                }
                if (heightOnly && c)
                    return c;
                m_event = Event::None;
            }
        }

        if (!options.tPose || now.trackers.empty()) {
            if (options.tPose || !options.manualPose)
                m_recent.clear();
            return std::nullopt;
        }
        bool handsAreOff = false;
        const auto pose = poseFrom(now, handsAreOff);
        if (!pose || handsAreOff != m_recentHandsAreOff)
            m_recent.clear();
        m_recentHandsAreOff = handsAreOff;
        if (!pose)
            return std::nullopt;
        m_recent.push_back(*pose);
        while (m_recent.size() > 2 && now.time - m_recent[1].time >= k_POSE_HOLD_SEC)
            m_recent.pop_front();
        if (!isHeldStill(k_POSE_HOLD_SEC))
            return std::nullopt;
        const auto c = solveTPose();
        if (!c)
            return std::nullopt;
        if (m_recentHandsAreOff && m_fit.lastTime - m_fit.firstTime >= k_POSE_CHECK_SEC) {
            // these hands can't tell that the head is turned to the side, but on average people look ahead
            const auto average = solve(m_fit);
            if (average && std::abs(wrap(average->turn - c->turn)) > k_POSE_MAX_HEAD_TURN)
                return std::nullopt;
        }
        m_recent.clear();
        const Eigen::Vector3d center = trackerCenter(now);
        const Eigen::Vector3d moved = c->apply(center) - center;
        if (horizontal(moved) <= k_OFF_METERS && std::abs(moved.y()) <= k_OFF_VERTICAL_METERS) {
            if (std::abs(wrap(c->turn)) > k_OFF_TURN) {
                // turned but not shifted is twisted hips. a room that really turned also shifts, everywhere but at one spot
                return std::nullopt;
            } else if (horizontal(moved) > k_SLIGHTLY_OFF_METERS) {
                m_event = Event::SlightlyOff;
                startRefining(now, center);
                return std::nullopt;
            } else {
                m_state = State::Learning;
                m_event = Event::NotNeeded;
                m_floorMoved = 0.0;
                m_fit = {};
                return std::nullopt;
            }
        }
        m_event = Event::Realigned;
        startRefining(now, c->apply(center));
        return c;
    }

    case State::Refining:
        if (now.head && !now.room.empty() && !m_keepRoom) {
            m_room = now.room;
            m_roomMap = now.roomMap;
        }
        return refine(now);
    }
    return std::nullopt;
}

}
