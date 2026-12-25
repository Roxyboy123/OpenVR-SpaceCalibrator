#include "wake_realign.h"

#include <algorithm>
#include <cmath>
#include <map>

namespace spacecal::wake {

namespace {
    constexpr double k_PI = 3.14159265358979323846;
    constexpr double k_DEG = k_PI / 180.0;

    // learning
    constexpr double k_LEARN_INTERVAL_SEC = 0.2;
    constexpr double k_LEARN_MEMORY_SEC = 600.0;
    constexpr double k_LEARN_MIN_SAMPLES = 240.0;
    constexpr double k_MODEL_KEEP_INTERVAL_SEC = 30.0;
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

    // T-pose after a walk-out
    constexpr double k_ANYTIME_GLANCE_SEC = 0.5;
    constexpr double k_ANYTIME_HOLD_SEC = 2.5;
    constexpr double k_ANYTIME_SLIP_SEC = 0.5;
    constexpr double k_ANYTIME_WINDOW_SEC = 120.0;
    constexpr double k_ANYTIME_GONE_SEC = 3.0;
    constexpr double k_ANYTIME_OFF_METERS = 0.075;
    constexpr double k_ANYTIME_MAX_DISAGREEMENT_METERS = 0.05;
    constexpr double k_BEFORE_LOSS_KEEP_SEC = 1800.0;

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
    constexpr double k_CHECK_SEC = 60.0; // of normal movement showing the trackers are fine

    constexpr double k_POSITION_NOISE_METERS = 0.08;
    constexpr double k_FACING_NOISE = 3.0 * k_DEG;
    constexpr double k_SAMPLES_PER_INDEPENDENT_SAMPLE = 30.0;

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

void Realigner::reset()
{
    const Options kept = options;
    *this = Realigner {};
    options = kept;
}

void Realigner::giveUp()
{
    reset();
    m_gaveUp = true;
    m_event = Event::CannotTell;
}

void Realigner::startFrom(std::vector<Eigen::Vector3d> room)
{
    reset();
    if (room.size() < 3 || !hasSize(room))
        return;
    m_room = std::move(room);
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
    m_watching = false;
    m_listenAfterWake = true;
    m_gaveUp = false;
    m_headBackSince = NAN;
    m_recent.clear();
    m_fit = {};
    m_roomMove.reset();
    m_roomMoveSince = NAN;
    m_roomAgrees = m_roomDisagrees = 0;
    m_roomUnknownSince = NAN;
}

bool Realigner::hasLearnedEnough() const
{
    return std::any_of(m_model.begin(), m_model.end(), [](const auto& m) { return m.second.samples >= k_LEARN_MIN_SAMPLES; });
}

double Realigner::wantedUpdateInterval() const
{
    switch (m_state) {
    case State::Learning:
        return m_watching ? 0.1 : 0.5;
    case State::WaitingForPose:
        return 0.1;
    case State::Refining:
        return 0.2;
    default:
        return 0.5;
    }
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

    const Eigen::Quaterniond toHead = turned(-*yaw);
    const double step = std::isnan(elapsed) ? k_LEARN_INTERVAL_SEC : std::min(elapsed, 1.0);
    for (const auto& [serial, pose] : now.trackers) {
        TrackerModel& m = m_model[serial];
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

std::optional<Correction> Realigner::compareRooms(const std::vector<Eigen::Vector3d>& now) const
{
    if (m_room.size() < 3 || now.size() != m_room.size())
        return std::nullopt;
    Eigen::Vector3d from = Eigen::Vector3d::Zero(), to = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < now.size(); i++) {
        from += m_room[i] / (double)now.size();
        to += now[i] / (double)now.size();
    }
    double dot = 0.0, cross = 0.0;
    for (size_t i = 0; i < now.size(); i++) {
        const Eigen::Vector3d a = m_room[i] - from, b = now[i] - to;
        dot += a.x() * b.x() + a.z() * b.z();
        cross += a.z() * b.x() - a.x() * b.z();
    }
    if (std::hypot(dot, cross) < 1e-6)
        return std::nullopt;
    Correction c { std::atan2(cross, dot), {} };
    c.shift = to - c.rotation() * from;
    for (size_t i = 0; i < now.size(); i++) {
        if ((c.apply(m_room[i]) - now[i]).norm() > k_ROOM_MAX_MISFIT_METERS)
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

std::optional<Correction> Realigner::updateRoom(const Snapshot& now)
{
    if (m_roomDisagrees >= k_ROOM_DISAGREE_SAMPLES)
        return std::nullopt; // the boundary is wrong about this one, leave it to the T-pose
    const auto c = compareRooms(now.room);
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
    m_room = now.room;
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

std::optional<Snapshot> Realigner::poseFrom(const Snapshot& now, bool& handsAreOff) const
{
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

std::optional<Correction> Realigner::anyTimePose(const Snapshot& now)
{
    const int seen = (int)now.trackers.size();
    if (seen == 0 && m_trackersSeen > 0) {
        m_trackersGoneSince = now.time;
        if (!m_olderModels.empty() && hasLearnedEnough())
            m_modelBeforeLoss = { now.time, m_olderModels.front().second };
    }
    if (seen > 0 && m_trackersSeen == 0 && now.time - m_trackersGoneSince >= k_ANYTIME_GONE_SEC)
        m_listenUntil = now.time + k_ANYTIME_WINDOW_SEC;
    if (m_listenAfterWake && now.head) {
        m_listenAfterWake = false;
        m_listenUntil = now.time + k_ANYTIME_WINDOW_SEC;
    }
    m_trackersSeen = seen;
    if (m_modelBeforeLoss && now.time - m_modelBeforeLoss->first > k_BEFORE_LOSS_KEEP_SEC)
        m_modelBeforeLoss.reset();
    if (!(now.time < m_listenUntil)) {
        m_watching = false;
        return std::nullopt;
    }
    if (!now.head || now.trackers.empty() || !hasLearnedEnough()) {
        m_watching = false;
        return std::nullopt;
    }
    bool handsAreOff = false;
    if (!m_watching) {
        if (now.time - m_lastGlance < k_ANYTIME_GLANCE_SEC)
            return std::nullopt;
        m_lastGlance = now.time;
        const bool armsOut = poseFrom(now, handsAreOff).has_value();
        if (m_armsDownNeeded) {
            m_armsDownNeeded = armsOut;
            return std::nullopt;
        }
        if (!armsOut)
            return std::nullopt;
        m_watching = true;
        m_recent.clear();
    }
    const auto pose = poseFrom(now, handsAreOff);
    if (!pose || (!m_recent.empty() && handsAreOff != m_recentHandsAreOff)) {
        if (!pose && !m_recent.empty() && now.time - m_recent.back().time < k_ANYTIME_SLIP_SEC)
            return std::nullopt;
        m_watching = false;
        m_recent.clear();
        return std::nullopt;
    }
    m_recentHandsAreOff = handsAreOff;
    m_recent.push_back(*pose);
    while (m_recent.size() > 2 && now.time - m_recent[1].time >= k_ANYTIME_HOLD_SEC)
        m_recent.pop_front();
    if (!isHeldStill(k_ANYTIME_HOLD_SEC))
        return std::nullopt;
    m_watching = false;
    m_armsDownNeeded = true;
    m_lastGlance = now.time;
    const Model& model = m_modelBeforeLoss ? m_modelBeforeLoss->second : m_model;
    const auto shift = anyTimeShift(model);
    m_recent.clear();
    if (!shift)
        return std::nullopt;
    m_keepRoom = false;
    m_listenUntil = NAN;
    if (horizontal(*shift) < k_ANYTIME_OFF_METERS) {
        m_event = Event::PoseNotNeeded;
        return std::nullopt;
    }
    if (m_modelBeforeLoss) {
        m_model = m_modelBeforeLoss->second;
        m_modelBeforeLoss.reset();
    }
    m_olderModels.clear();
    m_event = Event::PoseRealigned;
    return Correction { 0.0, *shift };
}

std::optional<Eigen::Vector3d> Realigner::anyTimeShift(const Model& model) const
{
    std::map<std::string, std::pair<Eigen::Vector3d, int>> off;
    for (const Snapshot& s : m_recent) {
        const double head = *headYaw(*s.head);
        const double body = m_recentHandsAreOff ? head : head + 0.75 * wrap(yawOf(*s.rightHand - *s.leftHand) - head);
        for (const auto& [serial, pose] : s.trackers) {
            const auto it = model.find(serial);
            if (it == model.end() || it->second.samples < k_LEARN_MIN_SAMPLES)
                continue;
            auto& [sum, n] = off[serial];
            if (n == 0)
                sum.setZero();
            sum += s.head->pos + turned(body) * it->second.offset - pose.pos;
            n++;
        }
    }
    if (off.size() < 2)
        return std::nullopt;
    Eigen::Vector3d shift = Eigen::Vector3d::Zero();
    for (const auto& [serial, o] : off)
        shift += o.first / o.second / (double)off.size();
    shift.y() = 0.0;
    for (const auto& [serial, o] : off)
        if (horizontal(o.first / o.second - shift) > k_ANYTIME_MAX_DISAGREEMENT_METERS)
            return std::nullopt;
    return shift;
}

std::optional<Correction> Realigner::update(const Snapshot& now)
{
    m_event = Event::None;
    if (m_startingUp && !options.afterRestart)
        reset();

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

    switch (m_state) {
    case State::Learning:
        if (now.head && !now.room.empty() && !m_keepRoom)
            m_room = now.room;
        learn(now);
        return options.tPoseAnyTime ? anyTimePose(now) : std::nullopt;

    case State::Asleep:
        // the trackers may be off from here on, and the old boundary still belongs to the calibration. keeping it
        // lets the next restart fix this
        if (!m_startingUp && !options.afterSleep) {
            if (!options.tPoseAnyTime || !now.head)
                return std::nullopt;
            m_state = State::Learning;
            if (hasLearnedEnough())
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
            if (m_fit.lastTime - m_fit.firstTime >= k_CHECK_SEC) {
                const auto c = solve(m_fit);
                const Eigen::Vector3d center = trackerCenter(now);
                if (c && horizontal(c->apply(center) - center) < 0.08 && std::abs(c->turn) < 12.0 * k_DEG && std::abs(m_floorMoved) < k_OFF_VERTICAL_METERS) {
                    m_floorMoved = 0.0;
                    m_state = State::Learning;
                    m_event = Event::NotNeeded;
                    return std::nullopt;
                }
                m_fit = {};
            }
        }

        if (!options.tPose || now.trackers.empty()) {
            m_recent.clear();
            return std::nullopt;
        }
        // the headset's own controllers say more, but they can be lying around while others are held
        Snapshot pose = now;
        const bool handsAreOff = !isTPose(now, false);
        if (handsAreOff) {
            pose.leftHand = now.leftHandWithTrackers;
            pose.rightHand = now.rightHandWithTrackers;
        }
        if (handsAreOff != m_recentHandsAreOff)
            m_recent.clear();
        m_recentHandsAreOff = handsAreOff;
        if (handsAreOff && !isTPose(pose, true)) {
            m_recent.clear();
            return std::nullopt;
        }
        m_recent.push_back(pose);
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
        if (now.head && !now.room.empty() && !m_keepRoom)
            m_room = now.room;
        return refine(now);
    }
    return std::nullopt;
}

}
