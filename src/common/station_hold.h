#pragma once

// Holds lighthouse base stations at the poses they had when the calibration was made.
//
// SteamVR measures each tracker relative to one base station and keeps re-estimating where that station
// is. The station's estimated pose is the tracker's world-from-driver transform, so whenever the estimate
// changes, every tracker seen by that station moves even though nothing in the room did. Replacing the
// live estimate with the one the calibration was computed against removes that movement.
//
// Pure geometry: shared by the driver, the overlay and the unit tests, no SteamVR needed.

#include <Eigen/Geometry>

#include <cmath>
#include <cstddef>

namespace spacecal::station_hold {

struct Frame {
    Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
};

// The estimate normally wanders by centimetres; the worst seen while recording was 0.97 m and 1.65 degrees.
constexpr double k_MAX_OFFSET_METERS = 1.5;
constexpr double k_MAX_ANGLE_RAD = 15.0 * 3.14159265358979323846 / 180.0;
// the best match has to be this many times closer than the runner-up, or we can't tell the stations apart
constexpr double k_MIN_SEPARATION_RATIO = 2.0;

constexpr int k_NO_MATCH = -1;

// SteamVR reports all zeros for a station it hasn't located yet
inline bool isUsable(const Frame& f)
{
    return f.pos.allFinite() && f.rot.coeffs().allFinite() && std::abs(f.rot.norm() - 1.0) < 0.01;
}

// Index of the reference that is the same physical station as `live`, or k_NO_MATCH.
inline int matchStation(const Frame& live, const Frame* references, size_t count)
{
    if (!isUsable(live))
        return k_NO_MATCH;

    int best = k_NO_MATCH;
    double bestScore = INFINITY;
    double secondScore = INFINITY;
    for (size_t i = 0; i < count; i++) {
        if (!isUsable(references[i]))
            continue;
        // one metre counts the same as one radian
        const double score = (live.pos - references[i].pos).norm() + live.rot.angularDistance(references[i].rot);
        if (score < bestScore) {
            secondScore = bestScore;
            bestScore = score;
            best = (int)i;
        } else if (score < secondScore) {
            secondScore = score;
        }
    }
    if (best == k_NO_MATCH)
        return k_NO_MATCH;
    if ((live.pos - references[best].pos).norm() > k_MAX_OFFSET_METERS || live.rot.angularDistance(references[best].rot) > k_MAX_ANGLE_RAD)
        return k_NO_MATCH;
    if (secondScore < bestScore * k_MIN_SEPARATION_RATIO)
        return k_NO_MATCH;
    return best;
}

// Same thing on a vr::DriverPose_t. Templated because the driver and the overlay each have their own definition.
// Returns false and leaves the pose alone when no reference matches.
template <typename DriverPose>
inline bool holdPose(DriverPose& pose, const Frame* references, size_t count)
{
    Frame live;
    live.rot = Eigen::Quaterniond(pose.qWorldFromDriverRotation.w, pose.qWorldFromDriverRotation.x, pose.qWorldFromDriverRotation.y, pose.qWorldFromDriverRotation.z);
    live.pos = Eigen::Vector3d(pose.vecWorldFromDriverTranslation[0], pose.vecWorldFromDriverTranslation[1], pose.vecWorldFromDriverTranslation[2]);
    const int i = matchStation(live, references, count);
    if (i == k_NO_MATCH)
        return false;
    const Frame& held = references[i];
    pose.qWorldFromDriverRotation.w = held.rot.w();
    pose.qWorldFromDriverRotation.x = held.rot.x();
    pose.qWorldFromDriverRotation.y = held.rot.y();
    pose.qWorldFromDriverRotation.z = held.rot.z();
    for (int k = 0; k < 3; k++)
        pose.vecWorldFromDriverTranslation[k] = held.pos[k];
    return true;
}

// Where one station is as seen from another, averaged over time.
//
// SteamVR's idea of this wanders by a few centimetres. Holding two stations at poses from a single moment
// keeps that moment's error, and a tracker hops by it whenever it switches stations.
struct StationLink {
    Frame relative; // pose of the second station in the frame of the first
    double seconds = 0.0; // how much data is behind it
};

constexpr double k_LINK_MIN_SECONDS = 10.0 * 60.0; // not trusted before this
constexpr double k_LINK_MAX_SECONDS = 2.0 * 60.0 * 60.0; // old data fades after this, so it can follow slow changes
// further off than this is a glitch, or a station that was really moved
constexpr double k_LINK_MAX_OFFSET_METERS = 0.15;
constexpr double k_LINK_MAX_ANGLE_RAD = 3.0 * 3.14159265358979323846 / 180.0;

inline Frame relativeTo(const Frame& from, const Frame& to)
{
    const Eigen::Quaterniond inverse = from.rot.conjugate();
    return { (inverse * to.rot).normalized(), inverse * (to.pos - from.pos) };
}

inline Frame compose(const Frame& from, const Frame& relative)
{
    return { (from.rot * relative.rot).normalized(), from.pos + from.rot * relative.pos };
}

inline bool linkAgrees(const StationLink& link, const Frame& relative)
{
    return (link.relative.pos - relative.pos).norm() <= k_LINK_MAX_OFFSET_METERS && link.relative.rot.angularDistance(relative.rot) <= k_LINK_MAX_ANGLE_RAD;
}

// Adds `seconds` of both stations being at these poses. Returns false if it doesn't fit what's known.
inline bool updateLink(StationLink& link, const Frame& first, const Frame& second, double seconds)
{
    if (!isUsable(first) || !isUsable(second) || !(seconds > 0.0))
        return false;
    const Frame relative = relativeTo(first, second);
    if (link.seconds <= 0.0) {
        link = { relative, seconds };
        return true;
    }
    if (!linkAgrees(link, relative))
        return false;
    link.seconds = std::fmin(link.seconds + seconds, k_LINK_MAX_SECONDS);
    const double weight = std::fmin(seconds / link.seconds, 1.0);
    link.relative.pos += weight * (relative.pos - link.relative.pos);
    link.relative.rot = link.relative.rot.slerp(weight, relative.rot).normalized();
    return true;
}

// Moves `second` to where the link says it is, given `first`. Leaves it alone if there's too little data, or
// if the two disagree so much that the station was probably moved.
inline bool applyLink(const StationLink& link, const Frame& first, Frame& second)
{
    if (link.seconds < k_LINK_MIN_SECONDS || !linkAgrees(link, relativeTo(first, second)))
        return false;
    second = compose(first, link.relative);
    return true;
}

inline StationLink reversed(const StationLink& link)
{
    return { relativeTo(link.relative, Frame {}), link.seconds };
}

}
