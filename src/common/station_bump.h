#pragma once

// Notices when a base station was bumped or moved.
//
// SteamVR measures trackers from the base stations, and keeps assuming a station is where it was. When one is
// knocked, every tracker it sees moves with it, at the same instant and by one rigid turn, while the headset (and
// the room) didn't move. SteamVR doesn't correct that by itself, so the trackers stay off until the next calibration.
//
// This only notices it. Nothing here changes any pose.
//
// How: whenever all trackers have been still for a moment, their positions are remembered. The next time they're
// all still, they're compared with that. It's a bump when:
// - every tracker moved, as one rigid piece (the distances between them stayed the same),
// - they all started moving at the same instant (a body never moves the waist and both feet in the same frame),
// - the headset didn't come along with them (walking somewhere moves the headset too), and didn't move half as far
//   or more the same way (leaning while shifting in a seat can take it further than them),
// - and SteamVR didn't change its own estimate of the stations or switch stations in between.
//
// Tested against a recording of a real bump (a station rocked and set back about 3 degrees turned, trackers off by
// 4 to 7 inches) and 3.5 hours of normal play from two different setups, where it found nothing.
//
// Pure geometry: shared by the overlay and the unit tests, no SteamVR needed.

#include <Eigen/Geometry>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace spacecal::station_bump {

constexpr double k_STILL_SPEED = 0.03; // m/s. slower than this counts as still
constexpr double k_STILL_SECONDS = 1.0; // for this long
constexpr double k_MIN_SHIFT = 0.05; // m, every tracker has to move at least this far
constexpr double k_SAME_SHAPE = 0.03; // m, the distances between trackers may change by this much
constexpr double k_RIGID_FIT = 0.02; // m, how well one rigid move has to explain where they went
constexpr double k_HEAD_ALONG = 0.075; // m, the headset not following them by more than this...
constexpr double k_HEAD_ALONG_RATIO = 0.5; // ...and by more than this much of how far they moved
constexpr double k_HEAD_SAME_WAY_COS = 0.7; // ...or the headset moving within about 45 degrees of their direction
constexpr double k_HEAD_LEAN_MAX = 0.5; // m, by no more than a lean or a seat shift
constexpr double k_SAME_INSTANT = 0.3; // s, between the first and the last tracker starting to move
constexpr double k_START_MOVING = 0.02; // m, counts as having started moving
constexpr double k_FRAME_CHANGE = 0.01; // m, SteamVR re-estimating a station, or switching to another one
constexpr double k_MAX_GAP = 120.0; // s, older still moments aren't compared with
constexpr size_t k_MIN_DEVICES = 3; // with two, raising both arms or stepping sideways looks the same
constexpr double k_WANTED_INTERVAL = 0.2; // s, it needs to be updated at least this often to tell when things started moving

struct Device {
    std::string serial;
    Eigen::Vector3d pos; // where it is in the room, after calibration
    Eigen::Vector3d frame; // SteamVR's world-from-driver translation for it, which belongs to the station it's measured from
};

struct Found {
    double sinceTime = 0.0; // when they were last still where they belonged
    double maxShift = 0.0; // m, the tracker that moved furthest
    double minShift = 0.0; // m, the one that moved least
};

// rigid move (rotation + translation) that best maps `from` onto `to`. Returns the worst leftover distance
inline double rigidFitError(const std::vector<Eigen::Vector3d>& from, const std::vector<Eigen::Vector3d>& to)
{
    const size_t n = from.size();
    if (n < 3)
        return 0.0; // two points always fit; the same-shape check covers them
    Eigen::Vector3d cf = Eigen::Vector3d::Zero(), ct = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < n; i++) {
        cf += from[i];
        ct += to[i];
    }
    cf /= (double)n;
    ct /= (double)n;
    Eigen::Matrix3d h = Eigen::Matrix3d::Zero();
    for (size_t i = 0; i < n; i++)
        h += (from[i] - cf) * (to[i] - ct).transpose();
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(h, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d d = Eigen::Matrix3d::Identity();
    d(2, 2) = (svd.matrixV() * svd.matrixU().transpose()).determinant() < 0.0 ? -1.0 : 1.0;
    const Eigen::Matrix3d r = svd.matrixV() * d * svd.matrixU().transpose();
    double worst = 0.0;
    for (size_t i = 0; i < n; i++)
        worst = std::max(worst, (r * (from[i] - cf) + ct - to[i]).norm());
    return worst;
}

class Detector {
public:
    void reset()
    {
        m_hasBase = false;
        m_hasPrev = false;
        m_stillSince.reset();
        m_serials.clear();
        m_frames.clear();
        m_startedMoving.clear();
        m_found = false;
    }

    // Call regularly with every tracker of the calibrated tracking system and the headset's position, or with
    // allTracking false when any of them isn't tracking right now. Returns the bump once, when it's found.
    std::optional<Found> update(double time, const std::vector<Device>& devices, bool allTracking, const std::optional<Eigen::Vector3d>& head)
    {
        if (!allTracking || !head || devices.size() < k_MIN_DEVICES) {
            reset();
            return std::nullopt;
        }
        std::vector<const Device*> sorted;
        for (const auto& d : devices)
            sorted.push_back(&d);
        std::sort(sorted.begin(), sorted.end(), [](const Device* a, const Device* b) { return a->serial < b->serial; });
        std::vector<std::string> serials;
        std::vector<Eigen::Vector3d> pos, frames;
        for (const Device* d : sorted) {
            serials.push_back(d->serial);
            pos.push_back(d->pos);
            frames.push_back(d->frame);
        }

        // a different set of trackers, or SteamVR moved its idea of a station: that's not a bump, start over
        bool sameFrames = serials == m_serials;
        for (size_t i = 0; sameFrames && i < frames.size(); i++)
            sameFrames = (frames[i] - m_frames[i]).norm() <= k_FRAME_CHANGE;
        if (!m_serials.empty() && !sameFrames)
            reset();
        m_serials = serials;
        m_frames = frames;

        bool still = false;
        if (m_hasPrev) {
            const double dt = std::max(time - m_prevTime, 1e-3);
            double fastest = 0.0;
            for (size_t i = 0; i < pos.size(); i++)
                fastest = std::max(fastest, (pos[i] - m_prev[i]).norm() / dt);
            still = fastest < k_STILL_SPEED;
        }
        m_prev = pos;
        m_prevTime = time;
        m_hasPrev = true;

        if (m_hasBase) {
            for (size_t i = 0; i < pos.size(); i++) {
                if ((pos[i] - m_base[i]).norm() > k_START_MOVING && !m_startedMoving.count(serials[i]))
                    m_startedMoving[serials[i]] = time;
            }
        }

        if (!still) {
            m_stillSince.reset();
            return std::nullopt;
        }
        if (!m_stillSince)
            m_stillSince = time;
        if (time - *m_stillSince < k_STILL_SECONDS)
            return std::nullopt;

        if (!m_hasBase || time - m_baseTime > k_MAX_GAP) {
            setBase(time, pos, *head);
            return std::nullopt;
        }

        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        double minShift = INFINITY, maxShift = 0.0;
        for (size_t i = 0; i < pos.size(); i++) {
            const Eigen::Vector3d shift = pos[i] - m_base[i];
            mean += shift;
            minShift = std::min(minShift, shift.norm());
            maxShift = std::max(maxShift, shift.norm());
        }
        mean /= (double)pos.size();
        const Eigen::Vector3d headMoved = *head - m_baseHead;
        const double notAlong = std::hypot(headMoved.x() - mean.x(), headMoved.z() - mean.z());
        // the headset moving the same way as the trackers, as far as half their shift or more: leaning while shifting in a
        // seat can take it further than them, which the check above doesn't count as coming along. Only a short move
        // (not someone carrying the headset off) mostly in their direction counts, and at least 5 cm, so a shift that is
        // mostly up or down isn't ruled out by the headset wobbling
        const double sideways = std::hypot(mean.x(), mean.z());
        const double headSideways = std::hypot(headMoved.x(), headMoved.z());
        const double headSameWay = sideways > 1e-6 ? (headMoved.x() * mean.x() + headMoved.z() * mean.z()) / sideways : 0.0;
        const bool headLeanedAlong = headSameWay >= std::max(k_MIN_SHIFT, k_HEAD_ALONG_RATIO * sideways)
            && headSameWay >= k_HEAD_SAME_WAY_COS * headSideways && headSideways <= k_HEAD_LEAN_MAX;
        // nothing moved, or the headset came along (walked somewhere, or moved the same way): this is where they belong now
        if (minShift < k_MIN_SHIFT || notAlong < std::max(k_HEAD_ALONG, k_HEAD_ALONG_RATIO * mean.norm())
            || headLeanedAlong) {
            setBase(time, pos, *head);
            return std::nullopt;
        }

        // moved without the headset. keep comparing with where they belonged, until it's clear
        if (m_found || maxDistanceChange(pos) > k_SAME_SHAPE || rigidFitError(m_base, pos) > k_RIGID_FIT)
            return std::nullopt;
        if (m_startedMoving.size() < pos.size())
            return std::nullopt;
        double first = INFINITY, last = -INFINITY;
        for (const auto& [serial, t] : m_startedMoving) {
            first = std::min(first, t);
            last = std::max(last, t);
        }
        if (last - first > k_SAME_INSTANT)
            return std::nullopt;
        m_found = true;
        return Found { m_baseTime, maxShift, minShift };
    }

private:
    void setBase(double time, const std::vector<Eigen::Vector3d>& pos, const Eigen::Vector3d& head)
    {
        m_base = pos;
        m_baseTime = time;
        m_baseHead = head;
        m_hasBase = true;
        m_startedMoving.clear();
        m_found = false;
    }

    double maxDistanceChange(const std::vector<Eigen::Vector3d>& pos) const
    {
        double worst = 0.0;
        for (size_t i = 0; i < pos.size(); i++)
            for (size_t j = i + 1; j < pos.size(); j++)
                worst = std::max(worst, std::abs((pos[i] - pos[j]).norm() - (m_base[i] - m_base[j]).norm()));
        return worst;
    }

    bool m_hasBase = false;
    std::vector<Eigen::Vector3d> m_base;
    double m_baseTime = 0.0;
    Eigen::Vector3d m_baseHead = Eigen::Vector3d::Zero();

    bool m_hasPrev = false;
    std::vector<Eigen::Vector3d> m_prev;
    double m_prevTime = 0.0;
    std::optional<double> m_stillSince;

    std::vector<std::string> m_serials;
    std::vector<Eigen::Vector3d> m_frames;
    std::map<std::string, double> m_startedMoving;
    bool m_found = false;
};

}
