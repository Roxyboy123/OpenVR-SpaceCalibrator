// Tests for src/common/station_bump.h, with trackers placed like the 2026-12-20 rock test: three trackers on the
// floor and a chair, 2 to 3 m from a base station that got knocked about 3 degrees.
#include "station_bump.h"

#include <cstdio>

using namespace spacecal::station_bump;

static int failures = 0;
#define CHECK(cond)                                                    \
    do {                                                               \
        if (!(cond)) {                                                 \
            std::printf("FAILED line %d: %s\n", __LINE__, #cond);      \
            failures++;                                                \
        }                                                              \
    } while (0)

static const Eigen::Vector3d k_STATION(-1.10, 1.18, -1.45);
static const Eigen::Vector3d k_FRAME(-0.64, -0.18, -1.15);

static std::vector<Device> trackers(const std::vector<Eigen::Vector3d>& pos, const Eigen::Vector3d& frame = k_FRAME)
{
    std::vector<Device> out;
    for (size_t i = 0; i < pos.size(); i++)
        out.push_back({ "LHR-" + std::to_string(i), pos[i], frame });
    return out;
}

static std::vector<Eigen::Vector3d> start()
{
    return { { -0.16, 0.01, -0.20 }, { 0.70, 0.57, 0.55 }, { -0.12, 0.04, 0.56 } };
}

// the station turned by `degrees` around its own spot
static std::vector<Eigen::Vector3d> knocked(const std::vector<Eigen::Vector3d>& pos, double degrees)
{
    const Eigen::AngleAxisd turn(degrees * EIGEN_PI / 180.0, Eigen::Vector3d(0.04, -0.95, 0.32).normalized());
    std::vector<Eigen::Vector3d> out;
    for (const auto& p : pos)
        out.push_back(turn * (p - k_STATION) + k_STATION);
    return out;
}

// feeds the same thing for `seconds` at 10 Hz, returns whether it found a bump
static bool hold(Detector& d, double& t, const std::vector<Device>& devices, const Eigen::Vector3d& head, double seconds)
{
    bool found = false;
    for (double end = t + seconds; t < end; t += 0.1)
        found |= d.update(t, devices, true, head).has_value();
    return found;
}

static void knockedStation()
{
    Detector d;
    double t = 0.0;
    const Eigen::Vector3d head(0.1, 1.4, -0.7);
    CHECK(!hold(d, t, trackers(start()), head, 3.0));
    // knocked in one frame, then wobbles and settles a bit turned
    CHECK(!hold(d, t, trackers(knocked(start(), 1.0)), head, 0.3));
    CHECK(!hold(d, t, trackers(knocked(start(), 4.5)), head, 0.3));
    CHECK(hold(d, t, trackers(knocked(start(), 3.3)), head, 3.0));
    // only once
    CHECK(!hold(d, t, trackers(knocked(start(), 3.3)), head, 3.0));
}

static void knockedWhileSomeoneCarriesTheHeadset()
{
    Detector d;
    double t = 0.0;
    CHECK(!hold(d, t, trackers(start()), Eigen::Vector3d(0.1, 1.4, -0.7), 3.0));
    CHECK(!hold(d, t, trackers(knocked(start(), 3.3)), Eigen::Vector3d(-1.0, 1.5, 0.1), 0.2));
    CHECK(hold(d, t, trackers(knocked(start(), 3.3)), Eigen::Vector3d(-1.3, 1.5, -0.5), 3.0));
}

static void stationThatLandsBackInPlace()
{
    Detector d;
    double t = 0.0;
    const Eigen::Vector3d head(0.1, 1.4, -0.7);
    CHECK(!hold(d, t, trackers(start()), head, 3.0));
    CHECK(!hold(d, t, trackers(knocked(start(), 3.0)), head, 0.3));
    CHECK(!hold(d, t, trackers(knocked(start(), 0.5)), head, 3.0));
}

static void walkingSomewhereWithTheHeadset()
{
    Detector d;
    double t = 0.0;
    const Eigen::Vector3d step(0.4, 0.0, 0.3);
    CHECK(!hold(d, t, trackers(start()), Eigen::Vector3d(0.1, 1.4, -0.7), 3.0));
    std::vector<Eigen::Vector3d> moved;
    for (const auto& p : start())
        moved.push_back(p + step);
    CHECK(!hold(d, t, trackers(moved), Eigen::Vector3d(0.1, 1.4, -0.7) + step, 3.0));
}

static void trackersStartingToMoveAtDifferentTimes()
{
    Detector d;
    double t = 0.0;
    const Eigen::Vector3d head(0.1, 1.4, -0.7);
    const auto before = start();
    const auto after = knocked(start(), 3.3);
    CHECK(!hold(d, t, trackers(before), head, 3.0));
    CHECK(!hold(d, t, trackers({ after[0], before[1], before[2] }), head, 0.5));
    CHECK(!hold(d, t, trackers({ after[0], after[1], before[2] }), head, 0.5));
    CHECK(!hold(d, t, trackers(after), head, 3.0));
}

static void oneTrackerMoved()
{
    Detector d;
    double t = 0.0;
    const Eigen::Vector3d head(0.1, 1.4, -0.7);
    auto pos = start();
    CHECK(!hold(d, t, trackers(pos), head, 3.0));
    pos[1] += Eigen::Vector3d(0.2, 0.0, 0.0);
    CHECK(!hold(d, t, trackers(pos), head, 3.0));
}

static void trackersMovingApart()
{
    Detector d;
    double t = 0.0;
    const Eigen::Vector3d head(0.1, 1.4, -0.7);
    auto pos = start();
    CHECK(!hold(d, t, trackers(pos), head, 3.0));
    pos[0] += Eigen::Vector3d(0.1, 0.0, 0.0);
    pos[1] += Eigen::Vector3d(0.2, 0.0, 0.1);
    pos[2] += Eigen::Vector3d(0.1, 0.0, 0.2);
    CHECK(!hold(d, t, trackers(pos), head, 3.0));
}

// SteamVR re-estimating a station moves everything too, and the station hold handles that
static void steamVrMovingItsEstimate()
{
    Detector d;
    double t = 0.0;
    const Eigen::Vector3d head(0.1, 1.4, -0.7);
    CHECK(!hold(d, t, trackers(start()), head, 3.0));
    CHECK(!hold(d, t, trackers(knocked(start(), 3.3), k_FRAME + Eigen::Vector3d(0.0, 0.05, 0.0)), head, 3.0));
}

static void trackerLosingTracking()
{
    Detector d;
    double t = 0.0;
    const Eigen::Vector3d head(0.1, 1.4, -0.7);
    CHECK(!hold(d, t, trackers(start()), head, 3.0));
    CHECK(!d.update(t, trackers(start()), false, head).has_value());
    t += 0.1;
    CHECK(!hold(d, t, trackers(knocked(start(), 3.3)), head, 3.0));
}

static void needsTheHeadsetAndTwoTrackers()
{
    Detector d;
    double t = 0.0;
    const auto one = std::vector<Eigen::Vector3d> { start()[0] };
    CHECK(!hold(d, t, trackers(one), Eigen::Vector3d(0.1, 1.4, -0.7), 3.0));
    CHECK(!hold(d, t, trackers(knocked(one, 3.3)), Eigen::Vector3d(0.1, 1.4, -0.7), 3.0));
    for (int i = 0; i < 40; i++, t += 0.1)
        CHECK(!d.update(t, trackers(i < 20 ? start() : knocked(start(), 3.3)), true, std::nullopt).has_value());
}

static void twoTrackers()
{
    Detector d;
    double t = 0.0;
    const Eigen::Vector3d head(0.1, 1.4, -0.7);
    const auto two = std::vector<Eigen::Vector3d> { start()[0], start()[2] };
    CHECK(!hold(d, t, trackers(two), head, 3.0));
    CHECK(!hold(d, t, trackers(knocked(two, 3.3)), head, 3.0)); // could be someone raising both arms
}

// a real seat shift, 2026-12-24: sitting, both feet and the waist slid 6 to 14 cm the same way in the same
// instant, as one piece, while leaning took the headset further the same way. Not a bump
static void shiftingInASeat()
{
    Detector d;
    double t = 0.0;
    const std::vector<Eigen::Vector3d> before { { -0.584, 0.752, -1.114 }, { -0.229, 0.104, -0.921 }, { -0.389, 0.125, -0.703 } };
    std::vector<Eigen::Vector3d> after;
    for (const auto& p : before)
        after.push_back(p + Eigen::Vector3d(-0.075, 0.0, -0.08));
    CHECK(!hold(d, t, trackers(before), Eigen::Vector3d(-0.545, 1.254, -0.905), 3.0));
    CHECK(!hold(d, t, trackers(after), Eigen::Vector3d(-0.692, 1.303, -1.087), 3.0));
}

// knocked while the person wearing the headset leans the other way, or to the side: still a bump
static void knockedWhileLeaning()
{
    const Eigen::Vector3d head(0.1, 1.4, -0.7);
    const auto k = knocked(start(), 3.3);
    Eigen::Vector3d moved = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < k.size(); i++)
        moved += (k[i] - start()[i]) / (double)k.size();
    moved.y() = 0.0;
    moved.normalize();
    const Eigen::Vector3d side(-moved.z(), 0.0, moved.x());
    for (const Eigen::Vector3d& lean : { Eigen::Vector3d(-0.15 * moved), Eigen::Vector3d(0.15 * side) }) {
        Detector d;
        double t = 0.0;
        CHECK(!hold(d, t, trackers(start()), head, 3.0));
        CHECK(hold(d, t, trackers(k), head + lean, 3.0));
    }
}

int main()
{
    knockedStation();
    knockedWhileSomeoneCarriesTheHeadset();
    stationThatLandsBackInPlace();
    walkingSomewhereWithTheHeadset();
    trackersStartingToMoveAtDifferentTimes();
    oneTrackerMoved();
    trackersMovingApart();
    steamVrMovingItsEstimate();
    trackerLosingTracking();
    needsTheHeadsetAndTwoTrackers();
    twoTrackers();
    shiftingInASeat();
    knockedWhileLeaning();
    if (failures == 0)
        std::printf("All station bump tests passed\n");
    return failures == 0 ? 0 : 1;
}
