// Simulated walks for the re-entry analysis. Build with -DSPACECAL_BUILD_TESTS=ON, then run
// ReentryAnalysisTest. Exits non-zero on failure.

#include "reentry_analysis.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

using namespace spacecal::reentry;

namespace {
constexpr double k_PI = 3.14159265358979323846;
int g_failures = 0;

void check(bool ok, const char* what)
{
    std::printf("[%s] %s\n", ok ? " OK " : "FAIL", what);
    if (!ok)
        g_failures++;
}

Eigen::Quaterniond yawQuat(double yaw)
{
    return Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitY()));
}

// A rigid change of the base-station system relative to the headset system:
// rotate by `yaw` about a vertical axis through `pivot`, then translate by `shift`.
struct Jump {
    double yaw = 0.0;
    Eigen::Vector3d pivot = Eigen::Vector3d::Zero();
    Eigen::Vector3d shift = Eigen::Vector3d::Zero();

    Eigen::Vector3d apply(const Eigen::Vector3d& p) const { return pivot + rotateYaw(p - pivot, yaw) + shift; }
    Eigen::Quaterniond apply(const Eigen::Quaterniond& q) const { return yawQuat(yaw) * q; }
};

struct Body {
    Eigen::Vector3d feetCentre;
    double yaw; // facing
};

struct Frame {
    HeadSample head;
    TrackerSample waist;
};

const Eigen::Vector3d k_HEAD_LOCAL(0.0, 1.70, -0.08);
const Eigen::Vector3d k_WAIST_LOCAL(0.0, 1.00, 0.12); // tracker on the back of the belt
const Eigen::Quaterniond k_WAIST_MOUNT = Eigen::Quaterniond(Eigen::AngleAxisd(k_PI / 2, Eigen::Vector3d::UnitX())); // tracker face pointing backwards

Frame makeFrame(double t, const Body& b, bool headOn, bool trackerOn, const Jump& jump, std::mt19937& rng)
{
    std::normal_distribution<double> noise(0.0, 0.003);
    auto n3 = [&]() { return Eigen::Vector3d(noise(rng), noise(rng), noise(rng)); };

    Frame f;
    f.head.t = t;
    f.head.valid = headOn;
    f.head.pos = b.feetCentre + rotateYaw(k_HEAD_LOCAL, b.yaw) + n3();
    f.head.rot = yawQuat(b.yaw) * Eigen::Quaterniond(Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitX())); // looking slightly down

    const Eigen::Vector3d waistTrue = b.feetCentre + rotateYaw(k_WAIST_LOCAL, b.yaw);
    f.waist.valid = trackerOn;
    f.waist.pos = jump.apply(waistTrue) + n3();
    f.waist.rot = jump.apply(yawQuat(b.yaw) * k_WAIST_MOUNT);
    return f;
}

Body walkCircle(double t, double t0)
{
    const double w = 0.5, r = 1.5;
    const double a = w * (t - t0);
    Body b;
    b.feetCentre = Eigen::Vector3d(r * std::cos(a), 0.0, r * std::sin(a));
    // facing along the direction of travel: velocity = (-sin a, 0, cos a)
    b.yaw = yawOfDirection(Eigen::Vector3d(-std::sin(a), 0.0, std::cos(a)));
    return b;
}

// turn on the spot from yaw a to yaw b over 1.5 s
double turnTowards(double a, double b, double elapsed)
{
    const double k = std::clamp(elapsed / 1.5, 0.0, 1.0);
    return a + wrapAngle(b - a) * k;
}

double sampleRate = 30.0;

struct Result {
    std::vector<TrackerEvent> events;
};

Result runScenario(const Jump& jump, double standYawBefore, double standYawAfter, bool walkAfter = true, double timeoutSec = 180.0, double lowerHeadFrom = 1e9, double hiddenFrom = 1e9, double hiddenTo = 1e9)
{
    AnalysisSettings settings;
    settings.measureTimeoutSec = timeoutSec;
    TrackerAnalyzer analyzer(1, settings);
    std::mt19937 rng(1234);
    Result res;
    const double dt = 1.0 / sampleRate;
    const double headMax = 1.70;

    for (double t = 0.0; t < 60.0; t += dt) {
        Body b;
        bool headOn = true, trackerOn = true;
        Jump j; // identity before the loss

        if (t < 10.0) {
            b = walkCircle(t, 0.0);
        } else if (t < 15.0) {
            b = { walkCircle(10.0, 0.0).feetCentre, turnTowards(walkCircle(10.0, 0.0).yaw, standYawBefore, t - 10.0) }; // stop where the walk ended, then turn on the spot
        } else if (t < 30.0) {
            // headset off at 15 s, trackers lost 17 s .. 28 s
            b = { Eigen::Vector3d(3.0, 0.0, 3.0), 0.0 };
            headOn = false;
            trackerOn = !(t >= 17.0 && t < 28.0);
            if (t >= 28.0)
                j = jump;
        } else if (t < 42.0 && walkAfter) {
            b = walkCircle(t, 30.0);
            j = jump;
        } else {
            const double stopT = walkAfter ? 42.0 : 30.0;
            b = { walkCircle(stopT, 30.0).feetCentre, turnTowards(walkCircle(stopT, 30.0).yaw, standYawAfter, t - stopT) };
            j = jump;
        }

        // a 1 s dropout while walking, which must not count as a re-entry
        if (t >= 4.0 && t < 5.0)
            trackerOn = false;

        Frame f = makeFrame(t, b, headOn, trackerOn, j, rng);
        // bend down before leaving: the head drops 20 cm and looks at the floor, the waist stays put
        if (t >= lowerHeadFrom && t < 15.0) {
            f.head.pos.y() -= 0.20;
            f.head.rot = f.head.rot * Eigen::Quaterniond(Eigen::AngleAxisd(-0.6, Eigen::Vector3d::UnitX()));
        }
        // hidden poses come through as zeros
        if (t >= hiddenFrom && t < hiddenTo) {
            f.waist = TrackerSample {};
            f.waist.hidden = true;
        }
        analyzer.update(f.head, f.waist, headMax, 0, res.events);
    }
    return res;
}

Eigen::Vector3d expectedCalmJump(const Jump& jump, double yawBefore, double yawAfter, bool walkAfter = true)
{
    // where the waist appears relative to the head, in the head's yaw frame
    auto rel = [&](const Jump& j, double yaw, const Eigen::Vector3d& feet) {
        const Eigen::Vector3d head = feet + rotateYaw(k_HEAD_LOCAL, yaw);
        const Eigen::Vector3d waist = j.apply(feet + rotateYaw(k_WAIST_LOCAL, yaw));
        return rotateYaw(waist - head, -yaw);
    };
    return rel(jump, yawAfter, walkCircle(walkAfter ? 42.0 : 30.0, 30.0).feetCentre) - rel(Jump {}, yawBefore, walkCircle(10.0, 0.0).feetCentre);
}

const JumpMeasurement* findJump(const Result& r)
{
    for (const auto& e : r.events)
        if (e.type == TrackerEventType::JumpMeasured)
            return &*e.jump;
    return nullptr;
}

int countType(const Result& r, TrackerEventType type)
{
    int n = 0;
    for (const auto& e : r.events)
        n += e.type == type;
    return n;
}
}

int main()
{
    // helpers
    {
        const Eigen::Vector3d v(0.3, 0.1, -0.7);
        check(std::abs(yawOfDirection(rotateYaw(Eigen::Vector3d(0, 0, -1), 0.7)) - 0.7) < 1e-9, "yawOfDirection inverts rotateYaw");
        check(std::abs(yawFromRotation(yawQuat(-1.1)) + 1.1) < 1e-9, "yawFromRotation matches a pure yaw rotation");
        check((rotateYaw(rotateYaw(v, 0.4), -0.4) - v).norm() < 1e-12, "rotateYaw round trip");
        check(std::abs(wrapAngle(3 * k_PI) - k_PI) < 1e-9 || std::abs(wrapAngle(3 * k_PI) + k_PI) < 1e-9, "wrapAngle");
    }

    struct Case {
        const char* name;
        Jump jump;
        double yawBefore, yawAfter;
    };
    const Case cases[] = {
        { "no jump", Jump {}, 0.3, 1.2 },
        { "translation only (30 cm, 20 cm)", Jump { 0.0, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.30, 0.0, -0.20) }, 0.3, 1.2 },
        { "yaw 8 deg about a far pivot + shift", Jump { 8.0 * k_PI / 180.0, Eigen::Vector3d(2.0, 0.0, 1.0), Eigen::Vector3d(0.25, 0.02, -0.15) }, 0.3, 1.2 },
        { "large jump: yaw -25 deg, 1.2 m", Jump { -25.0 * k_PI / 180.0, Eigen::Vector3d(-1.0, 0.0, 0.5), Eigen::Vector3d(1.0, 0.0, 0.6) }, -2.0, 0.8 },
    };

    for (size_t n = 0; n < 2 * std::size(cases); n++) {
        const auto& c = cases[n % std::size(cases)];
        sampleRate = n < std::size(cases) ? 30.0 : 15.0; // the second is the default
        std::printf("\n== %s, %.0f samples a second ==\n", c.name, sampleRate);
        Result r = runScenario(c.jump, c.yawBefore, c.yawAfter);
        check(countType(r, TrackerEventType::Dropout) == 1, "the 1 s dropout is reported as a dropout");
        check(countType(r, TrackerEventType::Regained) == 1, "exactly one re-entry");
        const JumpMeasurement* jm = findJump(r);
        check(jm != nullptr, "jump measured");
        if (!jm)
            continue;
        check(!jm->timedOut, "jump measured before the timeout");
        const Eigen::Vector3d exp = expectedCalmJump(c.jump, c.yawBefore, c.yawAfter);
        const double expYawDeg = c.jump.yaw * 180.0 / k_PI;
        std::printf("   calm:  d=(%.3f, %.3f, %.3f) expected (%.3f, %.3f, %.3f); yaw %.2f expected %.2f deg\n",
            jm->calmDx, jm->calmDy, jm->calmDz, exp.x(), exp.y(), exp.z(), jm->calmDyawDeg, expYawDeg);
        std::printf("   walk:  yaw %.2f expected %.2f deg\n", jm->walkDyawDeg, expYawDeg);
        check(std::abs(jm->calmDx - exp.x()) < 0.01 && std::abs(jm->calmDy - exp.y()) < 0.01 && std::abs(jm->calmDz - exp.z()) < 0.01, "calm translation within 1 cm");
        check(std::abs(jm->calmDyawDeg - expYawDeg) < 0.5, "calm yaw within 0.5 deg");
        check(std::abs(jm->walkDyawDeg - expYawDeg) < 2.0, "walking yaw within 2 deg");
        if (c.jump.yaw == 0.0) {
            std::printf("   world: (%.3f, %.3f) expected (%.3f, %.3f)\n", jm->worldDx, jm->worldDz, c.jump.shift.x(), c.jump.shift.z());
            check(std::abs(jm->worldDx - c.jump.shift.x()) < 0.01 && std::abs(jm->worldDz - c.jump.shift.z()) < 0.01, "pure shift shows up unchanged in world axes");
        }
    }

    {
        std::printf("\n== standing only after re-entry (no walk) ==\n");
        Jump j { 0.0, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.1, 0.0, 0.1) };
        Result r = runScenario(j, 0.0, 0.0, /* walkAfter */ false, /* timeoutSec */ 20.0);
        const JumpMeasurement* jm = findJump(r);
        check(jm != nullptr && jm->timedOut && !std::isnan(jm->calmHorizontal) && std::isnan(jm->walkDyawDeg), "reports the calm estimate at timeout when no walk happens");
    }

    {
        std::printf("\n== bends down right before leaving ==\n");
        Jump j { 0.0, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.1, 0.02, 0.1) };
        Result r = runScenario(j, 0.3, 1.2, true, 180.0, 13.5);
        const JumpMeasurement* jm = findJump(r);
        const Eigen::Vector3d exp = expectedCalmJump(j, 0.3, 1.2);
        check(jm && !jm->noMatchingStance && std::abs(jm->calmDy - exp.y()) < 0.01 && std::abs(jm->calmDx - exp.x()) < 0.01 && std::abs(jm->calmDz - exp.z()) < 0.01, "uses the earlier upright snapshot, not the bent-down one");
    }
    {
        std::printf("\n== only ever bent down before leaving ==\n");
        Result r = runScenario(Jump {}, 0.3, 1.2, true, 25.0, 10.0);
        const JumpMeasurement* jm = findJump(r);
        check(jm && jm->noMatchingStance && std::isnan(jm->calmDy), "reports no standing jump instead of a wrong one");
    }

    {
        std::printf("\n== SteamVR keyboard open for 5 s while standing, after re-entry ==\n");
        Jump j { 0.0, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.1, 0.02, 0.1) };
        Result r = runScenario(j, 0.3, 1.2, true, 180.0, 1e9, 43.0, 48.0);
        const JumpMeasurement* jm = findJump(r);
        const Eigen::Vector3d exp = expectedCalmJump(j, 0.3, 1.2);
        check(countType(r, TrackerEventType::Regained) == 1 && countType(r, TrackerEventType::Lost) == 2, "hidden poses are not a loss or a re-entry");
        check(jm && jm->calmAfter && jm->calmAfter->t > 48.0 && std::abs(jm->calmDx - exp.x()) < 0.01 && std::abs(jm->calmDy - exp.y()) < 0.01 && std::abs(jm->calmDz - exp.z()) < 0.01, "and don't disturb the measurement");
    }
    {
        std::printf("\n== keyboard opened during a real loss ==\n");
        Result r = runScenario(Jump {}, 0.3, 1.2, true, 180.0, 1e9, 20.0, 25.0);
        check(countType(r, TrackerEventType::Regained) == 1 && countType(r, TrackerEventType::Lost) == 2, "the real re-entry still counts once");
    }

    std::printf("\n%s (%d failures)\n", g_failures ? "FAILED" : "PASSED", g_failures);
    return g_failures ? 1 : 0;
}
