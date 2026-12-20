// Two devices held together, next to ones that aren't.

#include "device_match.h"

#include <cmath>
#include <cstdio>

using namespace spacecal;

static int failures = 0;

static void check(bool ok, const char* what)
{
    std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    failures += ok ? 0 : 1;
}

static Eigen::Quaterniond wobble(double t, double speed, double phase)
{
    return Eigen::Quaterniond(Eigen::AngleAxisd(1.1 * std::sin(speed * t + phase), Eigen::Vector3d::UnitX()) * Eigen::AngleAxisd(0.9 * std::sin(1.37 * speed * t + 2 * phase), Eigen::Vector3d::UnitY()));
}

int main()
{
    const Eigen::Quaterniond space(Eigen::AngleAxisd(2.0, Eigen::Vector3d(1, 2, 3).normalized())), grip(Eigen::AngleAxisd(1.0, Eigen::Vector3d(3, -1, 2).normalized()));
    // 1 and 2: headset controllers, 5 to 7: the other system. 2 and 6 are held together
    const auto run = [&](double seconds, double speed, bool together, bool dropouts) {
        DeviceMatcher m;
        for (double t = 0; t < seconds; t += 0.05) {
            std::map<uint32_t, Eigen::Quaterniond> r;
            r[1] = wobble(t, 0.6, 1.0);
            r[2] = wobble(t, speed, 0.0);
            r[5] = space * wobble(t, 0.8, 2.0);
            if (!dropouts || std::fmod(t, 1.0) > 0.25)
                r[6] = together ? space * wobble(t - 0.02, speed, 0.0) * grip : space * wobble(t, 1.1, 4.0);
            r[7] = space;
            m.add(t, r);
        }
        return m.find({ 1, 2 }, { 5, 6, 7 });
    };
    auto m = run(6, 2.0, true, false);
    check(m && m->reference == 2 && m->target == 6, "finds the pair, and which one is the reference");
    m = run(6, 2.0, true, true);
    check(m && m->reference == 2 && m->target == 6, "also when the tracker drops out now and then");
    check(!run(3, 2.0, true, false), "waits for enough movement");
    check(!run(6, 2.0, false, false), "nothing when none are held together");
    check(!run(6, 0.0, true, false), "nothing when they're held still");
    std::printf("%d failed\n", failures);
    return failures;
}
