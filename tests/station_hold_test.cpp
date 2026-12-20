// Tests for src/common/station_hold.h. Station poses are from a real two-station room.
#include "station_hold.h"

#include <cstdio>

using namespace spacecal::station_hold;

static int failures = 0;
#define CHECK(cond)                                                    \
    do {                                                               \
        if (!(cond)) {                                                 \
            std::printf("FAILED line %d: %s\n", __LINE__, #cond);      \
            failures++;                                                \
        }                                                              \
    } while (0)

struct FakePose {
    struct {
        double w, x, y, z;
    } qWorldFromDriverRotation;
    double vecWorldFromDriverTranslation[3];
    double vecPosition[3];
};

static Frame frame(double x, double y, double z, double qw, double qx, double qy, double qz)
{
    return { Eigen::Quaterniond(qw, qx, qy, qz).normalized(), Eigen::Vector3d(x, y, z) };
}
static Frame moved(Frame f, Eigen::Vector3d by, double degrees)
{
    f.pos += by;
    f.rot = Eigen::AngleAxisd(degrees * EIGEN_PI / 180.0, Eigen::Vector3d(1, 2, 3).normalized()) * f.rot;
    return f;
}
static FakePose poseIn(const Frame& f)
{
    return { { f.rot.w(), f.rot.x(), f.rot.y(), f.rot.z() }, { f.pos.x(), f.pos.y(), f.pos.z() }, { 0.5, -1.0, -2.0 } };
}
static Eigen::Vector3d world(const FakePose& p)
{
    const auto& q = p.qWorldFromDriverRotation;
    return Eigen::Quaterniond(q.w, q.x, q.y, q.z) * Eigen::Vector3d(p.vecPosition) + Eigen::Vector3d(p.vecWorldFromDriverTranslation);
}

int main()
{
    const Frame refs[2] = { frame(-0.638, -0.167, -1.149, 0.988, -0.056, 0.144, -0.011), frame(-3.279, 0.887, -3.695, 0.668, -0.214, -0.671, -0.240) };

    // a wandering estimate, up to the worst glitch recorded, must not move the tracker
    for (int s = 0; s < 2; s++) {
        const Eigen::Vector3d still = world(poseIn(refs[s]));
        for (const Frame& live : { refs[s], moved(refs[s], { 0.01, 0.07, -0.02 }, 1.1), moved(refs[s], { 0.6, -0.7, 0.3 }, 1.65) }) {
            CHECK(matchStation(live, refs, 2) == s);
            FakePose p = poseIn(live);
            CHECK(holdPose(p, refs, 2));
            CHECK((world(p) - still).norm() < 1e-9);
            CHECK(p.vecPosition[0] == 0.5 && p.vecPosition[1] == -1.0 && p.vecPosition[2] == -2.0);
        }
        // q and -q are the same rotation
        Frame negated = refs[s];
        negated.rot.coeffs() *= -1.0;
        CHECK(matchStation(negated, refs, 2) == s);
    }

    // a station that was really moved or turned, an unknown one, or no references: leave the pose alone
    for (const Frame& live : { moved(refs[0], { 2.0, 0.0, 1.0 }, 0.0), moved(refs[0], { 0.0, 0.0, 0.0 }, 40.0), frame(4, 2, 4, 1, 0, 0, 0) }) {
        FakePose p = poseIn(live);
        const Eigen::Vector3d before = world(p);
        CHECK(!holdPose(p, refs, 2));
        CHECK(world(p) == before);
    }
    CHECK(matchStation(refs[0], refs, 0) == k_NO_MATCH);

    // unlocated stations are all zeros, both live and as a reference
    const Frame zero = { Eigen::Quaterniond(0, 0, 0, 0), Eigen::Vector3d::Zero() };
    CHECK(matchStation(zero, refs, 2) == k_NO_MATCH);
    const Frame withZero[2] = { zero, refs[1] };
    CHECK(matchStation(refs[1], withZero, 2) == 1);
    Frame nan = refs[0];
    nan.pos.x() = NAN;
    CHECK(matchStation(nan, refs, 2) == k_NO_MATCH);

    // two references too alike to tell apart: don't guess
    const Frame twins[2] = { refs[0], moved(refs[0], { 0.05, 0.0, 0.0 }, 0.0) };
    CHECK(matchStation(moved(refs[0], { 0.025, 0.0, 0.0 }, 0.0), twins, 2) == k_NO_MATCH);

    // links: the average beats a wandering estimate, and gives the same answer from either side
    StationLink link;
    const Frame truth = relativeTo(refs[0], refs[1]);
    CHECK((compose(refs[0], truth).pos - refs[1].pos).norm() < 1e-9);
    for (int i = 0; i < 1200; i++)
        CHECK(updateLink(link, refs[0], moved(refs[1], { i % 2 ? 0.04 : -0.04, 0.0, 0.0 }, i % 2 ? 1.0 : -1.0), 1.0));
    CHECK(link.seconds == 1200.0);
    Frame second = moved(refs[1], { 0.04, 0.0, 0.0 }, 1.0);
    CHECK(applyLink(link, refs[0], second));
    CHECK((second.pos - refs[1].pos).norm() < 0.001 && second.rot.angularDistance(refs[1].rot) < 0.001);
    Frame first = moved(refs[0], { 0.04, 0.0, 0.0 }, 1.0);
    CHECK(applyLink(reversed(link), refs[1], first));
    CHECK((first.pos - refs[0].pos).norm() < 0.002 && first.rot.angularDistance(refs[0].rot) < 0.001);

    // glitches and unlocated stations don't count, and a station that was moved isn't put back
    const Frame learned = link.relative;
    CHECK(!updateLink(link, refs[0], moved(refs[1], { 0.5, 0.0, 0.0 }, 0.0), 1.0));
    CHECK(!updateLink(link, refs[0], moved(refs[1], { 0.0, 0.0, 0.0 }, 10.0), 1.0));
    CHECK(!updateLink(link, refs[0], zero, 1.0));
    CHECK(link.relative.pos == learned.pos && link.seconds == 1200.0);
    second = moved(refs[1], { 0.5, 0.0, 0.0 }, 0.0);
    const Eigen::Vector3d movedTo = second.pos;
    CHECK(!applyLink(link, refs[0], second) && second.pos == movedTo);

    // too little data: not used yet
    StationLink fresh;
    CHECK(updateLink(fresh, refs[0], refs[1], 60.0));
    second = moved(refs[1], { 0.04, 0.0, 0.0 }, 0.0);
    CHECK(!applyLink(fresh, refs[0], second));

    std::printf(failures ? "%d checks failed\n" : "all station hold checks passed\n", failures);
    return failures ? 1 : 0;
}
