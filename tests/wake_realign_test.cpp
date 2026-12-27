// A simulated person with three trackers, whose headset sleeps and wakes up in a moved room map.

#include "wake_realign.h"

#include <cmath>
#include <cstdio>

using namespace spacecal::wake;

static int failures = 0;

static void check(bool ok, const char* what)
{
    std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    failures += ok ? 0 : 1;
}

static Eigen::Quaterniond yaw(double a)
{
    return Eigen::Quaterniond(Eigen::AngleAxisd(a, Eigen::Vector3d::UnitY()));
}

struct Person {
    Realigner realigner;
    double time = 0.0;
    double floor = 0.0;
    double floorOffset = 0.0; // the user changed their height in SteamVR
    Correction drift; // how far the trackers are off
    Correction applied; // by the realigner
    std::vector<Eigen::Vector3d> room;
    bool tPose = false;
    bool trackersOn = true;
    bool handsNearby = true;
    bool otherControllers = false; // held ones are tracked like the trackers, the headset's own lie on a table
    double headTurn = 0.0;
    bool moving = true;
    bool headTracking = true;
    Event last = Event::None;
    int corrections = 0;
    double biggestStep = 0.0;

    void run(double seconds)
    {
        for (const double end = time + seconds; time < end; time += 0.1) {
            const double walk = moving ? time : 0.0;
            const Eigen::Quaterniond facing = yaw(0.8 * std::sin(0.13 * walk));
            const Eigen::Vector3d base(0.7 * std::sin(0.05 * walk), floor, 0.5 * std::cos(0.07 * walk));
            Snapshot s;
            s.time = time;
            s.floor = floor + floorOffset;
            s.room = headTracking ? room : std::vector<Eigen::Vector3d> { { -0.5, 0, -0.5 }, { -0.5, 0, 0.5 }, { 0.5, 0, 0.5 }, { 0.5, 0, -0.5 } };
            if (headTracking)
                s.head = Pose { facing * Eigen::Quaterniond(Eigen::AngleAxisd(0.2 * std::sin(0.9 * walk), Eigen::Vector3d::UnitX())), base + Eigen::Vector3d(0, 1.65, 0) };
            const double hand = tPose ? 0.75 : 0.25;
            const double handHeight = tPose ? 1.35 : 0.9;
            s.leftHand = base + facing * Eigen::Vector3d(-hand, handHeight + (tPose ? 0.12 : 0.0), 0.05);
            s.rightHand = base + facing * Eigen::Vector3d(hand, handHeight, -0.05);
            if (otherControllers) {
                const Correction all = applied.after(drift);
                s.leftHandWithTrackers = all.apply(*s.leftHand);
                s.rightHandWithTrackers = all.apply(*s.rightHand);
                if (!handsNearby)
                    s.leftHandWithTrackers = s.rightHandWithTrackers = all.apply(Eigen::Vector3d(2.5, floor + 0.8, 0.0));
                s.leftHand = Eigen::Vector3d(2.0, floor + 0.8, 1.0);
                s.rightHand = Eigen::Vector3d(2.2, floor + 0.8, 1.0);
                if (s.head)
                    s.head->rot = yaw(headTurn) * s.head->rot;
            }
            const double step = moving ? 0.1 * std::sin(1.1 * walk) : 0.0;
            const auto wear = [&](const char* name, Eigen::Vector3d offset, double turned) {
                const Correction all = applied.after(drift);
                s.trackers[name] = { all.rotation() * facing * yaw(turned), all.apply(base + facing * offset) };
            };
            wear("waist", { 0.0, 0.95, -0.1 }, 0.3);
            wear("left", { -0.12, 0.1, step }, 2.0);
            wear("right", { 0.12, 0.1, -step }, -1.0);
            const Eigen::Vector3d waist = s.trackers["waist"].pos;
            if (!trackersOn)
                s.trackers.clear();
            if (const auto c = realigner.update(s)) {
                applied = c->after(applied);
                corrections++;
                if (realigner.lastEvent() != Event::Realigned)
                    biggestStep = std::max(biggestStep, (c->apply(waist) - waist).norm());
            }
            if (realigner.lastEvent() != Event::None)
                last = realigner.lastEvent();
        }
    }

    void sleep(const Correction& moved)
    {
        realigner.onSleep();
        headTracking = false;
        run(20);
        // the headset's space moves, which looks like the trackers moving the other way
        drift = applied.inverse().after(moved.inverse()).after(applied).after(drift);
        floor += moved.shift.y();
        for (auto& corner : room)
            corner = moved.apply(corner);
        realigner.onSleep();
        headTracking = true;
    }

    [[nodiscard]] double error() const
    {
        const Correction all = applied.after(drift);
        const Eigen::Vector3d p(0.0, floor + 0.95, 0.0);
        return (all.apply(p) - p).norm();
    }
};

static void holdTPose(Person& p)
{
    p.moving = false;
    p.tPose = true;
    p.run(3);
    p.tPose = false;
    p.moving = true;
}

int main()
{
    const Correction moved { 0.56, { 0.6, 0.218, -0.3 } };

    {
        Person p;
        p.run(300);
        holdTPose(p);
        p.run(60);
        check(p.corrections == 0 && p.last == Event::None, "a T-pose without a sleep does nothing");
        check(p.realigner.hasLearnedEnough(), "learns while playing");
        check(!p.realigner.needsRoom(), "the boundary can be read slowly while playing");

        p.sleep(moved);
        p.run(40);
        check(p.corrections == 0 && p.realigner.state() == State::WaitingForPose, "moves nothing before the T-pose");
        check(p.realigner.needsRoom(), "and until the trackers are fixed");
        check(p.error() > 0.5, "the trackers are off");
        holdTPose(p);
        check(p.last == Event::Realigned && p.corrections >= 1, "the T-pose realigns");
        check(p.error() < 0.06, "within 6 cm");
        p.run(1000);
        check(p.last == Event::Refined && p.realigner.state() == State::Learning, "finishes refining");
        check(p.error() < 0.03, "within 3 cm after that");
        check(p.biggestStep < 0.02, "refining moves in small steps");

        p.sleep({ -0.4, { 0.1, -0.1, 0.5 } });
        p.run(10);
        p.floorOffset = 0.07;
        p.run(5);
        holdTPose(p);
        check(p.last == Event::Realigned, "works a second time");
        check(p.error() < 0.06, "setting your own height in between doesn't confuse it");
    }
    {
        Person p;
        p.run(300);
        p.sleep({});
        p.run(10);
        holdTPose(p);
        check(p.corrections == 0 && p.last == Event::NotNeeded, "a sleep that moved nothing changes nothing");
    }
    {
        Person p;
        p.run(300);
        p.sleep({});
        p.run(90);
        check(p.corrections == 0 && p.last == Event::NotNeeded, "also without a T-pose");
    }
    {
        Person p;
        p.run(10);
        p.sleep(moved);
        p.run(10);
        holdTPose(p);
        check(p.corrections == 0, "does nothing if it hasn't learned enough");
    }
    {
        Person p;
        p.run(300);
        p.sleep(moved);
        p.realigner.reset(); // calibrated again
        p.drift = {};
        p.applied = {};
        p.run(5);
        holdTPose(p);
        check(p.corrections == 0, "a new calibration cancels it");
    }
    {
        Person p;
        p.run(300);
        p.headTracking = false;
        p.run(2);
        check(p.realigner.needsRoom(), "the boundary is read faster as soon as the headset stops tracking");
        p.headTracking = true;
        p.run(5);
        check(p.realigner.state() == State::Learning, "a short headset dropout isn't a sleep");
    }

    const std::vector<Eigen::Vector3d> room { { -1.5, 0, -1 }, { -1.2, 0, 1.4 }, { 0.3, 0, 1.6 }, { 1.4, 0, 0.9 }, { 1.1, 0, -1.3 } };
    for (const Correction& m : { moved, Correction { -0.02, { -0.02, 0.04, -0.12 } } }) {
        Person p;
        p.room = room;
        p.run(300);
        p.sleep(m);
        check(p.error() > 0.05, "boundary: the trackers are off");
        p.run(6);
        check(p.last == Event::RoomRealigned && p.corrections == 1, "boundary: fixes them without a T-pose");
        check(p.error() < 0.001, "boundary: exactly");
        holdTPose(p);
        p.run(60);
        check(p.corrections == 1, "boundary: only once");
        p.sleep(m);
        p.run(6);
        check(p.corrections == 2 && p.error() < 0.001, "boundary: works a second time");
        p.sleep(m);
        p.moving = false;
        p.tPose = true;
        p.run(6);
        check(p.corrections == 3 && p.last == Event::RoomRealigned && p.error() < 0.001, "boundary: goes before a T-pose held right away");
    }
    {
        Person p;
        p.room = room;
        p.run(300);
        p.sleep({});
        p.run(6);
        check(p.corrections == 0 && p.last == Event::NotNeeded, "boundary: says so if nothing moved");
    }
    {
        Person p;
        p.room = room;
        p.run(300);
        p.sleep(moved);
        p.room[2].x() += 0.3;
        p.run(10);
        check(p.corrections == 0, "boundary: ignored if it was redrawn");
        holdTPose(p);
        check(p.last == Event::Realigned, "boundary: the T-pose still works then");
    }
    {
        Person p;
        p.room = room;
        p.run(300);
        p.sleep({});
        for (auto& corner : p.room)
            corner.x() += 1.0;
        p.run(8);
        check(p.corrections == 0, "boundary: ignored if it doesn't fit the body");
        holdTPose(p);
        check(p.corrections == 0 && p.last == Event::NotNeeded, "boundary: and the T-pose sees nothing is wrong");
    }

    {
        Person p;
        p.room = room;
        p.run(30);
        check(p.realigner.room().size() == room.size(), "restart: knows which boundary to save");
        const auto saved = p.realigner.room();
        p.realigner.startFrom(saved);
        p.drift = moved.inverse();
        p.floor += moved.shift.y();
        for (auto& corner : p.room)
            corner = moved.apply(corner);
        p.run(6);
        check(p.corrections == 1 && p.last == Event::RoomRealigned && p.error() < 0.001, "restart: fixes the trackers without having learned anything");
        p.run(300);
        check(p.corrections == 1 && p.realigner.hasLearnedEnough(), "restart: then learns as usual");
    }
    {
        Person p;
        p.room = room;
        p.realigner.startFrom(room);
        p.run(6);
        check(p.corrections == 0 && p.last == Event::NotNeeded, "restart: says so if nothing moved");
    }
    {
        Person p;
        p.room = room;
        p.realigner.startFrom(room);
        p.room[1].z() += 0.4;
        holdTPose(p);
        p.run(40);
        check(p.corrections == 0 && p.realigner.state() == State::Learning, "restart: gives up if the boundary was redrawn");
    }
    {
        Person p;
        p.room = room;
        p.realigner.startFrom(room);
        for (auto& corner : p.room)
            corner = moved.apply(corner);
        p.floor += moved.shift.y();
        p.drift = Correction { 0.0, { 3.0, 0.0, 0.0 } }.after(moved.inverse());
        p.run(120);
        check(p.corrections == 0 && p.realigner.isStartingUp() && (p.realigner.room()[0] - room[0]).norm() < 1e-9, "restart: waits while the trackers aren't worn, and keeps the old boundary");
        p.drift = moved.inverse();
        p.run(6);
        check(p.corrections == 1 && p.error() < 0.001, "restart: fixes them once they are");
    }
    {
        Person p;
        p.realigner.startFrom(room);
        p.run(120);
        check(p.realigner.isStartingUp(), "restart: waits for the boundary to load");
        p.room = room;
        p.run(6);
        check(p.corrections == 0 && p.last == Event::NotNeeded, "restart: and uses it then");
    }

    {
        Person p;
        p.room = room;
        p.realigner.options = { .afterSleep = false, .afterRestart = true, .tPose = true };
        p.run(300);
        const Eigen::Vector3d corner = p.realigner.room()[0];
        p.sleep(moved);
        p.run(60);
        holdTPose(p);
        p.run(60);
        check(p.corrections == 0 && p.last == Event::None, "switches: leaves the trackers alone after a sleep");
        check((p.realigner.room()[0] - corner).norm() < 1e-9, "switches: but keeps the boundary that fits the calibration");
        p.realigner.startFrom(p.realigner.room());
        p.run(6);
        check(p.corrections == 1 && p.error() < 0.001, "switches: so the next restart still fixes them");
    }
    {
        Person p;
        p.room = room;
        p.realigner.options = { .afterSleep = true, .afterRestart = false, .tPose = false };
        p.realigner.startFrom(room);
        p.room[0].x() += 3.0;
        p.run(300);
        check(p.corrections == 0 && p.realigner.state() == State::Learning, "switches: ignores restarts");
        p.sleep(moved);
        p.run(6);
        check(p.corrections == 1 && p.last == Event::RoomRealigned, "switches: and still fixes sleeps");
        p.room.clear();
        p.sleep(moved);
        p.run(10);
        holdTPose(p);
        check(p.corrections == 1, "switches: no T-pose when that's off");
    }

    {
        const std::vector<Eigen::Vector3d> point(4, Eigen::Vector3d(0.1, 0, 0.2));
        check(!hasSize(point) && !hasSize({}) && hasSize(room), "a boundary with no size is told apart");
        Realigner r;
        r.startFrom(point);
        check(!r.isStartingUp(), "and not compared with after a restart");
    }
    for (const Correction& m : { moved, Correction { -2.5, { 0.4, -0.1, 0.9 } }, Correction { 0.1, { 0.2, 0.02, 0.25 } } }) {
        Person p;
        p.otherControllers = true;
        p.run(300);
        p.sleep(m);
        p.run(30);
        check(p.corrections == 0, "other controllers: moves nothing before the T-pose");
        holdTPose(p);
        check(p.last == Event::Realigned && p.error() < 0.08, "other controllers: the T-pose realigns");
        p.run(1000);
        check(p.last == Event::Refined && p.error() < 0.03, "other controllers: within 3 cm after refining");
        p.sleep({});
        p.run(5);
        const int before = p.corrections;
        holdTPose(p);
        check(p.corrections == before && p.last == Event::NotNeeded, "other controllers: a sleep that moved nothing changes nothing");
    }
    {
        Person p;
        p.otherControllers = true;
        p.run(300);
        p.sleep(moved);
        p.run(12);
        p.headTurn = 1.2;
        holdTPose(p);
        check(p.corrections == 0, "other controllers: not while looking to the side");
        p.headTurn = 0.2;
        holdTPose(p);
        check(p.last == Event::Realigned, "other controllers: a small turn of the head is fine");
        p.headTurn = 0.0;
        p.run(1000);
        check(p.error() < 0.06, "other controllers: and gets evened out");
    }

    for (const Correction& m : { moved, Correction { 0.768, { 0.4, -0.03, 0.2 } }, Correction { -2.5, { 0.4, -0.1, 0.9 } } }) {
        Person p;
        p.otherControllers = true;
        p.trackersOn = false;
        p.room = room;
        p.run(30);
        check(p.corrections == 0 && p.last == Event::None, "only controllers: does nothing while playing");
        p.sleep(m);
        p.run(6);
        check(p.corrections == 1 && p.last == Event::RoomRealigned && p.error() < 0.001, "only controllers: the boundary fixes a sleep");
        check((p.realigner.room()[0] - p.room[0]).norm() < 1e-9, "only controllers: and the new boundary goes with it");
        p.sleep({});
        p.run(6);
        check(p.corrections == 1 && p.last == Event::NotNeeded, "only controllers: a sleep that moved nothing changes nothing");
    }
    {
        Person p;
        p.otherControllers = true;
        p.trackersOn = false;
        p.room = room;
        p.run(30);
        const Eigen::Vector3d corner = p.realigner.room()[0];
        p.handsNearby = false;
        p.sleep(moved);
        p.run(120);
        check(p.corrections == 0 && p.realigner.state() == State::WaitingForPose, "only controllers: waits until they're picked up");
        check((p.realigner.room()[0] - corner).norm() < 1e-9, "only controllers: and keeps the boundary that fits the calibration");
        p.handsNearby = true;
        p.run(6);
        check(p.corrections == 1 && p.error() < 0.001, "only controllers: then fixes them");
        p.realigner.startFrom(p.realigner.room());
        p.sleep(moved);
        p.run(6);
        check(p.corrections == 2 && p.error() < 0.001, "only controllers: a restart too");
        p.sleep(moved);
        p.room[1].z() += 0.4;
        p.run(60);
        check(p.corrections == 2 && p.last == Event::CannotTell && p.realigner.gaveUp(), "only controllers: says so if the boundary was redrawn");
        p.run(10);
        check(p.realigner.gaveUp(), "only controllers: and keeps saying it");
        p.sleep({});
        p.run(6);
        check(!p.realigner.gaveUp() && p.last == Event::NotNeeded, "only controllers: until a sleep it could check");
    }
    {
        Person p;
        p.otherControllers = true;
        p.trackersOn = false;
        p.run(30);
        p.sleep(moved);
        p.run(6);
        check(p.corrections == 0 && p.last == Event::CannotTell, "only controllers: says so without a boundary");
    }
    {
        Person p;
        p.otherControllers = true;
        p.room = room;
        p.run(300);
        p.trackersOn = false;
        p.sleep(moved);
        p.handsNearby = false;
        p.run(20);
        check(p.corrections == 0, "trackers turned off: waits for the controllers");
        p.handsNearby = true;
        p.run(6);
        check(p.corrections == 1 && p.error() < 0.001, "trackers turned off: the controllers are enough");
    }
    {
        Person p;
        p.room = room;
        p.run(20);
        p.sleep(moved);
        p.run(6);
        check(p.corrections == 1 && p.error() < 0.001, "just calibrated: the boundary fixes a sleep before it learned anything");
    }

    { // a T-pose after a walk-out, without a sleep. only sideways, and only when they're clearly off
        const auto walkOut = [](bool on, const Correction& off, bool leave, double hold = 3.5) { // it only looks every half second
            Person p;
            p.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .tPoseAnyTime = on };
            p.run(600);
            if (leave) {
                p.trackersOn = false;
                p.run(10);
                p.trackersOn = true;
            }
            p.drift = off;
            p.run(20);
            p.corrections = 0;
            p.last = Event::None;
            p.moving = false;
            p.tPose = true;
            p.run(hold);
            p.tPose = false;
            p.run(1);
            return p;
        };
        const Correction off { 0.0, { 0.11, 0.0, -0.05 } };
        const Person fixed = walkOut(true, off, true);
        check(fixed.corrections == 1 && fixed.last == Event::PoseRealigned && fixed.error() < 0.03, "walk-out: the T-pose moves them back");
        const Person fine = walkOut(true, {}, true);
        check(fine.corrections == 0 && fine.last == Event::PoseNotNeeded, "walk-out: moves nothing when they're fine");
        check(walkOut(true, off, false).corrections == 0, "walk-out: a T-pose without one does nothing");
        check(walkOut(false, off, true).corrections == 0, "walk-out: does nothing when it's off");
    }

    std::printf("%d failed\n", failures);
    return failures;
}
