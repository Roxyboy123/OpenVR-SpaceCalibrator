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
    uint64_t roomMap = 0;
    bool tPose = false;
    bool trackersOn = true;
    bool feetOn = true;
    bool more = false; // chest, elbows and knees
    bool chest = false; // only that one
    bool spare = false; // one lying on a desk
    bool takenOff = false; // all of them lie on a desk, still tracking
    double leftLostPlace = 0.0; // how far below where it is the left foot's tracker shows up, metres
    bool waistOnHip = false;
    Eigen::Vector3d lean = Eigen::Vector3d::Zero(); // of the hips and feet, compared with the head
    double sit = 0.0; // how much lower the head is
    bool lyingDown = false;
    bool leftOn = true;
    bool handsNearby = true;
    bool otherControllers = false; // held ones are tracked like the trackers, the headset's own lie on a table
    double headTurn = 0.0;
    double lookDown = 0.0;
    enum { Free, Waist, Feet, FeetSides, Belly, PutDown } touching = Free; // where the hands are
    Eigen::Vector3d aim = Eigen::Vector3d::Zero(); // how far off the middle they touch
    bool moving = true;
    Eigen::Vector3d place = Eigen::Vector3d::Zero(); // where in the room they are
    bool headTracking = true;
    std::optional<Pose> standing; // from the headset's own space to the one with the floor at zero, if it says
    Event last = Event::None;
    int corrections = 0;
    double biggestStep = 0.0;

    void run(double seconds)
    {
        for (const double end = time + seconds; time < end; time += 0.1) {
            const double walk = moving ? time : 0.0;
            const Eigen::Quaterniond facing = yaw(0.8 * std::sin(0.13 * walk));
            const Eigen::Vector3d base = place + Eigen::Vector3d(0.7 * std::sin(0.05 * walk), floor, 0.5 * std::cos(0.07 * walk));
            Snapshot s;
            s.time = time;
            s.floor = floor + floorOffset;
            s.roomMap = roomMap;
            s.standing = standing;
            s.room = headTracking ? room : std::vector<Eigen::Vector3d> { { -0.5, 0, -0.5 }, { -0.5, 0, 0.5 }, { 0.5, 0, 0.5 }, { 0.5, 0, -0.5 } };
            if (headTracking)
                s.head = Pose { facing * Eigen::Quaterniond(Eigen::AngleAxisd(0.2 * std::sin(0.9 * walk), Eigen::Vector3d::UnitX())), base + Eigen::Vector3d(0, lyingDown ? 0.5 : 1.65 - sit, 0) };
            if (s.head)
                s.head->rot = s.head->rot * Eigen::Quaterniond(Eigen::AngleAxisd(lookDown, Eigen::Vector3d::UnitX()));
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
                // on the feet the screw side is down, against a slope
                const bool foot = offset.y() < 0.3 || (lyingDown && offset.z() > 1.0);
                const Eigen::Quaterniond strapped(foot ? Eigen::AngleAxisd(0.6 + 0.5 * EIGEN_PI, Eigen::Vector3d::UnitX()) : Eigen::AngleAxisd::Identity());
                s.trackers[name] = { all.rotation() * facing * yaw(turned) * strapped, all.apply(base + facing * offset) };
            };
            const double hips = lyingDown ? 0.5 : 0.95 - sit;
            const Eigen::Vector3d legs = lyingDown ? Eigen::Vector3d(0.0, 0.4, 1.2) : lean;
            wear("waist", waistOnHip ? Eigen::Vector3d(0.17, hips - 0.08, 0.0) + lean : Eigen::Vector3d(0.0, hips, lyingDown ? 0.6 : -0.1) + lean, 0.3);
            wear("left", Eigen::Vector3d(-0.12, 0.1, step) + legs, 2.0);
            wear("right", Eigen::Vector3d(0.12, 0.1, -step) + legs, -1.0);
            if (more) {
                const double elbow = tPose ? 0.45 : 0.25, elbowHeight = tPose ? 1.35 : 1.05 + 0.1 * std::sin(1.7 * walk);
                wear("chest", Eigen::Vector3d(0.0, 1.3 - sit, 0.05) + 0.5 * lean, 0.1);
                wear("elbow left", { -elbow, elbowHeight - sit, 0.0 }, 0.5);
                wear("elbow right", { elbow, elbowHeight - sit, 0.0 }, 0.5);
                wear("knee left", Eigen::Vector3d(-0.12, 0.5, 0.05 + 0.5 * step) + lean, 0.0);
                wear("knee right", Eigen::Vector3d(0.12, 0.5, 0.05 - 0.5 * step) + lean, 0.0);
            }
            if (chest && !more)
                wear("chest", Eigen::Vector3d(0.0, 1.3 - sit, 0.05) + 0.5 * lean, 0.1);
            if (spare)
                s.trackers["spare"] = { applied.after(drift).rotation(), applied.after(drift).apply({ 1.2, 0.8, 0.4 }) };
            s.trackers["left"].pos.y() -= leftLostPlace;
            if (takenOff) { // side by side on the floor, in the middle of the room
                int i = 0;
                for (auto& [name, pose] : s.trackers)
                    pose.pos = applied.after(drift).apply(Eigen::Vector3d(0.1 * i++, floor + 0.03, 0.0));
            }
            if (!feetOn) {
                s.trackers.erase("left");
                s.trackers.erase("right");
            }
            for (const auto& [name, pose] : s.trackers)
                s.trackerTops[name] = topOf(pose);
            if (touching != Free) {
                // where things really are, whatever the trackers say
                const auto real = [&](const char* name) { return applied.after(drift).inverse().apply(s.trackers[name].pos); };
                const Eigen::Vector3d side = facing * Eigen::Vector3d(0.1, 0.0, 0.0), front = facing * Eigen::Vector3d(0.0, 0.0, -0.1);
                const auto top = [&](const char* name) -> Eigen::Vector3d { return applied.after(drift).inverse().rotation() * s.trackers[name].rot * Eigen::Vector3d(0.0, 0.0, -0.07); };
                const Eigen::Vector3d shake = touching == PutDown ? Eigen::Vector3d::Zero() : Eigen::Vector3d(0.002 * std::sin(9.0 * time), 0.002 * std::cos(7.0 * time), 0.0);
                const bool onFeet = touching == Feet || touching == FeetSides || touching == PutDown;
                s.leftHand = real(onFeet ? "left" : "waist") + (onFeet && touching != FeetSides ? top("left") : Eigen::Vector3d(-side)) + aim + shake;
                s.rightHand = real(onFeet ? "right" : "waist") + (onFeet && touching != FeetSides ? top("right") : side) + aim + shake;
                if (touching == Belly) {
                    *s.leftHand += 2.4 * front;
                    *s.rightHand += 2.4 * front;
                }
                if (s.head)
                    s.head->rot = facing * yaw(lyingDown ? EIGEN_PI : 0.0) * Eigen::Quaterniond(Eigen::AngleAxisd(-1.0, Eigen::Vector3d::UnitX()));
            }
            s.leftHandShown = s.leftHand;
            s.rightHandShown = s.rightHand;
            for (auto& [name, pose] : s.trackers) // like with a Vive Tracker
                pose.rot = pose.rot * Eigen::Quaterniond(Eigen::AngleAxisd(name == "waist" ? 0.0 : EIGEN_PI, Eigen::Vector3d::UnitX()));
            const Eigen::Vector3d waist = s.trackers["waist"].pos;
            if (!trackersOn)
                s.trackers.clear();
            if (!leftOn)
                s.trackers.erase("left");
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

    // the check after a walk-out, without a sleep. only sideways unless the boundary moved them, and only when they're clearly off
    const auto wearing = [](bool on = true, double played = 600) {
        Person p;
        p.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .afterWalkOut = on, .rememberWorn = on };
        p.run(played);
        return p;
    };
    const auto leave = [](Person& p, double seconds = 10) {
        p.trackersOn = false;
        p.run(seconds);
        p.trackersOn = true;
        p.corrections = 0;
        p.last = Event::None;
    };
    const Correction off { 0.0, { 0.11, 0.0, -0.05 } };
    {
        const auto walkOut = [&](bool on, const Correction& by, bool left, double after = 40) {
            Person p = wearing(on);
            if (left)
                leave(p);
            p.drift = by;
            p.run(after);
            return p;
        };
        const Person fixed = walkOut(true, off, true);
        check(fixed.corrections == 1 && fixed.last == Event::WalkOutRealigned && fixed.error() < 0.03, "walk-out: standing around moves them back");
        const Person fine = walkOut(true, {}, true);
        check(fine.corrections == 0 && fine.last == Event::WalkOutFine, "walk-out: moves nothing when they're fine");
        check(walkOut(true, { 0.0, { 0.05, 0.0, 0.0 } }, true).corrections == 0, "walk-out: leaves 2 inches alone");
        check(walkOut(true, off, false).corrections == 0, "walk-out: does nothing without one");
        check(walkOut(false, off, true).corrections == 0, "walk-out: does nothing when it's off");
        check(walkOut(true, off, true, 15).corrections == 0, "walk-out: takes its time");
        check(walkOut(true, { 0.0, { 0.11, -0.4, 0.0 } }, true).corrections == 0, "walk-out: leaves trackers at the wrong height alone");
        check(walkOut(true, { 0.0, { 1.2, 0.0, 0.0 } }, true).corrections == 0, "walk-out: leaves trackers that aren't worn alone");
        const auto walkOutHeight = [&](const Correction& by) {
            Person p = wearing();
            p.realigner.options.checkHeight = true;
            leave(p);
            p.drift = by;
            p.run(60);
            return p;
        };
        check(walkOutHeight({ 0.0, { 0.0, -0.06, 0.0 } }).error() < 0.02, "walk-out: fixes trackers that are too low");
        check(walkOutHeight({ 0.0, { 0.0, 0.08, 0.0 } }).corrections == 0, "walk-out: too high alone could be hunching over, so that's left alone");
        check(walkOutHeight({ 0.0, { 0.11, 0.08, -0.05 } }).error() < 0.03, "walk-out: too high and off sideways gets fixed");
        Person looking = wearing();
        leave(looking);
        looking.drift = off;
        looking.lookDown = 0.8;
        looking.run(120);
        check(looking.corrections == 0 && looking.last == Event::None, "walk-out: doesn't check while looking far down");
        looking.lookDown = 0.0;
        looking.run(40);
        check(looking.corrections == 1 && looking.error() < 0.03, "walk-out: checks as soon as it can");
        Person late = wearing();
        leave(late);
        late.lyingDown = true;
        late.drift = off;
        late.run(3000);
        check(late.corrections == 0 && late.last == Event::None, "walk-out: doesn't check while lying down");
        late.lyingDown = false;
        late.run(60);
        check(late.corrections == 1 && late.error() < 0.03, "walk-out: checks once they stand, however long that takes");
        Person one = wearing();
        one.leftOn = false;
        one.run(12);
        one.leftOn = true;
        one.drift = off;
        one.run(60);
        check(one.corrections == 0 && one.last == Event::None, "walk-out: restarting one tracker isn't a walk-out");
        Person again = wearing();
        again.realigner.onHeadsetPutOn();
        again.drift = off;
        again.run(40);
        check(again.corrections == 1 && again.error() < 0.03, "headset put back on: checks too");
    }

    { // a sleep where the headset measures its floor again, at another height. the boundary comes back with it
        const auto play = [&](double floorOff, bool walkOut, auto&& after, bool height = true) {
            Person p;
            p.realigner.options.afterWalkOut = walkOut;
            p.realigner.options.checkHeight = height;
            p.room = room;
            p.run(600);
            p.trackersOn = false;
            p.run(5);
            p.sleep({ 0.1, { 0.4, 0.2, -0.7 } });
            p.trackersOn = true;
            p.floorOffset = floorOff;
            for (auto& corner : p.room)
                corner.y() += floorOff;
            after(p);
            p.run(120);
            return p;
        };
        const auto nothing = [](Person&) { };
        check(std::abs(play(0.11, false, nothing).error() - 0.11) < 0.01, "floor measured again: the boundary alone puts them at the wrong height");
        const Person fixed = play(0.11, true, nothing);
        check(fixed.corrections == 2 && fixed.last == Event::WalkOutRealigned && fixed.error() < 0.03, "floor measured again: standing around fixes the height");
        check(play(-0.11, true, nothing).error() < 0.03, "floor measured again: also the other way");
        check(play(0.02, true, nothing).corrections == 1, "floor measured again: leaves under an inch alone");
        check(play(-0.045, true, nothing).error() < 0.02, "floor measured again: fixes two inches too low");
        check(play(0.045, true, nothing).corrections == 1, "floor measured again: leaves two inches too high alone, slouching looks the same");
        check(play(0.07, true, nothing).error() < 0.02, "floor measured again: fixes three inches too high");
        check(play(0.11, true, nothing, false).corrections == 1, "floor measured again: leaves the height alone when that's off");
        const Person knees = play(0.0, true, [](Person& p) { p.sit = 0.07; });
        check(knees.corrections == 1 && knees.last != Event::WalkOutRealigned, "floor measured again: bent knees aren't trackers that are too high");
        check(play(0.0, true, nothing).corrections == 1, "floor measured again: moves nothing when the floor is right");
        for (const bool remembers : { false, true }) {
            Person p; // several sleeps in a row, each one with the floor somewhere else
            p.realigner.options.afterWalkOut = p.realigner.options.checkHeight = true;
            p.realigner.options.rememberWorn = remembers;
            p.room = room;
            p.run(600);
            double worst = 0.0;
            for (const double floorOff : { 0.06, -0.035, 0.04, 0.09, 0.025 }) {
                p.sleep({ 0.1, { 0.4, 0.2, -0.7 } });
                for (auto& corner : p.room)
                    corner.y() += floorOff - p.floorOffset;
                p.floorOffset = floorOff;
                p.run(400);
                worst = std::max(worst, p.error());
            }
            check(worst < 0.055 && p.error() < 0.03, "floor measured again: five sleeps in a row don't add up");
        }
        check(play(0.0, true, [](Person& p) { p.sit = 0.09; }).corrections == 1, "floor measured again: bent knees don't move them");
        check(play(0.11, true, [](Person& p) { p.sit = 0.45; }).corrections == 0, "floor measured again: waits while they sit");
    }

    { // a sleep without a boundary, so only standing or a T-pose can tell
        const auto play = [&](const Correction& by, bool walkOut) {
            Person p;
            p.realigner.options = { .afterRestart = false, .afterWalkOut = walkOut };
            p.run(600);
            p.sleep(by);
            p.run(120);
            return p;
        };
        const Correction slid = { 0.0, { 0.15, 0.0, 0.0 } };
        const Person fixed = play(slid, true);
        check(fixed.corrections == 1 && fixed.error() < 0.03 && fixed.realigner.state() == State::Learning, "no boundary: the walk-out check doesn't wait for the T-pose");
        Person turnedRoom = play({ 0.5, { 0.15, 0.0, 0.0 } }, true);
        check(turnedRoom.corrections == 0 && turnedRoom.realigner.state() == State::WaitingForPose, "no boundary: a turned room is left to the T-pose");
        holdTPose(turnedRoom);
        check(turnedRoom.corrections > 0 && turnedRoom.error() < 0.06, "no boundary: which still works");

        // the same right after a start, while how they were worn last time hasn't been compared yet (they looked down
        // all the time). A verdict of the standing check that isn't used, or only for the height, must leave the T-pose
        // what it needs
        Person lastRun;
        lastRun.realigner.options = { .afterRestart = false, .afterWalkOut = true, .rememberWorn = true };
        lastRun.run(3600);
        for (const bool height : { false, true }) {
            Person p;
            p.realigner.options = { .afterRestart = false, .afterWalkOut = true, .checkHeight = height, .rememberWorn = true };
            p.realigner.startWorn(lastRun.realigner.worn());
            p.lookDown = 0.6;
            p.run(240);
            p.lookDown = 0.0;
            p.sleep({ 0.2, { 0.0, 0.1, 0.0 } });
            p.moving = false;
            p.run(120);
            p.moving = true;
            const double heightOff = std::abs(p.applied.after(p.drift).shift.y());
            check(p.corrections == (height ? 1 : 0) && (!height || heightOff < 0.02) && p.realigner.state() == State::WaitingForPose,
                height ? "no boundary, right after a start, height fix: the height is fixed, and it waits for the T-pose" : "no boundary, right after a start: a turned room is left to the T-pose");
            holdTPose(p);
            check(p.realigner.state() != State::WaitingForPose && p.error() < 0.06,
                height ? "no boundary, right after a start, height fix: and the T-pose still has something to go by" : "no boundary, right after a start: which still works");
        }

        // with the height fix on, the height is taken from the body right away. it doesn't depend on the turn or the floor
        const auto playHeight = [&](const Correction& by, bool height, bool standsStill = false) {
            Person p;
            p.realigner.options = { .afterRestart = false, .afterWalkOut = true, .checkHeight = height };
            p.run(600);
            p.sleep(by);
            p.moving = !standsStill;
            p.run(120);
            return p;
        };
        const auto heightOff = [](const Person& p) { return std::abs(p.applied.after(p.drift).shift.y()); };
        Person turnedAndLow = playHeight({ 0.2, { 0.0, 0.1, 0.0 } }, true, true); // standing where they woke up
        check(turnedAndLow.corrections == 1 && turnedAndLow.last == Event::WalkOutRealigned && heightOff(turnedAndLow) < 0.02 && turnedAndLow.realigner.state() == State::WaitingForPose,
            "no boundary, height fix: a turned room still gets its height back, and waits for the T-pose");
        turnedAndLow.run(300);
        check(turnedAndLow.corrections == 1 && heightOff(turnedAndLow) < 0.02, "no boundary, height fix: only once");
        holdTPose(turnedAndLow);
        check(turnedAndLow.corrections == 1 && heightOff(turnedAndLow) < 0.02 && turnedAndLow.realigner.state() == State::Learning, "no boundary, height fix: a T-pose after that doesn't add the floor's move on top");
        Person turnedAndLowOff = playHeight({ 0.2, { 0.0, 0.1, 0.0 } }, false, true);
        check(turnedAndLowOff.corrections == 0 && turnedAndLowOff.realigner.state() == State::WaitingForPose, "no boundary, height fix off: a turned room is left to the T-pose as before");
        for (const bool standsStill : { false, true }) {
            const Person turnedOnly = playHeight({ 0.2, { 0.0, 0.0, 0.0 } }, true, standsStill);
            check(turnedOnly.corrections == 0 && turnedOnly.realigner.state() == State::WaitingForPose, "no boundary, height fix: a turned room at the right height isn't moved");
            const Person walksAround = playHeight({ 0.5, { 0.15, 0.1, 0.0 } }, true, standsStill);
            check(walksAround.corrections == 0 && walksAround.realigner.state() == State::WaitingForPose, "no boundary, height fix: turned by a lot and off sideways too is all left to the T-pose");
        }
        for (const double floorMove : { 0.08, -0.08 }) {
            const Person floorOnly = playHeight({ 0.0, { 0.0, floorMove, 0.0 } }, true);
            check(floorOnly.corrections == 1 && floorOnly.error() < 0.02 && floorOnly.realigner.state() == State::Learning, "no boundary, height fix: a floor that came back at another height is fixed by standing");
            const Person floorOnlyOff = playHeight({ 0.0, { 0.0, floorMove, 0.0 } }, false);
            check(floorOnlyOff.corrections == 0 && floorOnlyOff.realigner.state() == State::WaitingForPose, "no boundary, height fix off: that's left to the T-pose as before");
        }
    }

    { // other sets of trackers, and good trackers that must stay where they are
        const auto play = [&](auto&& wear, const Correction& by, auto&& after, double seconds = 90) {
            Person p;
            p.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .afterWalkOut = true };
            wear(p);
            p.run(600);
            leave(p);
            p.drift = by;
            after(p);
            p.run(seconds);
            return p;
        };
        const auto nothing = [](Person&) { };
        const auto more = [](Person& p) { p.more = true; };
        const auto hip = [](Person& p) { p.waistOnHip = true; };
        const auto spare = [](Person& p) { p.spare = true; };
        const auto bodyOnly = [](Person& p) { p.feetOn = false; p.more = true; };
        const Correction none {};
        check(play(more, off, nothing).error() < 0.03 && play(more, none, nothing).corrections == 0, "8 trackers: moves them back, and only when they're off");
        check(play(hip, off, nothing).error() < 0.03 && play(hip, none, nothing).corrections == 0, "on the hip: moves them back, and only when they're off");
        check(play(spare, off, nothing).error() < 0.03 && play(spare, none, nothing).corrections == 0, "a spare one on a desk: doesn't get in the way");
        check(play(nothing, none, [](Person& p) { p.waistOnHip = true; }, 900).corrections == 0, "moving the waist tracker to the hip doesn't move the feet");
        check(play([](Person& p) { p.feetOn = false; }, off, nothing).corrections == 0, "only a waist tracker: leaves it alone");
        check(play(bodyOnly, none, [](Person& p) { p.lean = { 0.0, 0.0, 0.14 }; }, 900).corrections == 0, "no feet trackers: leaning doesn't move them");
        for (const auto& wear : { +nothing, +more }) {
            check(play(wear, none, [](Person& p) { p.lean = { 0.0, 0.0, 0.14 }; }, 900).corrections == 0, "leaning back for 15 minutes moves nothing");
            check(play(wear, none, [](Person& p) { p.lean = { 0.05, 0.0, -0.12 }; p.sit = 0.08; }, 900).corrections == 0, "sitting on something high moves nothing");
            check(play(wear, none, [](Person& p) { p.lean = { 0.0, 0.0, 0.2 }; p.sit = 0.45; }, 900).corrections == 0, "sitting down right away moves nothing");
            check(play(wear, none, [](Person& p) { p.lyingDown = true; }, 900).corrections == 0, "lying down right away moves nothing");
        }
        check(play(nothing, off, [](Person& p) { p.moving = false; }, 300).corrections == 0, "waits until they turned, leaning looks the same before that");

        Person sat; // learned while sitting, with a chest tracker that says nothing about that
        sat.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .afterWalkOut = true, .rememberWorn = true };
        sat.more = true;
        sat.sit = 0.45;
        sat.run(900);
        sat.sit = 0.0;
        sat.run(1800);
        check(sat.realigner.worn().trackers.at("left").y() < -1.4, "8 trackers: learns again when they stand after sitting");
    }

    { // a T-pose when something looks off, only for a while after they could have come off
        const auto play = [&](const Correction& by, double wait, auto&& change) {
            Person p;
            p.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .manualPose = true };
            p.run(600);
            leave(p);
            p.drift = by;
            change(p);
            p.run(wait);
            holdTPose(p);
            holdTPose(p);
            return p;
        };
        const auto nothing = [](Person&) { };
        const Person fixed = play(off, 5, nothing);
        check(fixed.corrections == 1 && fixed.last == Event::PoseRealigned && fixed.error() < 0.04, "T-pose: moves them back");
        check(play({ 0.0, { 0.1, -0.15, 0.0 } }, 5, nothing).error() < 0.04, "T-pose: also up");
        const Person fine = play({ 0.0, { 0.04, 0.0, 0.0 } }, 5, nothing);
        check(fine.corrections == 0 && fine.last == Event::PoseNotNeeded, "T-pose: leaves small differences alone");
        check(play(off, 200, nothing).corrections == 1, "T-pose: still works after a few minutes");
        check(play(off, 320, nothing).corrections == 0, "T-pose: then stops listening");
        check(play(off, 5, [](Person& p) { p.sit = 0.45; }).corrections == 0, "T-pose: not while sitting");
        check(play(off, 5, [](Person& p) { p.realigner.options.manualPose = false; }).corrections == 0, "T-pose: does nothing when it's off");
        // past the five minutes, while the headset says every ten seconds where its floor is
        const auto later = [&](double floorStep, bool once) {
            Person p;
            p.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .manualPose = true };
            p.standing = Pose {};
            p.run(600);
            leave(p);
            p.drift = off;
            for (int i = 0; i < 40; i++) {
                if (!once || i == 35)
                    p.standing->pos.y() += floorStep;
                p.run(10);
            }
            holdTPose(p);
            holdTPose(p);
            return p;
        };
        check(later(0.003, false).corrections == 0, "T-pose: a headset that measures its floor again by millimetres doesn't keep it listening");
        check(later(0.0, false).corrections == 0, "T-pose: nor does one that says the same every time");
        check(later(0.05, true).corrections == 1, "T-pose: listens again once the floor was set again");
        Person elbows;
        elbows.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .manualPose = true };
        elbows.more = true;
        elbows.run(600);
        leave(elbows);
        holdTPose(elbows);
        check(elbows.corrections == 0 && elbows.last == Event::PoseNotNeeded, "T-pose: raised elbows don't count");
        elbows.drift = off;
        elbows.run(5);
        holdTPose(elbows);
        check(elbows.corrections == 1 && elbows.error() < 0.04, "T-pose: works with 8 trackers");
    }

    { // several walk-outs before it could check. what it learns while they're off must not become the new normal
        Person p = wearing();
        leave(p);
        p.drift = off;
        p.lookDown = 0.8; // learns, but can't check
        p.run(900);
        p.lookDown = 0.0;
        leave(p);
        p.run(40);
        check(p.corrections == 1 && p.error() < 0.03, "two walk-outs: still moves them back");

        p.run(600); // and once it's fixed, the next one works as well
        leave(p);
        p.drift = off.after(p.drift);
        p.run(40);
        check(p.corrections == 1 && p.error() < 0.03, "two walk-outs: a later one is fixed too");

        Person fine = wearing(); // two walk-outs that change nothing
        leave(fine);
        fine.run(40);
        check(fine.corrections == 0 && fine.last == Event::WalkOutFine, "two walk-outs: moves nothing when they're fine");
        leave(fine);
        fine.run(40);
        check(fine.corrections == 0 && fine.last == Event::WalkOutFine, "two walk-outs: still moves nothing");
    }

    { // how they were worn in the last run, checked once after a restart
        const auto played = [&]() {
            Person p = wearing();
            p.run(300);
            return p;
        };
        const Person before = played();
        const Worn worn = before.realigner.worn();
        check(worn.trackers.size() == 3 && std::abs(worn.headHeight - 1.65) < 0.05, "last run: remembers how they're worn");
        const auto restart = [&](const Correction& by, double after = 60) {
            Person p;
            p.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .rememberWorn = true };
            p.realigner.startWorn(worn);
            p.drift = by;
            p.run(after);
            return p;
        };
        const Person fixed = restart(off);
        check(fixed.corrections == 1 && fixed.last == Event::WalkOutRealigned && fixed.error() < 0.03, "last run: moves them back after a restart");
        check(restart({ 0.0, { 0.6, 0.0, 0.1 } }).error() < 0.03, "last run: also from 2 feet away");
        const Person fine = restart({});
        check(fine.corrections == 0 && fine.last == Event::WalkOutFine, "last run: moves nothing when they're fine");
        check(restart({ 0.0, { 0.0, -0.4, 0.0 } }).last == Event::None, "last run: leaves trackers at the wrong height alone");
        check(restart({ 0.0, { 0.0, 0.06, 0.0 } }).corrections == 0, "last run: leaves the height alone when that's off");
        const auto restartHeight = [&](Worn from, const Correction& by) {
            Person p;
            p.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .checkHeight = true, .rememberWorn = true };
            p.realigner.startWorn(std::move(from));
            p.drift = by;
            p.run(60);
            return p;
        };
        check(worn.fromNeck, "last run: remembers the heights from the neck");
        const Person lower = restartHeight(worn, { 0.0, { 0.0, 0.06, 0.0 } });
        check(lower.corrections == 1 && lower.error() < 0.02, "last run: fixes the height after a restart");
        check(restartHeight(worn, {}).corrections == 0, "last run: moves nothing when the height is right");
        Worn older = worn;
        older.fromNeck = false;
        for (auto& [serial, offset] : older.trackers)
            offset.y() -= 0.09; // as an older version saved it
        check(restartHeight(older, { 0.0, { 0.0, 0.06, 0.0 } }).corrections == 0, "last run: doesn't compare heights with what an older version remembered");
        check(restartHeight(older, off).error() < 0.03, "last run: still fixes sideways with what an older version remembered");
        Person off20 = restart(off, 30);
        off20.drift = {};
        off20.run(60);
        check(off20.corrections == 0 && off20.last == Event::WalkOutFine, "last run: needs to see it twice");

        Person swapped;
        swapped.realigner.options.rememberWorn = true;
        Worn other = worn;
        std::swap(other.trackers["left"], other.trackers["right"]);
        swapped.realigner.startWorn(other);
        swapped.drift = off;
        swapped.run(60);
        check(swapped.corrections == 1 && swapped.error() < 0.03, "last run: the feet can be swapped");

        Worn sitting = worn;
        sitting.headHeight = 1.25;
        for (auto& [serial, offset] : sitting.trackers)
            offset.y() *= 0.7;
        Person stands;
        stands.realigner.options.rememberWorn = true;
        stands.realigner.startWorn(sitting);
        stands.drift = off;
        stands.run(60);
        check(stands.corrections == 0, "last run: doesn't compare standing with sitting");
        stands.drift = {};
        stands.run(600);
        check(stands.realigner.worn().headHeight > 1.6, "last run: learns again once they stand");

        // what's remembered is how high the head is while standing. the check after the next start waits for that height
        const auto furthestHeight = [&](Person& p, double seconds) {
            double furthest = 0.0;
            for (double t = 0.0; t < seconds; t += 30.0) {
                p.run(30);
                furthest = std::max(furthest, std::abs(p.realigner.worn().headHeight - worn.headHeight));
            }
            return furthest;
        };
        Person sits = before;
        sits.sit = 0.45;
        check(furthestHeight(sits, 3600) < 0.03 && sits.realigner.worn().trackers.size() == 3, "last run: an hour of sitting doesn't change the height it remembers");
        Person inBed = before; // set the floor lower to sit in bed, got up, and set it back half a minute later
        inBed.sit = 0.45;
        inBed.floorOffset = -0.25;
        double bed = furthestHeight(inBed, 1500);
        inBed.sit = 0.0;
        bed = std::max(bed, furthestHeight(inBed, 30));
        inBed.floorOffset = 0.0;
        check(std::max(bed, furthestHeight(inBed, 1800)) < 0.03, "last run: nor does standing up before setting the floor back");
        Person back;
        back.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .rememberWorn = true };
        back.realigner.startWorn(inBed.realigner.worn());
        back.drift = off;
        back.run(60);
        check(back.corrections == 1 && back.error() < 0.03, "last run: and the next start still checks them");

        // the floor can be somewhere else after a restart. standing straight shows in the trackers themselves
        const auto restartAt = [&](Worn from, double floorOffset, double sit, const Correction& by) {
            Person p;
            p.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .rememberWorn = true };
            p.realigner.startWorn(std::move(from));
            p.floorOffset = floorOffset;
            p.sit = sit;
            p.drift = by;
            p.run(90);
            return p;
        };
        const Person lowFloor = restartAt(worn, -0.25, 0.0, off);
        check(lowFloor.corrections == 1 && lowFloor.error() < 0.03, "last run: checks them with the floor set 25 cm lower");
        const Person highFloor = restartAt(worn, 0.2, 0.0, off);
        check(highFloor.corrections == 1 && highFloor.error() < 0.03, "last run: and with the floor 20 cm too high");
        check(restartAt(worn, -0.25, 0.0, {}).last == Event::WalkOutFine, "last run: finds them fine with the floor set lower");
        Worn wrongHeight = worn; // as saved before that was fixed
        wrongHeight.headHeight = 1.87;
        const Person saved = restartAt(wrongHeight, 0.0, 0.0, off);
        check(saved.corrections == 1 && saved.error() < 0.03, "last run: a head height that was saved wrong doesn't stop the check");
        check(restartAt(wrongHeight, 0.0, 0.45, off).last == Event::None && restartAt(worn, -0.25, 0.45, off).last == Event::None, "last run: still waits while they sit");
        check(restartAt(older, -0.25, 0.0, off).last == Event::None, "last run: what an older version remembered still goes by the head height");

        Person slid = before; // nothing noticed them sliding off. that must not become the new normal
        slid.drift = { 0.0, { 0.16, 0.0, 0.0 } };
        slid.run(3600);
        check((slid.realigner.worn().trackers.at("waist") - worn.trackers.at("waist")).norm() < 0.045, "last run: keeps the old one when they moved");

        Person boundary; // the boundary fix goes first, and this still runs after it
        boundary.room = { { -1, 0, -1 }, { -1, 0, 1 }, { 1.5, 0, 1 }, { 1, 0, -1.2 } };
        boundary.realigner.options.rememberWorn = true;
        boundary.realigner.startFrom(boundary.room);
        boundary.realigner.startWorn(worn);
        boundary.drift = off;
        boundary.run(90);
        check(boundary.corrections == 1 && boundary.error() < 0.03, "last run: checks after the boundary says nothing moved");
        const std::vector<Eigen::Vector3d> walls = { { -1, 0, -1 }, { -1, 0, 1 }, { 1.5, 0, 1 }, { 1, 0, -1.2 } };
        Person noRoom; // the headset started without knowing the room
        noRoom.realigner.options.rememberWorn = true;
        noRoom.realigner.startFrom(walls, 1);
        noRoom.realigner.startWorn(worn);
        noRoom.drift = off;
        noRoom.roomMap = 2;
        noRoom.run(90);
        check(noRoom.corrections == 1 && noRoom.last == Event::WalkOutRealigned && noRoom.error() < 0.03, "last run: doesn't need the boundary");
        const Correction map { 0.7, { 0.5, 0.0, -0.3 } }; // and then finds it after all
        noRoom.roomMap = 1;
        noRoom.drift = noRoom.applied.inverse().after(map.inverse()).after(noRoom.applied).after(noRoom.drift);
        for (const auto& corner : walls)
            noRoom.room.push_back(map.apply(off.inverse().apply(corner)));
        noRoom.run(10);
        check(noRoom.corrections == 2 && noRoom.last == Event::RoomRealigned && noRoom.error() < 0.03, "last run: and the boundary is still used when it comes back");

        std::vector<Eigen::Vector3d> circle;
        for (int i = 0; i < 20; i++)
            circle.push_back(yaw(i * EIGEN_PI / 10.0) * Eigen::Vector3d(0.0, 0.0, 1.0));
        const auto drawn = [&](uint64_t map) {
            Person p;
            p.realigner.startFrom(circle, 1);
            p.roomMap = map;
            for (const auto& corner : circle)
                p.room.push_back(yaw(0.4) * corner + Eigen::Vector3d(0.2, 0.0, 0.1));
            p.run(40);
            return p;
        };
        check(drawn(1).corrections == 1, "restart: a circle around the user is as good as any boundary in the same map");
        check(drawn(2).corrections == 0 && drawn(2).realigner.state() == State::Learning, "restart: a new circle in a new map isn't the old one");

        // recentering draws a new circle around the user. before the trackers are on, that must not pass for the map
        const auto recentered = [&](bool afterSleep, bool headsetJumps) {
            Person p;
            p.roomMap = 1;
            p.moving = false;
            p.standing = Pose {};
            const Correction map { 1.9, { 0.4, 0.05, -0.6 } };
            p.room = circle;
            if (afterSleep) {
                p.run(300);
                p.trackersOn = false;
                p.sleep(map);
            } else {
                p.realigner.startFrom(circle, 1);
                p.trackersOn = false;
                p.drift = map.inverse();
                p.floor = map.shift.y();
                for (auto& corner : p.room)
                    corner = map.apply(corner);
            }
            p.run(8);
            // the same for the boundary, but if the headset found another place, then the trackers are off by that too
            const Correction moved { 0.18, { 0.9, 0.0, 0.7 } };
            for (auto& corner : p.room)
                corner = moved.apply(corner);
            p.standing->pos = { 0.3, -0.03, 0.2 };
            p.standing->rot = yaw(2.1);
            if (headsetJumps) {
                p.place = moved.shift;
                p.drift = p.drift.after(moved.inverse());
            }
            p.run(40);
            check(p.corrections == 0, "recentered: waits for the trackers");
            p.trackersOn = true;
            p.run(10);
            return p;
        };
        for (const bool afterSleep : { false, true }) {
            const Person p = recentered(afterSleep, false);
            check(p.corrections == 1 && p.last == Event::RoomRealigned && p.error() < 0.001, afterSleep ? "recentered: after a sleep, trackers go where they belong" : "recentered: after a restart, trackers go where they belong");
        }
        const Person jumped = recentered(false, true);
        check(jumped.corrections == 1 && jumped.last == Event::RoomRealigned && jumped.error() < 0.001, "recentered: a map that really moved is still followed");

        // the circle it starts with can already be another one, from recentering while the trackers or the app were off.
        // then going along with the last recenter is wrong, and only the trackers can tell
        const auto recenteredBefore = [&](bool takenOffFirst) {
            Person p;
            p.roomMap = 1;
            p.moving = false;
            p.standing = Pose {};
            p.trackersOn = false;
            p.realigner.startFrom(circle, 1);
            const Correction map { 1.9, { 0.4, 0.05, -0.6 } }, elsewhere { 0.1, { 0.1, 0.0, 0.45 } };
            p.drift = map.inverse();
            p.floor = map.shift.y();
            for (const auto& corner : circle)
                p.room.push_back(elsewhere.apply(map.apply(corner)));
            p.run(14);
            for (size_t i = 0; i < circle.size(); i++)
                p.room[i] = map.apply(circle[i]);
            p.standing->pos = { 0.1, -0.03, 0.45 };
            p.run(30);
            p.trackersOn = true;
            if (takenOffFirst) {
                p.place = { 2.5, 0.0, 1.5 }; // nobody is near them yet
                p.takenOff = true;
                p.run(20);
                check(p.corrections == 0, "recentered before: waits until the trackers are worn");
                p.place = Eigen::Vector3d::Zero();
                p.takenOff = false;
            }
            p.run(15);
            return p;
        };
        for (const bool takenOffFirst : { false, true }) {
            const Person p = recenteredBefore(takenOffFirst);
            check(p.corrections == 1 && p.last == Event::RoomRealigned && p.error() < 0.001, takenOffFirst ? "recentered before: right once they're worn" : "recentered before: the trackers tell which circle is the old one");
        }
        boundary.realigner.reset();
        check(boundary.realigner.worn().trackers.empty(), "last run: a new calibration forgets it");
    }

    // the trackers are taken off and put down, and the headset stays on
    {
        const auto play = [](bool takesOff) {
            Person p;
            p.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .afterWalkOut = true, .checkHeight = true, .rememberWorn = true };
            p.run(600);
            (void)p.realigner.takeWornChanged();
            // what's remembered is brought up to date every 15 minutes. they come off a few minutes before that
            for (int i = 0; i < 2000 && !p.realigner.takeWornChanged(); i++)
                p.run(1);
            const Worn before = p.realigner.worn();
            p.run(750);
            p.takenOff = takesOff;
            p.run(400);
            double change = 0.0;
            for (const auto& [serial, offset] : p.realigner.worn().trackers)
                change = std::max(change, std::abs(offset.y() - before.trackers.at(serial).y()));
            return std::pair(before.trackers.size(), change);
        };
        const auto worn = play(false), lying = play(true);
        check(worn.first == 3 && worn.second < 0.01, "taken off: while they're worn, what's remembered stays");
        check(lying.first == 3 && lying.second < 0.01, "taken off: trackers that lie on the floor aren't remembered as how they're worn");
    }

    // one tracker loses its place and shows up far below the floor, for a moment or for a minute
    {
        const auto play = [](double lostFor, bool remembers) {
            Person p;
            p.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .afterWalkOut = true, .checkHeight = true, .rememberWorn = remembers };
            p.run(900);
            const Worn before = p.realigner.worn();
            p.leftLostPlace = 1.2;
            p.run(lostFor);
            p.leftLostPlace = 0.0;
            p.run(1200);
            double change = 0.0;
            for (const auto& [serial, offset] : p.realigner.worn().trackers)
                change = std::max(change, std::abs(offset.y() - before.trackers.at(serial).y()));
            p.trackersOn = false; // then a walk-out, and they all come back too low
            p.run(10);
            p.drift = Correction { 0.0, { 0.0, -0.06, 0.0 } }.after(p.drift);
            p.trackersOn = true;
            p.run(300);
            return std::pair(p, change);
        };
        for (const double lostFor : { 0.0, 0.3, 60.0 }) {
            const auto [p, change] = play(lostFor, true);
            check(p.corrections == 1 && p.last == Event::WalkOutRealigned && p.error() < 0.02, lostFor == 0.0 ? "lost its place: without that, the height is fixed after a walk-out" : lostFor < 1.0 ? "lost its place for a moment: the height is still fixed after a walk-out" : "lost its place for a minute: the height is still fixed after a walk-out");
            check(change < 0.01, lostFor == 0.0 ? "lost its place: without that, what's remembered stays" : lostFor < 1.0 ? "lost its place for a moment: what's remembered stays" : "lost its place for a minute: what's remembered stays");
        }
        check(play(0.3, false).first.error() < 0.02, "lost its place for a moment: also without remembering how they're worn");
    }

    // a chest tracker that is switched on a while after the others
    {
        const auto play = [](bool chestLater, double low) {
            Person p;
            p.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .afterWalkOut = true, .checkHeight = true, .rememberWorn = true };
            p.chest = !chestLater;
            p.run(400); // the first time it remembers how they're worn
            p.chest = true;
            p.run(2000);
            p.trackersOn = false; // a walk-out, and they come back too low
            p.run(10);
            p.drift = Correction { 0.0, { 0.0, -low, 0.0 } }.after(p.drift);
            p.trackersOn = true;
            p.run(300);
            return p;
        };
        const Person fromStart = play(false, 0.06), later = play(true, 0.06);
        check(later.realigner.worn().trackers.size() == 4 && std::abs(later.realigner.worn().trackers.at("waist").y() - fromStart.realigner.worn().trackers.at("waist").y()) < 0.01, "chest tracker switched on later: the waist is remembered at the height it's worn");
        check(std::abs(later.realigner.worn().trackers.at("chest").y() - fromStart.realigner.worn().trackers.at("chest").y()) < 0.01, "chest tracker switched on later: and so is the chest");
        check(fromStart.corrections == 1 && fromStart.error() < 0.02, "chest tracker from the start: the height is fixed after a walk-out");
        check(later.corrections == 1 && later.last == Event::WalkOutRealigned && later.error() < 0.02, "chest tracker switched on later: the height is still fixed after a walk-out");
        check(play(true, 0.0).corrections == 0 && play(false, 0.0).corrections == 0, "chest tracker switched on later: nothing moves when they're fine");
    }

    // the headset loses its place while awake, and SteamVR moves the room
    {
        // from the headset's own space to standing: a pose, and what the raw head does around the change
        const auto play = [](bool on, bool headJumps, double lost, double late, double interval = 0.05, bool sleptBefore = false) {
            const Pose before { yaw(0.4), { 0.3, -0.1, 0.2 } };
            const Pose after { yaw(0.4 + 0.016), { 0.36, 0.16, 0.16 } };
            Realigner r;
            r.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .undoJumps = on };
            std::vector<Correction> done;
            for (double t = 0.0; t < 60.0; t += interval) {
                Snapshot s;
                s.time = t;
                s.standing = t < 30.0 + late ? before : after;
                if (t < 30.0 - lost || t >= 30.0)
                    s.head = Pose { yaw(0.0), Eigen::Vector3d(0.5 * std::sin(t), 1.6, 0.0) + Eigen::Vector3d(headJumps && t < 30.0 && t > 20.0 ? 4.6 : 0.0, 0.0, 0.0) };
                if (sleptBefore && t >= 5.0 && t < 5.0 + interval)
                    r.onSleep(); // taken off for a moment, long before
                if (const auto c = r.update(s); c && r.lastEvent() == Event::JumpUndone)
                    done.push_back(*c);
            }
            return done;
        };
        const Eigen::Vector3d p(0.7, 0.1, -1.2); // a tracker, where it was
        const auto exact = [&](const std::vector<Correction>& done) {
            const Eigen::Vector3d standing = yaw(0.4) * p + Eigen::Vector3d(0.3, -0.1, 0.2);
            return done.size() == 1 && (yaw(0.416) * done[0].apply(p) + Eigen::Vector3d(0.36, 0.16, 0.16) - standing).norm() < 1e-6;
        };
        check(exact(play(true, true, 0.0, 0.0)), "jump: the trackers stay where they were in the room");
        check(exact(play(true, true, 1.0, 0.0)), "jump: also when the headset was lost for a second");
        check(exact(play(true, true, 1.0, -0.5)), "jump: also when the room moved before the headset came back");
        check(exact(play(true, true, 0.0, 0.5)), "jump: also when the room moved a moment later");
        bool slow = true;
        for (double late = 0.0; late < 1.0; late += 0.07)
            slow &= exact(play(true, true, 0.0, late, 0.5)) && exact(play(true, true, 0.0, late, 0.6));
        check(slow, "jump: also with slow updates");
        check(play(true, false, 0.0, 0.0, 0.5).empty(), "jump: leaves a reset alone with slow updates");
        check(play(true, false, 0.0, 0.0).empty(), "jump: leaves a floor or room reset alone");
        check(play(true, false, 1.0, 0.0).empty(), "jump: leaves a reset alone while the headset is lost for a second");
        check(play(true, true, 0.0, 5.0).empty(), "jump: leaves a reset a while after a jump alone");
        check(play(false, true, 0.0, 0.0).empty(), "jump: does nothing when it's off");
        check(exact(play(true, true, 0.0, 0.0, 0.05, true)) && exact(play(true, true, 1.0, 0.0, 0.5, true)), "jump: still works after the headset was taken off for a moment, with the sleep fix off");
        check(play(true, false, 0.0, 0.0, 0.05, true).empty() && play(false, true, 0.0, 0.0, 0.05, true).empty(), "jump: and still leaves a reset alone then, and does nothing when it's off");
    }

    // A few steps after a start show how far the trackers are turned
    {
        struct Walked {
            int corrections = 0;
            Event last = Event::None;
            double turnLeft = 0.0; // radians
            double offBy = 0.0; // at the waist
        };
        struct Walk {
            Correction drift;
            bool on = true;
            bool started = true;
            double stride = 0.9; // how far out, metres
            bool spare = false;
            bool waving = false; // a tracker in the hand instead of walking
            bool feetStay = false; // only the head and the waist go
            bool remembers = false;
            double interval = 0.5;
            bool slept = false; // the headset was taken off for a moment before the walk
        };
        const auto walk = [](const Walk& w) {
            Realigner r;
            r.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .turnFromWalk = w.on };
            const Eigen::Vector3d waistWorn(0.0, -0.7, 0.1), leftWorn(-0.12, -1.55, 0.05), rightWorn(0.12, -1.55, 0.05);
            if (w.remembers)
                r.startWorn({ 1.65, { { "waist", waistWorn }, { "left", leftWorn }, { "right", rightWorn } }, true });
            if (w.started)
                r.onStart();
            Walked done;
            Correction applied;
            Eigen::Vector3d waistNow = Eigen::Vector3d::Zero(), waistTrue = Eigen::Vector3d::Zero();
            for (double t = 0.0; t < 60.0; t += w.interval) {
                // stands for 20 seconds, then out and back along a slanted line, turning around at the far end
                const double phase = t < 20.0 || w.waving ? 0.0 : (t - 20.0) * 2.0 * EIGEN_PI / 6.0;
                const double out = 0.5 * w.stride * (1.0 - std::cos(phase));
                const Eigen::Vector3d base = Eigen::Vector3d(0.3, 0.0, -0.2) + out * Eigen::Vector3d(0.8, 0.0, 0.6);
                const Eigen::Quaterniond facing = yaw(std::sin(phase) >= 0.0 ? 0.4 : 0.4 + EIGEN_PI);
                Snapshot s;
                s.time = t;
                s.head = Pose { facing, base + Eigen::Vector3d(0.0, 1.65, 0.0) + facing * Eigen::Vector3d(0.0, 0.0, -0.05 * std::sin(phase)) };
                const Correction all = applied.after(w.drift);
                const auto wear = [&](const char* name, const Eigen::Vector3d& worn) {
                    const Eigen::Vector3d sway = facing * Eigen::Vector3d(0.0, 0.0, name[0] == 'l' ? 0.1 * std::sin(4.0 * phase) : name[0] == 'r' ? -0.1 * std::sin(4.0 * phase) : 0.0);
                    s.trackers[name] = { all.rotation() * facing, all.apply(base + Eigen::Vector3d(0.0, 1.65, 0.0) + facing * worn + sway) };
                };
                wear("waist", waistWorn);
                wear("left", leftWorn);
                wear("right", rightWorn);
                if (w.feetStay) {
                    s.trackers["left"].pos = all.apply(Eigen::Vector3d(0.3, 0.0, -0.2) + yaw(0.4) * Eigen::Vector3d(-0.12, 0.1, 0.05));
                    s.trackers["right"].pos = all.apply(Eigen::Vector3d(0.3, 0.0, -0.2) + yaw(0.4) * Eigen::Vector3d(0.12, 0.1, 0.05));
                }
                if (w.waving)
                    s.trackers["waist"].pos = all.apply(base + Eigen::Vector3d(0.6 * std::cos(2.0 * t), 1.2, 0.6 * std::sin(3.0 * t)));
                if (w.spare)
                    s.trackers["spare"] = { all.rotation(), all.apply({ 1.2, 0.8, 0.4 }) };
                if (w.slept && t >= 5.0 && t < 5.0 + w.interval)
                    r.onSleep();
                if (const auto c = r.update(s)) {
                    applied = c->after(applied);
                    done.corrections++;
                }
                if (r.lastEvent() != Event::None)
                    done.last = r.lastEvent();
                waistTrue = base + Eigen::Vector3d(0.0, 1.65, 0.0) + facing * waistWorn;
                waistNow = applied.after(w.drift).apply(waistTrue);
            }
            done.turnLeft = std::remainder(applied.after(w.drift).turn, 2.0 * EIGEN_PI);
            done.offBy = (waistNow - waistTrue).norm();
            return done;
        };
        const double deg = EIGEN_PI / 180.0;
        const Correction turned { 25.0 * deg, { 0.3, 0.0, -0.2 } };
        const Walked fixed = walk({ .drift = turned });
        check(fixed.corrections == 1 && fixed.last == Event::WalkTurnRealigned && std::abs(fixed.turnLeft) < 1.0 * deg && fixed.offBy < 0.15, "a few steps: turns them back");
        const Walked remembered = walk({ .drift = turned, .remembers = true });
        check(remembered.corrections >= 1 && std::abs(remembered.turnLeft) < 1.0 * deg && remembered.offBy < 0.03, "a few steps: and puts them where they're worn when it knows that");
        const Walked far = walk({ .drift = { -110.0 * deg, { 1.2, 0.0, 0.7 } } });
        check(far.corrections == 1 && std::abs(far.turnLeft) < 1.0 * deg && far.offBy < 0.15, "a few steps: also from 110 degrees and 4 feet off");
        check(walk({ .drift = turned, .interval = 0.1 }).corrections == 1, "a few steps: also with fast updates");
        check(walk({}).corrections == 0, "a few steps: moves nothing when they're fine");
        check(walk({ .drift = { 6.0 * deg, { 0.0, 0.0, 0.0 } } }).corrections == 0, "a few steps: leaves a small turn alone");
        check(walk({ .drift = turned, .stride = 0.3 }).corrections == 0, "a few steps: one small step isn't enough");
        check(walk({ .drift = turned, .on = false }).corrections == 0, "a few steps: does nothing when it's off");
        check(walk({ .drift = turned, .started = false }).corrections == 0, "a few steps: only listens after a start or a sleep");
        const Walked afterSleep = walk({ .drift = turned, .started = false, .slept = true });
        check(afterSleep.corrections == 1 && std::abs(afterSleep.turnLeft) < 1.0 * deg, "a few steps: listens after a sleep with the sleep fix off too");
        check(walk({ .started = false, .slept = true }).corrections == 0, "a few steps: and moves nothing then when they're fine");
        const Walked spare = walk({ .drift = turned, .spare = true });
        check(spare.corrections == 1 && std::abs(spare.turnLeft) < 1.0 * deg, "a few steps: a tracker on a desk doesn't matter");
        check(walk({ .drift = turned, .waving = true }).corrections == 0, "a few steps: waving a tracker about isn't a walk");
        const Walked leaning = walk({ .drift = turned, .feetStay = true });
        check(leaning.corrections == 0, "a few steps: leaning far over with the feet on the floor isn't a walk");

        // With the fix after a sleep off, the boundary from before the sleep is kept for the next restart, as the trackers
        // may be off. Once a few steps turned them back they belong with the boundary of now. Kept, the next restart
        // would turn them a second time
        {
            Realigner r;
            r.options = { .afterSleep = false, .afterRestart = true, .tPose = false, .afterWalkOut = true, .turnFromWalk = true };
            const Eigen::Vector3d waistWorn(0.0, -0.7, 0.1), leftWorn(-0.12, -1.55, 0.05), rightWorn(0.12, -1.55, 0.05);
            const Correction headsetMoved = turned.inverse();
            std::vector<Eigen::Vector3d> roomNow = room;
            Correction drift, applied;
            int corrections = 0;
            Event last = Event::None;
            const auto step = [&](Realigner& realigner, double t, double phase, bool head) {
                const double out = 0.45 * (1.0 - std::cos(phase));
                const Eigen::Vector3d base = Eigen::Vector3d(0.3, 0.0, -0.2) + out * Eigen::Vector3d(0.8, 0.0, 0.6);
                const Eigen::Quaterniond facing = yaw(std::sin(phase) >= 0.0 ? 0.4 : 0.4 + EIGEN_PI);
                Snapshot s;
                s.time = t;
                s.room = roomNow;
                if (head)
                    s.head = Pose { facing, base + Eigen::Vector3d(0.0, 1.65, 0.0) };
                const Correction all = applied.after(drift);
                for (const auto& [name, worn] : { std::pair { "waist", waistWorn }, std::pair { "left", leftWorn }, std::pair { "right", rightWorn } })
                    s.trackers[name] = { all.rotation() * facing, all.apply(base + Eigen::Vector3d(0.0, 1.65, 0.0) + facing * worn) };
                if (const auto c = realigner.update(s)) {
                    applied = c->after(applied);
                    corrections++;
                }
                if (realigner.lastEvent() != Event::None)
                    last = realigner.lastEvent();
            };
            double t = 0.0;
            for (; t < 30.0; t += 0.5)
                step(r, t, 0.0, true);
            r.onSleep();
            for (; t < 50.0; t += 0.5)
                step(r, t, 0.0, false);
            drift = headsetMoved.inverse();
            for (auto& corner : roomNow)
                corner = headsetMoved.apply(corner);
            r.onSleep();
            for (; t < 70.0; t += 0.5)
                step(r, t, 0.0, true);
            check(corrections == 0, "a few steps, fix after a sleep off: nothing moves until they walk");
            for (const double start = t; t < 110.0; t += 0.5)
                step(r, t, (t - start) * 2.0 * EIGEN_PI / 6.0, true);
            check(corrections == 1 && last == Event::WalkTurnRealigned && std::abs(std::remainder(applied.after(drift).turn, 2.0 * EIGEN_PI)) < 1.0 * deg, "a few steps, fix after a sleep off: turns them back");
            check(r.room().size() == roomNow.size() && (r.room()[0] - roomNow[0]).norm() < 1e-9, "a few steps, fix after a sleep off: the boundary of now goes with them");
            Realigner restarted;
            restarted.options = r.options;
            restarted.startFrom(r.room());
            corrections = 0;
            for (const double start = t; t < start + 20.0; t += 0.5)
                step(restarted, t, 0.0, true);
            check(corrections == 0 && std::abs(std::remainder(applied.after(drift).turn, 2.0 * EIGEN_PI)) < 1.0 * deg, "a few steps, fix after a sleep off: and the next restart doesn't turn them again");
        }
    }

    // someone switches to other controllers, and the headset's own go to sleep unused a few minutes later. Only the
    // headset's own sleep matters
    {
        const auto event = [](Person& p, uint32_t device) {
            if (isHeadsetSleep(device))
                p.realigner.onSleep();
        };
        Person p; // no boundary, as with a headset that doesn't share it
        p.run(300);
        event(p, 1);
        event(p, 2);
        p.run(5);
        check(p.realigner.state() == State::Learning && p.last == Event::None, "unused controllers fall asleep: doesn't wait for a T-pose");
        event(p, 2);
        p.run(60);
        check(p.realigner.state() == State::Learning && p.corrections == 0, "unused controllers wake up: nothing happens");
        event(p, 0);
        p.run(5);
        check(p.realigner.state() == State::WaitingForPose, "the headset itself sleeps: waits for a T-pose");

        Person unnamed;
        unnamed.run(300);
        event(unnamed, 0xFFFFFFFF);
        unnamed.run(5);
        check(unnamed.realigner.state() == State::WaitingForPose, "a sleep that doesn't say whose: treated as the headset's");
        check(isHeadsetSleep(64) && !isHeadsetSleep(63), "a sleep that doesn't say whose: any number no device can have");
    }

    // touching them with the controllers
    {
        const auto worn = [](bool on = true) {
            Person p;
            p.realigner.options = { .afterSleep = false, .afterRestart = false, .tPose = false, .touch = on };
            p.run(120);
            p.last = Event::None;
            p.moving = false;
            return p;
        };
        const auto left = [](const Person& p) { return p.applied.after(p.drift).shift; };
        const Eigen::Vector3d slide(0.14, 0.0, -0.07);

        for (const auto where : { Person::Waist, Person::Feet }) {
            Person p = worn();
            p.drift.shift = slide;
            if (where == Person::Feet)
                p.sit = 0.8; // bending down
            p.touching = where;
            p.run(where == Person::Feet ? 1.5 : 2.5);
            check(p.corrections == 0, "touch: not before they're held");
            p.run(1.5);
            check(p.corrections == 1 && p.last == Event::TouchRealigned && left(p).norm() < 0.01, where == Person::Feet ? "touch both feet: moves them back" : "touch the waist: moves them back");
            check(p.realigner.lastTouch().feet == (where == Person::Feet), "touch: knows which ones");
            p.last = Event::None;
            p.run(20);
            check(p.corrections == 1 && p.last == Event::None, "touch: only once while they're held");
            p.touching = Person::Free;
            p.run(2);
            p.touching = where;
            p.run(4);
            check(p.corrections == 1 && p.last == Event::TouchNotNeeded, "touch again: they're fine");

            // and nothing it learned while they were off moves them again
            p.touching = Person::Free;
            p.sit = 0.0;
            p.moving = true;
            p.realigner.options.afterWalkOut = true;
            p.run(200);
            p.trackersOn = false;
            p.run(10);
            p.trackersOn = true;
            p.run(120);
            check(p.corrections == 1, "touch: the check after a walk-out agrees");
        }

        Person off = worn(false);
        off.drift.shift = slide;
        off.touching = Person::Waist;
        off.run(10);
        check(off.corrections == 0 && off.last == Event::None, "touch switched off: nothing");

        Person lying = worn();
        lying.lyingDown = true;
        lying.drift.shift = slide;
        lying.touching = Person::Waist;
        lying.run(4);
        check(lying.corrections == 1 && left(lying).norm() < 0.01, "touch the waist lying down: moves them back");

        Person aimed = worn();
        aimed.touching = Person::Waist;
        aimed.aim = { 0.03, 0.08, 0.02 };
        aimed.run(4);
        check(aimed.corrections == 0 && aimed.last == Event::TouchNotNeeded, "touch good ones a bit off the middle: leaves them alone");

        Person low = worn();
        low.drift.shift = { 0.0, -0.2, 0.0 };
        low.touching = Person::Waist;
        low.run(4);
        low.touching = Person::Free;
        low.run(1);
        low.touching = Person::Waist;
        low.sit = 0.3;
        low.run(4);
        check(low.corrections == 1 && left(low).norm() < 0.01, "touch when they're far too low: moves them up, also when standing says so first");

        Person sides = worn();
        sides.sit = 0.8;
        sides.touching = Person::FeetSides;
        sides.run(10);
        check(sides.corrections == 0 && sides.last == Event::None, "feet touched on the outer sides instead of on top: nothing moves");

        Person lyingFeet = worn();
        lyingFeet.lyingDown = true;
        lyingFeet.drift.shift = slide;
        lyingFeet.touching = Person::Feet;
        lyingFeet.run(3);
        check(lyingFeet.corrections == 1 && left(lyingFeet).norm() < 0.01, "touch both feet lying down: moves them back");

        Person belly = worn();
        belly.touching = Person::Belly;
        belly.run(10);
        check(belly.corrections == 0, "hands still in front of the belly: nothing moves");

        Person down = worn();
        down.drift.shift = slide;
        down.sit = 0.8;
        down.touching = Person::PutDown;
        down.run(10);
        check(down.corrections == 0, "everything lies on the floor side by side: nothing moves");

        Person base = worn();
        base.drift.shift = slide;
        base.otherControllers = true;
        base.run(10);
        check(base.corrections == 0 && base.last == Event::None, "controllers tracked like the trackers: nothing");

        // after a sleep, before the boundary is back. it can still come, and then it has to end up in the same place
        Person slept;
        slept.realigner.options = { .afterRestart = false, .touch = true };
        slept.room = { { -1.5, 0, -1 }, { -1.5, 0, 1 }, { 1.2, 0, 1.3 }, { 1.5, 0, -1 } };
        slept.run(120);
        slept.realigner.onSleep();
        const auto before = slept.room;
        slept.drift = { 0.0, slide };
        slept.room.clear();
        slept.moving = false;
        slept.touching = Person::Waist;
        slept.aim = { 0.0, 0.0, 0.03 };
        slept.run(8);
        check(slept.corrections == 1 && slept.last == Event::TouchRealigned && left(slept).norm() < 0.04, "touch after a sleep without a boundary: moves them back");
        slept.touching = Person::Free;
        // the headset's own space moved the other way compared with the trackers
        for (const auto& corner : before)
            slept.room.push_back(corner - slide);
        slept.run(10);
        check(slept.realigner.state() == State::Learning && left(slept).norm() < 0.01, "touch after a sleep, then the boundary comes back: ends up exactly right");
    }

    std::printf("%d failed\n", failures);
    return failures;
}
