#pragma once

// Puts the trackers back after the headset sleeps.
//
// A headset that tracks itself can reload its room map with a different origin when it wakes. The calibration
// still points at the old origin, so every tracker ends up shifted and turned by the same amount.
//
// The room boundary moves with the map, so comparing it before and after the sleep gives the move exactly. That also
// works without trackers, with only controllers that are tracked the same way.
//
// When that can't be used there's a fallback. While the calibration is good, this learns where each tracker usually
// sits relative to the head. After a wake it waits for a T-pose held still, and moves the trackers back to where they belong. That gets within a few
// centimetres, so it then keeps averaging over normal movement for a while and eases out some of what's left.
//
// Pure logic, no SteamVR needed. Everything is in one y-up space, with the current calibration applied to the trackers.

#include <Eigen/Geometry>

#include <deque>
#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace spacecal::wake {

struct Pose {
    Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
};

struct Snapshot {
    double time = 0.0;
    double floor = 0.0; // height of the floor
    std::optional<Pose> head;
    std::optional<Eigen::Vector3d> leftHand;
    std::optional<Eigen::Vector3d> rightHand;
    // controllers tracked by the same system as the trackers. after a sleep they're off by as much as the trackers are
    std::optional<Eigen::Vector3d> leftHandWithTrackers;
    std::optional<Eigen::Vector3d> rightHandWithTrackers;
    std::map<std::string, Pose> trackers; // by serial, only the ones that are tracking
    // For touching the trackers on top, from the poses that SteamVR shows. The ones above leave out what the driver adds
    // last, and for some trackers that turns them upside down
    std::optional<Eigen::Vector3d> leftHandShown;
    std::optional<Eigen::Vector3d> rightHandShown;
    std::map<std::string, Eigen::Vector3d> trackerTops; // see topOf
    std::vector<Eigen::Vector3d> room; // corners of the room boundary, empty if there is none
    uint64_t roomMap = 0; // which map of the room the headset is using, 0 if unknown
    std::optional<Pose> standing; // from the headset's own space to the one with the floor at zero
};

// Where the middle of a controller is that's held on top of this tracker, from the pose that SteamVR shows
Eigen::Vector3d topOf(const Pose& shown);

// p' = turn about the vertical * p + shift
struct Correction {
    double turn = 0.0; // radians
    Eigen::Vector3d shift = Eigen::Vector3d::Zero();

    [[nodiscard]] Eigen::Quaterniond rotation() const { return Eigen::Quaterniond(Eigen::AngleAxisd(turn, Eigen::Vector3d::UnitY())); }
    [[nodiscard]] Eigen::Vector3d apply(const Eigen::Vector3d& p) const { return rotation() * p + shift; }
    [[nodiscard]] Correction inverse() const { return { -turn, -(rotation().conjugate() * shift) }; }
    [[nodiscard]] Correction after(const Correction& first) const { return { turn + first.turn, rotation() * first.shift + shift }; }
};

// Whether SteamVR's event for a device going to sleep or waking up is about the headset, by the event's device number.
// Every device gets those, and one that's only lying around unused says nothing about where the headset is. An event
// that doesn't name a device still counts, as missing a real sleep would leave the trackers off
constexpr bool isHeadsetSleep(uint32_t device)
{
    constexpr uint32_t k_HEADSET = 0, k_MAX_DEVICES = 64; // the same as in openvr.h
    return device == k_HEADSET || device >= k_MAX_DEVICES;
}

// SteamVR can report a boundary whose corners are all in one spot, which says nothing about the room
[[nodiscard]] bool hasSize(const std::vector<Eigen::Vector3d>& room);

// Where the trackers were worn in an earlier run with the same calibration. By serial, from the head, in the frame the
// head faces
struct Worn {
    double headHeight = 0.0; // while standing
    std::map<std::string, Eigen::Vector3d> trackers;
    bool fromNeck = false; // the heights are from the top of the neck while standing straight. older versions saved them from the headset
};

enum class State {
    Learning, // calibration is trusted
    Asleep,
    WaitingForPose, // awake again, the trackers may be off
    Refining, // moved them back, easing out the rest
};

enum class Event {
    None,
    Waiting, // woke up, a T-pose will fix the trackers
    NotNeeded, // woke up, the trackers are fine
    CannotTell, // woke up, and nothing can tell whether the trackers moved
    SlightlyOff, // woke up, off by little enough to ease it out
    RoomRealigned, // moved them by as much as the room boundary moved
    Realigned, // moved them with a T-pose
    Refined,
    WalkOutRealigned, // moved them after a walk-out or at startup, back to where they're worn
    WalkOutFine, // checked after a walk-out or at startup, the trackers are fine
    PoseRealigned, // moved them because the user held a T-pose
    PoseNotNeeded, // the user held a T-pose, but they are about right
    JumpUndone, // the headset found its place again and the room jumped with it, moved them by as much
    WalkTurnRealigned, // turned them after a few steps showed that they were turned by a lot
    TouchRealigned, // moved them to where the user touched them with the controllers
    TouchNotNeeded, // the user touched them, but they are about right
};

class Realigner {
public:
    // what it may fix. what's off is left alone
    struct Options {
        bool afterSleep = true;
        bool afterRestart = true;
        bool tPose = true; // when the room boundary can't tell
        bool afterWalkOut = false; // or after the headset was taken off
        bool checkHeight = false; // the checks after a walk-out and after a restart also compare the height
        bool rememberWorn = false; // how they're worn, for a check after a restart
        bool manualPose = false; // when the user holds a T-pose, for a while after the trackers could have come off
        bool undoJumps = false; // when the headset loses its place while awake
        bool turnFromWalk = false; // a big turn, from the first few steps after a start or a sleep
        bool touch = false; // when the user touches them with both controllers
    };
    Options options;

    // the calibration was replaced: forget everything but the options
    void reset();
    // The app just started with a calibration from an earlier run, made with this room boundary. The headset may have
    // loaded its room map differently since, so treat it like a sleep. There's no T-pose fallback for this one, as the
    // trackers may be worn differently by now.
    void startFrom(std::vector<Eigen::Vector3d> room, uint64_t roomMap = 0);
    // How the trackers were worn in the last run, for the calibration it starts with. Call it after startFrom. The room
    // can come back a few inches off, or not have a boundary at all, so this gets checked once
    void startWorn(Worn worn);
    // what to pass to startWorn next time
    [[nodiscard]] const Worn& worn() const { return m_worn; }
    // whether that changed since the last call
    [[nodiscard]] bool takeWornChanged() { return std::exchange(m_wornChanged, false); }
    // the headset went to sleep, or stopped tracking
    void onSleep();
    // the app just started with a calibration from an earlier run. Call it after startFrom and startWorn
    void onStart() { m_walkArmed = true; }
    // the headset was put back on, whether or not it slept
    void onHeadsetPutOn() { m_listenAfterWake = true; }

    // Returns a correction to put on top of the current calibration, if it should change now
    std::optional<Correction> update(const Snapshot& now);

    [[nodiscard]] State state() const { return m_state; }
    [[nodiscard]] bool isStartingUp() const { return m_startingUp; }
    // the boundary that goes with the current calibration, to pass to startFrom next time
    [[nodiscard]] const std::vector<Eigen::Vector3d>& room() const { return m_room; }
    [[nodiscard]] uint64_t roomMap() const { return m_roomMap; }
    [[nodiscard]] bool hasLearnedEnough() const { return learnedEnough(m_model, k_ENOUGH_SAMPLES); }
    // the headset stopped tracking, or the trackers may be off: the room boundary matters right now
    [[nodiscard]] bool needsRoom() const { return m_state == State::Asleep || m_state == State::WaitingForPose || !std::isnan(m_headLostSince); }
    // the last sleep or restart ended with CannotTell
    [[nodiscard]] bool gaveUp() const { return m_gaveUp; }
    // How far the trackers were from where the controllers touched them, and on what. For the log
    struct Touch {
        bool feet = false; // one controller on each foot, or both on the waist
        Eigen::Vector3d shift = Eigen::Vector3d::Zero();
        double apart = 0.0; // the controllers
    };
    [[nodiscard]] const Touch& lastTouch() const { return m_lastTouch; }
    // what happened in the last update
    [[nodiscard]] Event lastEvent() const { return m_event; }
    [[nodiscard]] double wantedUpdateInterval() const;

private:
    struct TrackerModel {
        double samples = 0.0;
        Eigen::Vector3d offset = Eigen::Vector3d::Zero(); // from the head, in the frame the head faces
        double tall = 0.0; // how far below the head while they stand straight
        double tallSamples = 0.0;
        double tallLowest = 0.0;
        int tallFar = 0; // how many times in a row it was far outside what it has seen
        std::array<float, 64> tallCounts {};
        struct TallCount {
            double tall, samples, lowest;
            std::array<float, 64> counts;
        };
        std::optional<TallCount> tallBefore; // what it had before it started over, for a tracker that comes back
        void learnTall(double below, double forget);
        double standing = 0.0; // how high the head is above the floor while this one is as far below it as that
        double standingSamples = 0.0;
        double varHorizontal = 0.0;
        double varVertical = 0.0;
        double yawCos = 0.0; // which way it faces compared with the head
        double yawSin = 0.0;
    };
    using Model = std::map<std::string, TrackerModel>;
    static constexpr double k_ENOUGH_SAMPLES = 240.0;

    // running sums for fitting trackers to where the model expects them
    struct Fit {
        double weight = 0.0;
        double firstTime = NAN;
        double lastTime = NAN;
        Eigen::Vector3d from = Eigen::Vector3d::Zero();
        Eigen::Vector3d to = Eigen::Vector3d::Zero();
        double dot = 0.0;
        double cross = 0.0;
        double fromSquared = 0.0;
        double faceCos = 0.0;
        double faceSin = 0.0;
    };

    [[nodiscard]] static bool learnedEnough(const Model& model, double samples);
    void learn(const Snapshot& now);
    // whether `before` is from sitting and `now` from standing. both from the head
    [[nodiscard]] static bool satBefore(const std::map<std::string, Eigen::Vector3d>& before, const std::map<std::string, Eigen::Vector3d>& now);
    // handsAreOff: the hands are in the trackers' space, so where they are relative to the head says little
    [[nodiscard]] bool isTPose(const Snapshot& s, bool handsAreOff) const;
    [[nodiscard]] std::optional<Snapshot> poseFrom(const Snapshot& now, bool& handsAreOff) const;
    [[nodiscard]] bool isHeldStill(double seconds) const;
    void addToFit(Fit& fit, const Snapshot& now, double bodyYaw, const Correction& base, const Correction& guess) const;
    [[nodiscard]] std::optional<Correction> solve(const Fit& fit) const;
    [[nodiscard]] std::optional<Correction> solveTPose() const;
    [[nodiscard]] Eigen::Vector3d trackerCenter(const Snapshot& now) const;
    std::optional<Correction> refine(const Snapshot& now);
    // how the room moved over the sleep, if the boundary is still the same shape
    [[nodiscard]] std::optional<Correction> compareRooms(const Snapshot& now) const;
    [[nodiscard]] std::optional<Correction> compareRooms(const std::vector<Eigen::Vector3d>& old, const Snapshot& now) const;
    // whether the trackers would be about where this person wears them. nothing if it can't tell right now
    [[nodiscard]] std::optional<bool> looksWorn(const Snapshot& now, const Correction& c) const;
    std::optional<Correction> updateRoom(const Snapshot& now);
    // The user can recenter before the trackers are on. A headset that draws a circle around the user draws a new one
    // then, and that says nothing about the map. So the circle from before the sleep or restart goes along with the new
    // one, by what the two had in common until then. Returns whether it's still finding out what happened
    [[nodiscard]] bool followRecenter(const Snapshot& now, std::optional<Correction>& move);
    // That only holds if nobody had recentered while the trackers or the app were off, and the boundary can't tell.
    // The trackers can, once they're worn: one of the two answers puts them nearer to the body. Nothing while it's unclear
    [[nodiscard]] std::optional<Correction> pickAfterRecenter(const Snapshot& now, const Correction& followed);
    void forgetStaleRoom();
    // The headset can come back from a walk-out with its map a few inches off, and nothing says so. So compare the
    // first 20 seconds of standing with how the trackers were worn before. Same after a restart, with the last run.
    std::optional<Correction> checkAfterWalkOut(const Snapshot& now);
    // Averages the trackers that are worn at the same height, like both feet. Then it doesn't matter which one is on
    // which foot, or how far apart they are. Leaves out heights where one of the known trackers is missing.
    using Heights = std::map<int, Eigen::Vector3d>;
    [[nodiscard]] static int levelOf(const Eigen::Vector3d& offset, double headHeight);
    [[nodiscard]] static Heights byHeight(const std::map<std::string, Eigen::Vector3d>& offsets, const std::map<std::string, Eigen::Vector3d>& values, double headHeight);
    // the ones of `offsets` that `others` has too
    [[nodiscard]] static std::map<std::string, Eigen::Vector3d> alsoIn(const std::map<std::string, Eigen::Vector3d>& offsets, const std::map<std::string, Eigen::Vector3d>& others);
    [[nodiscard]] static std::map<std::string, Eigen::Vector3d> learned(const Model& model, double minSamples, double headHeight);
    // How high the head is while they stand, going by the lowest of these trackers. Sitting for half an hour or setting
    // the floor lower for a while must not change what's remembered
    [[nodiscard]] static std::optional<double> standingHeight(const Model& model, const std::map<std::string, Eigen::Vector3d>& offsets);
    struct Look {
        Heights misses; // from the trackers to where they're usually worn
        Eigen::Quaterniond torso; // however that tracker is mounted
    };
    [[nodiscard]] std::optional<Look> lookNow(const Snapshot& now, double yaw, bool armsOut) const;
    void checkDone(bool moved);
    // notices the moments after which the trackers can be off
    void watchForBreaks(const Snapshot& now);
    std::optional<Correction> checkWorn(const Snapshot& now);
    // The user sees that something is off, and holds a T-pose
    std::optional<Correction> manualPose(const Snapshot& now);
    void updateWorn(const Snapshot& now);
    void forgetExceptWorn();
    // no height if that's unclear. heightKnown says whether it is in there, as 0 can also mean that it couldn't tell
    [[nodiscard]] std::optional<Eigen::Vector3d> agreedShift(bool& heightKnown) const;
    [[nodiscard]] static bool isOff(const Eigen::Vector3d& shift);
    // The headset can lose its place for a moment, too short to count as a sleep, and SteamVR then moves the room to
    // match. The user resetting the floor or the room also moves it, but the headset itself doesn't jump then.
    std::optional<Correction> undoJump(const Snapshot& now);
    void giveUp();
    [[nodiscard]] std::optional<Correction> updateChecks(const Snapshot& now);
    // A room map that the headset hasn't used before comes turned by any angle. How the trackers sit on the body can't
    // tell by how much, as the head turns on the neck. A few steps can: the head and the trackers cross the room
    // together, and the two paths only fit one way round. That works however the trackers are worn or carried.
    std::optional<Correction> turnFromWalk(const Snapshot& now);
    // The controllers are where the headset sees them, and the trackers are where the base stations see them. While they
    // touch, both are in the same spot, so what's between them is how far the trackers are off. That needs no pose and
    // nothing learned about the body, other than which trackers are the waist and the feet. With one controller on either
    // side of the waist, their size cancels out. On the feet they go on top, as that's easier to reach and to hold, and
    // there the size is known.
    std::optional<Correction> touch(const Snapshot& now);
    void findTouchable();
    void startRefining(const Snapshot& now, const Eigen::Vector3d& pivot);

    State m_state = State::Learning;
    Event m_event = Event::None;

    Model m_model;
    std::deque<std::pair<double, Model>> m_olderModels; // the last minute before a sleep is the headset being taken off
    double m_lastLearnTime = NAN;
    double m_uprightHeight = 0.0;
    int m_standingSamples = 0; // after learning from sitting
    double m_lastFloor = NAN; // while the headset is tracking
    double m_floorMoved = 0.0; // over the sleep. changes at other times are the user setting their height

    std::vector<Eigen::Vector3d> m_room; // the one the calibration belongs to
    uint64_t m_roomMap = 0;
    bool m_startingUp = false;
    bool m_gaveUp = false;
    std::optional<Correction> m_roomMove; // seen since m_roomMoveSince
    double m_roomMoveSince = NAN;
    std::optional<Correction> m_moveBeforeRecenter; // what it had settled on when the standing zero moved at m_recenteredAt
    double m_recenteredAt = NAN;
    std::vector<Eigen::Vector3d> m_roomIfStale; // m_room as it was before it followed a recenter
    double m_staleCloser = 0.0; // by how much that one puts the trackers nearer to the body, summed up
    int m_staleSamples = 0;
    int m_roomAgrees = 0;
    int m_roomDisagrees = 0;
    double m_roomUnknownSince = NAN; // only the boundary could tell, but it isn't the one from before

    std::optional<std::pair<double, Eigen::Vector3d>> m_lastHead; // when and where it last tracked
    double m_headJumpedAt = NAN;
    std::optional<Pose> m_standing;
    std::optional<Pose> m_standingBefore; // it moved, and it isn't clear yet why
    double m_standingMovedAt = NAN;

    double m_headLostSince = NAN;
    double m_headBackSince = NAN;
    std::deque<Snapshot> m_recent; // leftHand and rightHand are the ones making the pose
    bool m_recentHandsAreOff = false;
    Fit m_fit;

    // the check after a walk-out
    std::vector<Heights> m_misses; // from the trackers to where they're usually worn
    std::optional<Eigen::Vector3d> m_firstLook; // how far off they were in the last look, if that was too far
    struct {
        Eigen::Vector3d inRoom = Eigen::Vector3d::Zero();
        Eigen::Vector3d fromBody = Eigen::Vector3d::Zero(); // turning with the torso
        Eigen::Quaterniond torso = Eigen::Quaterniond::Identity(); // in the first one
        int samples = 0;
    } m_looked; // sums of how far off they were, since before m_firstLook
    double m_lastMissTime = -INFINITY;
    int m_trackersSeen = 0;
    double m_trackersGoneSince = NAN;
    double m_poseUntil = NAN;
    bool m_poseUsesWorn = false; // nothing was learned yet when they came off
    bool m_armsDownNeeded = false;
    bool m_checkPending = false;
    bool m_followedRoom = false; // moved the trackers with the boundary since the last check
    bool m_heightChecked = false; // the verdict of this update compared the height too
    double m_checkSince = NAN;
    bool m_listenAfterWake = false;
    bool m_keepRoom = false; // the calibration still belongs to the old boundary
    std::optional<std::pair<double, Model>> m_modelBeforeLoss; // what it knew before the trackers were lost
    Worn m_worn;
    bool m_wornUnchecked = false; // it's from the last run, and nothing was compared with it yet
    bool m_wornChanged = false;
    double m_lastWornTime = NAN;

    // the turn from a few steps
    struct Step {
        double time = 0.0;
        Eigen::Vector3d head = Eigen::Vector3d::Zero();
        std::optional<double> yaw; // which way the head faces
        Eigen::Vector3d neck = Eigen::Vector3d::Zero();
        std::map<std::string, Eigen::Vector3d> trackers;
    };
    std::deque<Step> m_steps; // the last few seconds
    bool m_walkArmed = false; // listen from the next moment the head and the trackers are there
    double m_walkUntil = NAN;

    // touching them
    struct Touching {
        double time = 0.0;
        std::array<Eigen::Vector3d, 2> hands; // from the tracker. hardly changes while they touch, however far it's off
        std::array<Eigen::Vector3d, 2> inRoom;
        Touch touch;
    };
    std::deque<Touching> m_touching;
    std::string m_waist; // serials, empty if unknown
    std::array<std::string, 2> m_feet;
    std::optional<Eigen::Vector3d> m_touchedApart; // from one hand to the other in the last touch, until they let go
    Touch m_lastTouch;

    // refining, relative to the calibration right after the T-pose. turns happen around the pivot
    double m_refineStart = NAN;
    double m_lastFitTime = NAN;
    double m_lastStepTime = NAN;
    double m_lastSolveTime = NAN;
    Eigen::Vector3d m_pivot = Eigen::Vector3d::Zero();
    double m_turn = 0.0, m_targetTurn = 0.0;
    Eigen::Vector3d m_move = Eigen::Vector3d::Zero(), m_targetMove = Eigen::Vector3d::Zero();
};

}
