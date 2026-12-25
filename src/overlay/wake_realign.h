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
#include <map>
#include <optional>
#include <string>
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
    std::vector<Eigen::Vector3d> room; // corners of the room boundary, empty if there is none
};

// p' = turn about the vertical * p + shift
struct Correction {
    double turn = 0.0; // radians
    Eigen::Vector3d shift = Eigen::Vector3d::Zero();

    [[nodiscard]] Eigen::Quaterniond rotation() const { return Eigen::Quaterniond(Eigen::AngleAxisd(turn, Eigen::Vector3d::UnitY())); }
    [[nodiscard]] Eigen::Vector3d apply(const Eigen::Vector3d& p) const { return rotation() * p + shift; }
    [[nodiscard]] Correction inverse() const { return { -turn, -(rotation().conjugate() * shift) }; }
    [[nodiscard]] Correction after(const Correction& first) const { return { turn + first.turn, rotation() * first.shift + shift }; }
};

// SteamVR can report a boundary whose corners are all in one spot, which says nothing about the room
[[nodiscard]] bool hasSize(const std::vector<Eigen::Vector3d>& room);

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
    PoseRealigned, // moved them with a T-pose after a walk-out
    PoseNotNeeded, // checked with a T-pose after a walk-out, the trackers are fine
};

class Realigner {
public:
    // what it may fix. what's off is left alone
    struct Options {
        bool afterSleep = true;
        bool afterRestart = true;
        bool tPose = true; // when the room boundary can't tell
        bool tPoseAnyTime = false; // for a while after a walk-out or a sleep
    };
    Options options;

    // the calibration was replaced: forget everything but the options
    void reset();
    // The app just started with a calibration from an earlier run, made with this room boundary. The headset may have
    // loaded its room map differently since, so treat it like a sleep. There's no T-pose fallback for this one, as the
    // trackers may be worn differently by now.
    void startFrom(std::vector<Eigen::Vector3d> room);
    // the headset went to sleep, or stopped tracking
    void onSleep();
    // the headset was put back on, whether or not it slept
    void onHeadsetPutOn() { m_listenAfterWake = true; }

    // Returns a correction to put on top of the current calibration, if it should change now
    std::optional<Correction> update(const Snapshot& now);

    [[nodiscard]] State state() const { return m_state; }
    [[nodiscard]] bool isStartingUp() const { return m_startingUp; }
    // the boundary that goes with the current calibration, to pass to startFrom next time
    [[nodiscard]] const std::vector<Eigen::Vector3d>& room() const { return m_room; }
    [[nodiscard]] bool hasLearnedEnough() const;
    // the headset stopped tracking, or the trackers may be off: the room boundary matters right now
    [[nodiscard]] bool needsRoom() const { return m_state == State::Asleep || m_state == State::WaitingForPose || !std::isnan(m_headLostSince); }
    // the last sleep or restart ended with CannotTell
    [[nodiscard]] bool gaveUp() const { return m_gaveUp; }
    // what happened in the last update
    [[nodiscard]] Event lastEvent() const { return m_event; }
    [[nodiscard]] double wantedUpdateInterval() const;

private:
    struct TrackerModel {
        double samples = 0.0;
        Eigen::Vector3d offset = Eigen::Vector3d::Zero(); // from the head, in the frame the head faces
        double varHorizontal = 0.0;
        double varVertical = 0.0;
        double yawCos = 0.0; // which way it faces compared with the head
        double yawSin = 0.0;
    };
    using Model = std::map<std::string, TrackerModel>;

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

    void learn(const Snapshot& now);
    // handsAreOff: the hands are in the trackers' space, so where they are relative to the head says little
    [[nodiscard]] bool isTPose(const Snapshot& s, bool handsAreOff) const;
    [[nodiscard]] bool isHeldStill(double seconds) const;
    void addToFit(Fit& fit, const Snapshot& now, double bodyYaw, const Correction& base, const Correction& guess) const;
    [[nodiscard]] std::optional<Correction> solve(const Fit& fit) const;
    [[nodiscard]] std::optional<Correction> solveTPose() const;
    [[nodiscard]] Eigen::Vector3d trackerCenter(const Snapshot& now) const;
    std::optional<Correction> refine(const Snapshot& now);
    // how the room moved over the sleep, if the boundary is still the same shape
    [[nodiscard]] std::optional<Correction> compareRooms(const std::vector<Eigen::Vector3d>& now) const;
    // whether the trackers would be about where this person wears them. nothing if it can't tell right now
    [[nodiscard]] std::optional<bool> looksWorn(const Snapshot& now, const Correction& c) const;
    std::optional<Correction> updateRoom(const Snapshot& now);
    // a T-pose shortly after a walk-out or a sleep, while the calibration is trusted
    std::optional<Correction> anyTimePose(const Snapshot& now);
    [[nodiscard]] std::optional<Snapshot> poseFrom(const Snapshot& now, bool& handsAreOff) const;
    [[nodiscard]] std::optional<Eigen::Vector3d> anyTimeShift(const Model& model) const;
    void giveUp();
    void startRefining(const Snapshot& now, const Eigen::Vector3d& pivot);

    State m_state = State::Learning;
    Event m_event = Event::None;

    Model m_model;
    std::deque<std::pair<double, Model>> m_olderModels; // the last minute before a sleep is the headset being taken off
    double m_lastLearnTime = NAN;
    double m_uprightHeight = 0.0;
    double m_lastFloor = NAN; // while the headset is tracking
    double m_floorMoved = 0.0; // over the sleep. changes at other times are the user setting their height

    std::vector<Eigen::Vector3d> m_room; // the one the calibration belongs to
    bool m_startingUp = false;
    bool m_gaveUp = false;
    std::optional<Correction> m_roomMove; // seen since m_roomMoveSince
    double m_roomMoveSince = NAN;
    int m_roomAgrees = 0;
    int m_roomDisagrees = 0;
    double m_roomUnknownSince = NAN; // only the boundary could tell, but it isn't the one from before

    double m_headLostSince = NAN;
    double m_headBackSince = NAN;
    std::deque<Snapshot> m_recent; // leftHand and rightHand are the ones making the pose
    bool m_recentHandsAreOff = false;
    Fit m_fit;

    // the T-pose after a walk-out
    double m_lastGlance = NAN;
    bool m_watching = false; // the arms are out
    bool m_armsDownNeeded = false; // one try per pose
    int m_trackersSeen = 0;
    double m_trackersGoneSince = NAN;
    double m_listenUntil = NAN;
    bool m_listenAfterWake = false;
    bool m_keepRoom = false; // the calibration still belongs to the old boundary
    std::optional<std::pair<double, Model>> m_modelBeforeLoss; // what it knew before the trackers were lost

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
