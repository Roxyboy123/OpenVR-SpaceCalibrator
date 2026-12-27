#pragma once

// Notices a tracker that came back in the wrong place after it was out of sight.
//
// SteamVR forgets where a tracker is after 2 seconds without seeing a base station, and works it out again once it
// does. When that happens while walking back in, it can get it wrong, and then it sticks with that: on 2026-12-25 a
// foot tracker stayed 5 feet under the floor for 2 minutes, until it was turned off and on. Making SteamVR work it
// out once more should fix it without that.
//
// A tracker needs that when all of this is true:
// - it was gone for a few seconds, and came back within the last minute (or has been low since then),
// - it has been clearly below the floor for 10 seconds without a break, where nothing can really be,
// - none of the others were below the floor in those 10 seconds. If more of them are, the room moved instead, and one
//   foot can look fine for a moment while it's lifted or out of sight. Others being off is fine.
// It gets two tries, and then no more until it was seen in a sensible place again.
//
// This can't notice a tracker that's wrong but above the floor.
//
// Pure logic: shared by the overlay and the unit tests, no SteamVR needed.

#include <algorithm>
#include <cmath>
#include <map>
#include <string>

namespace spacecal::stuck_tracker {

constexpr double k_GONE_SEC = 3.0; // out of sight for this long starts the check
constexpr double k_DROPOUT_SEC = 1.5; // a gap up to this long doesn't count as a break
constexpr double k_WINDOW_SEC = 60.0;
constexpr double k_LOW_METERS = -0.05; // compared with the floor. leaves room for a floor that's set an inch or two wrong
constexpr double k_OTHERS_LOW_METERS = -0.025; // feet are at different heights, so one can be over the limit before the other
constexpr double k_HOLD_SEC = 10.0; // for both low and fine
constexpr double k_RETRY_SEC = 30.0; // a restart takes about 12 seconds
constexpr int k_MAX_TRIES = 2;

struct Snapshot {
    double time = 0.0;
    std::map<std::string, double> heights; // above the floor, by serial, only the trackers that are tracking
};

enum class Event {
    None,
    Restart, // the tracker from serial() should be restarted
    Fixed, // it's in a sensible place again
    GaveUp, // still wrong after the last try
};

class Watcher {
public:
    void reset() { *this = Watcher(); }

    // the calibration changed, so how long a tracker was low until now says nothing
    void onTrackersMoved()
    {
        for (auto& [serial, t] : m_trackers)
            t.lowSince = t.fineSince = NAN;
    }

    Event update(const Snapshot& now)
    {
        for (const auto& [serial, height] : now.heights) {
            const auto [it, isNew] = m_trackers.try_emplace(serial);
            Tracker& t = it->second;
            const double gone = isNew ? 0.0 : now.time - t.lastSeen;
            t.lastSeen = now.time;
            if (height < k_OTHERS_LOW_METERS)
                t.lastUnder = now.time;
            if (gone > k_DROPOUT_SEC)
                t.lowSince = t.fineSince = NAN;
            if (gone >= k_GONE_SEC)
                t.checkUntil = now.time + k_WINDOW_SEC;
            if (std::isnan(t.checkUntil))
                continue;
            if (height < k_LOW_METERS) {
                t.fineSince = NAN;
                if (std::isnan(t.lowSince))
                    t.lowSince = now.time;
                continue;
            }
            t.lowSince = NAN;
            if (std::isnan(t.fineSince))
                t.fineSince = now.time;
            if (now.time - t.fineSince < k_HOLD_SEC)
                continue;
            const bool wasRestarted = t.tries > 0;
            t.tries = 0;
            t.gaveUp = false;
            if (now.time >= t.checkUntil)
                t.checkUntil = NAN;
            if (wasRestarted) {
                m_serial = serial;
                return Event::Fixed;
            }
        }

        for (const auto& [serial, height] : now.heights) {
            Tracker& t = m_trackers[serial];
            if (t.gaveUp || std::isnan(t.lowSince) || now.time - t.lowSince < k_HOLD_SEC || now.time - t.restartedAt < k_RETRY_SEC)
                continue;
            if (std::any_of(m_trackers.begin(), m_trackers.end(), [&](const auto& other) { return other.first != serial && now.time - other.second.lastUnder <= k_HOLD_SEC; }))
                continue;
            m_serial = serial;
            if (t.tries >= k_MAX_TRIES) {
                t.gaveUp = true;
                return Event::GaveUp;
            }
            t.tries++;
            t.restartedAt = now.time;
            t.lowSince = NAN;
            return Event::Restart;
        }
        return Event::None;
    }

    // the tracker the last event is about
    [[nodiscard]] const std::string& serial() const { return m_serial; }

private:
    struct Tracker {
        double lastSeen = NAN;
        double lastUnder = NAN; // when it was last low enough to say the room moved
        double checkUntil = NAN; // not a number while there's nothing to check
        double lowSince = NAN;
        double fineSince = NAN;
        double restartedAt = NAN;
        int tries = 0;
        bool gaveUp = false;
    };
    std::map<std::string, Tracker> m_trackers;
    std::string m_serial;
};

// The tool that restarts a tracker picks the receiver by a part of its serial number, so anything short or odd could
// match another one
[[nodiscard]] inline bool isUsableReceiver(const std::string& serial)
{
    return serial.size() >= 8 && std::all_of(serial.begin(), serial.end(), [](char c) { return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '-'; });
}

}