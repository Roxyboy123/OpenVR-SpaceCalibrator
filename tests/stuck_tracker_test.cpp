// Tests for src/common/stuck_tracker.h: a waist and two foot trackers, walking out of the base stations' view and back.
#include "stuck_tracker.h"

#include <cmath>
#include <cstdio>
#include <vector>

using namespace spacecal::stuck_tracker;

static int failures = 0;
#define CHECK(cond)                                                    \
    do {                                                               \
        if (!(cond)) {                                                 \
            std::printf("FAILED line %d: %s\n", __LINE__, #cond);      \
            failures++;                                                \
        }                                                              \
    } while (0)

struct Person {
    Watcher watcher;
    double time = 0.0;
    double interval = 0.5;
    std::map<std::string, double> heights = { { "waist", 0.95 }, { "left", 0.09 }, { "right", 0.1 } };
    std::vector<std::string> restarts;
    int fixed = 0;
    int gaveUp = 0;
    double lastRestart = NAN;

    void run(double seconds)
    {
        for (const double end = time + seconds; time < end - 1e-9; time += interval) {
            Snapshot s;
            s.time = time;
            s.heights = heights;
            switch (watcher.update(s)) {
            case Event::Restart:
                restarts.push_back(watcher.serial());
                lastRestart = time;
                break;
            case Event::Fixed:
                fixed++;
                break;
            case Event::GaveUp:
                gaveUp++;
                break;
            default:
                break;
            }
        }
    }

    // everything is out of sight for a while, and then comes back at these heights
    void walkOut(double seconds, const std::map<std::string, double>& after)
    {
        heights.clear();
        run(seconds);
        heights = after;
    }

    // what restarting it does: gone for 12 seconds, then back at this height
    void restarted(const std::string& serial, double height)
    {
        heights.erase(serial);
        run(12);
        heights[serial] = height;
    }
};

static const std::map<std::string, double> k_FINE = { { "waist", 0.95 }, { "left", 0.09 }, { "right", 0.1 } };
static const std::map<std::string, double> k_LEFT_WRONG = { { "waist", 0.95 }, { "left", -1.55 }, { "right", 0.1 } };

int main()
{
    // one comes back wrong, and is right after a restart
    for (double interval : { 0.05, 0.5, 1.0 }) {
        Person p;
        p.interval = interval;
        p.run(60);
        p.walkOut(20, k_LEFT_WRONG);
        const double back = p.time;
        p.run(9);
        CHECK(p.restarts.empty());
        p.run(3);
        CHECK(p.restarts == std::vector<std::string> { "left" });
        CHECK(p.lastRestart - back >= 10.0 - 1e-6 && p.lastRestart - back <= 10.0 + interval);
        p.restarted("left", 0.09);
        p.run(300);
        CHECK(p.restarts.size() == 1 && p.fixed == 1 && p.gaveUp == 0);
        // and it's ready for the next time
        p.walkOut(20, k_LEFT_WRONG);
        p.run(12);
        CHECK(p.restarts.size() == 2);
    }

    // the others were fine, or never away
    {
        Person p;
        p.run(60);
        p.walkOut(20, k_FINE);
        p.run(300);
        CHECK(p.restarts.empty() && p.fixed == 0);
        p.heights["left"] = -1.55; // long after coming back
        p.run(300);
        CHECK(p.restarts.empty());
    }
    {
        Person p;
        p.heights = k_LEFT_WRONG; // wrong from the start, but never lost
        p.run(300);
        CHECK(p.restarts.empty());
    }
    {
        Person p;
        p.run(60);
        p.walkOut(2, k_LEFT_WRONG); // too short to forget where it was
        p.run(300);
        CHECK(p.restarts.empty());
    }

    // everything is low: the room moved, that's not for this
    {
        Person p;
        p.run(60);
        p.walkOut(20, { { "waist", -0.7 }, { "left", -1.55 }, { "right", -1.5 } });
        p.run(300);
        CHECK(p.restarts.empty());
        p.heights = { { "waist", 0.55 }, { "left", -0.07 }, { "right", -0.03 } }; // both feet, one just over the limit
        p.run(300);
        CHECK(p.restarts.empty());
    }

    // everything is low, but the other foot blinks out, or is lifted, right when the 10 seconds are over
    for (bool lifted : { false, true }) {
        const std::map<std::string, double> low = { { "waist", 0.75 }, { "left", -0.12 }, { "right", -0.04 } };
        Person p;
        p.run(60);
        p.walkOut(20, low);
        for (int i = 0; i < 20; i++) {
            p.run(8);
            if (lifted)
                p.heights["right"] = 0.09;
            else
                p.heights.erase("right");
            p.run(4);
            p.heights = low;
        }
        CHECK(p.restarts.empty());
    }

    // the other foot was low only for a moment, so it just takes longer
    {
        Person p;
        p.run(60);
        p.walkOut(20, k_LEFT_WRONG);
        p.run(5);
        p.heights["right"] = -0.04;
        p.run(1);
        p.heights["right"] = 0.1;
        p.run(9);
        CHECK(p.restarts.empty());
        p.run(3);
        CHECK(p.restarts == std::vector<std::string> { "left" });
    }

    // the others are still off, or come back later
    {
        Person p;
        p.run(60);
        p.walkOut(20, { { "left", -1.55 } });
        p.run(8);
        CHECK(p.restarts.empty());
        p.run(3);
        CHECK(p.restarts == std::vector<std::string> { "left" });
        p.restarted("left", 0.09);
        p.heights = k_FINE;
        p.run(300);
        CHECK(p.restarts.size() == 1 && p.fixed == 1);
    }

    // lying on the floor, or a bit low
    for (double height : { 0.03, -0.02, -0.045 }) {
        Person p;
        p.run(60);
        p.walkOut(20, { { "waist", 0.95 }, { "left", height }, { "right", 0.1 } });
        p.run(300);
        CHECK(p.restarts.empty());
    }

    // about 2 inches is enough
    {
        Person p;
        p.run(60);
        p.walkOut(20, { { "waist", 0.95 }, { "left", -0.06 }, { "right", 0.1 } });
        p.run(12);
        CHECK(p.restarts.size() == 1);
    }

    // short dips below the floor, and one that fixes itself
    {
        Person p;
        p.run(60);
        p.walkOut(20, k_FINE);
        for (int i = 0; i < 6; i++) {
            p.heights["left"] = -0.6;
            p.run(6);
            p.heights["left"] = 0.09;
            p.run(3);
        }
        p.run(60);
        CHECK(p.restarts.empty());
    }

    // flickers while it's being checked: short gaps don't matter, longer ones start over
    {
        Person p;
        p.run(60);
        p.walkOut(20, k_LEFT_WRONG);
        for (int i = 0; i < 3; i++) {
            p.run(3);
            p.heights.erase("left");
            p.run(0.5);
            p.heights["left"] = -1.55;
        }
        p.run(1);
        CHECK(p.restarts.size() == 1);
    }
    {
        Person p;
        p.run(60);
        p.walkOut(20, k_LEFT_WRONG);
        for (int i = 0; i < 6; i++) {
            p.run(7);
            p.heights.erase("left");
            p.run(2);
            p.heights["left"] = -1.55;
        }
        CHECK(p.restarts.empty());
        p.run(11);
        CHECK(p.restarts.size() == 1);
    }

    // still wrong after two tries: stops, also after the next walk-outs, until it was fine again
    {
        Person p;
        p.run(60);
        p.walkOut(20, k_LEFT_WRONG);
        p.run(11);
        p.restarted("left", -1.2);
        p.run(9);
        CHECK(p.restarts.size() == 1);
        p.run(15);
        CHECK(p.restarts.size() == 2);
        p.restarted("left", -1.2);
        p.run(300);
        CHECK(p.restarts.size() == 2 && p.gaveUp == 1 && p.fixed == 0);
        p.walkOut(20, k_LEFT_WRONG);
        p.run(300);
        CHECK(p.restarts.size() == 2 && p.gaveUp == 1);
        p.walkOut(20, k_FINE);
        p.run(90);
        CHECK(p.fixed == 1);
        p.walkOut(20, k_LEFT_WRONG);
        p.run(12);
        CHECK(p.restarts.size() == 3);
    }

    // the restart didn't do anything, so it never went away: no quick second one
    {
        Person p;
        p.run(60);
        p.walkOut(20, k_LEFT_WRONG);
        p.run(11);
        CHECK(p.restarts.size() == 1);
        p.run(28);
        CHECK(p.restarts.size() == 1);
        p.run(5);
        CHECK(p.restarts.size() == 2);
    }

    // the calibration changed in between
    {
        Person p;
        p.run(60);
        p.walkOut(20, k_LEFT_WRONG);
        p.run(8);
        p.watcher.onTrackersMoved();
        p.run(8);
        CHECK(p.restarts.empty());
        p.run(4);
        CHECK(p.restarts.size() == 1);
        p.watcher.reset();
        p.run(60);
        CHECK(p.restarts.size() == 1);
    }

    CHECK(isUsableReceiver("7744F462F3"));
    CHECK(isUsableReceiver("7744F462F3-LYM"));
    CHECK(!isUsableReceiver(""));
    CHECK(!isUsableReceiver("7744"));
    CHECK(!isUsableReceiver("7744F462F3 poweroff"));
    CHECK(!isUsableReceiver("7744F462F3\""));
    CHECK(!isUsableReceiver("7744F462F3/unpairall"));

    std::printf("%d failed\n", failures);
    return failures;
}