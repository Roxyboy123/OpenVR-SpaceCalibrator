#pragma once

// Finds which two devices are being held together. Whatever way they're held, they turn at the same speed at the same
// time, so that's compared over the last few seconds. Pure logic, no SteamVR needed.

#include <Eigen/Geometry>

#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <vector>

namespace spacecal {

class DeviceMatcher {
public:
    struct Match {
        uint32_t reference;
        uint32_t target;
    };

    void reset() { m_frames.clear(); }
    // the rotation of every device that's tracking right now, in its own tracking space
    void add(double time, const std::map<uint32_t, Eigen::Quaterniond>& rotations);
    // nothing until there's enough to go by, or when it isn't clear
    [[nodiscard]] std::optional<Match> find(const std::vector<uint32_t>& references, const std::vector<uint32_t>& targets) const;

private:
    struct Frame {
        double time = 0.0;
        std::map<uint32_t, Eigen::Quaterniond> rotations;
    };
    std::deque<Frame> m_frames;
};

}
