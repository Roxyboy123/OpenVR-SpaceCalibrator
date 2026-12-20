#include "device_match.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace spacecal {

namespace {
    constexpr double k_INTERVAL_SEC = 0.095; // long enough that tracking noise and latency matter little
    constexpr double k_WINDOW_SEC = 5.0;
    constexpr double k_MIN_TRACKED = 0.6; // of the window, trackers drop out when they're covered
    constexpr double k_MIN_TURN_SPEED = 0.35; // rad/s on average
    constexpr double k_MAX_DIFFERENCE = 0.25; // of their speeds, relative to how fast they turn
    constexpr double k_CLEAR_DIFFERENCE = 0.15; // anything under this is held along too, so either will do
    constexpr double k_NEXT_BEST_RATIO = 1.5;
}

void DeviceMatcher::add(const double time, const std::map<uint32_t, Eigen::Quaterniond>& rotations)
{
    if (!m_frames.empty() && time - m_frames.back().time < k_INTERVAL_SEC)
        return;
    m_frames.push_back({ time, rotations });
    while (m_frames.size() > 2 && time - m_frames[1].time >= k_WINDOW_SEC)
        m_frames.pop_front();
}

std::optional<DeviceMatcher::Match> DeviceMatcher::find(const std::vector<uint32_t>& references, const std::vector<uint32_t>& targets) const
{
    if (m_frames.size() < 10 || m_frames.back().time - m_frames.front().time < k_WINDOW_SEC)
        return std::nullopt;

    std::map<uint32_t, std::vector<double>> speeds; // NAN where it wasn't tracking
    const auto speedsOf = [&](const uint32_t id) -> const std::vector<double>& {
        auto& result = speeds[id];
        for (size_t i = 1; result.size() + 1 < m_frames.size(); i++) {
            const auto a = m_frames[i - 1].rotations.find(id), b = m_frames[i].rotations.find(id);
            const bool tracked = a != m_frames[i - 1].rotations.end() && b != m_frames[i].rotations.end();
            result.push_back(tracked ? a->second.angularDistance(b->second) / (m_frames[i].time - m_frames[i - 1].time) : std::numeric_limits<double>::quiet_NaN());
        }
        return result;
    };

    std::optional<Match> best;
    double bestDifference = std::numeric_limits<double>::infinity(), nextDifference = bestDifference;
    for (const uint32_t reference : references) {
        for (const uint32_t target : targets) {
            const auto& a = speedsOf(reference);
            const auto& b = speedsOf(target);
            double difference = 0.0, total = 0.0;
            size_t count = 0;
            for (size_t i = 0; i < a.size(); i++) {
                if (std::isnan(a[i]) || std::isnan(b[i]))
                    continue;
                difference += std::abs(a[i] - b[i]);
                total += 0.5 * (a[i] + b[i]);
                count++;
            }
            if (count < k_MIN_TRACKED * a.size() || total < k_MIN_TURN_SPEED * count)
                continue;
            difference /= total;
            if (difference < bestDifference) {
                nextDifference = bestDifference;
                bestDifference = difference;
                best = Match { reference, target };
            } else {
                nextDifference = std::min(nextDifference, difference);
            }
        }
    }
    if (!best || bestDifference > k_MAX_DIFFERENCE)
        return std::nullopt;
    if (nextDifference < k_NEXT_BEST_RATIO * bestDifference && nextDifference > k_CLEAR_DIFFERENCE)
        return std::nullopt;
    return best;
}

}
