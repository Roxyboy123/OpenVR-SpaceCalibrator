#pragma once

// Puts the settings, logs and latest recordings in one archive on the desktop, for someone to attach to a bug report.
// Nothing is uploaded.

#include <cstdint>
#include <filesystem>
#include <string>

namespace spacecal::debug_report {

struct Sources {
    std::filesystem::path configDir;
    std::filesystem::path logsDir;
    std::string about; // version, devices and so on
    std::string home; // the user's home folder, which has their name in it. left out of the report
};

// the archive ends up around a fifth of this
constexpr uintmax_t k_MAX_POSE_BYTES = 40ull * 1024 * 1024;
constexpr uintmax_t k_MAX_LOG_BYTES = 3ull * 1024 * 1024;

// copies everything that belongs in a report to a folder. no SteamVR needed
bool collect(const Sources& sources, const std::filesystem::path& out, uintmax_t maxPoseBytes = k_MAX_POSE_BYTES);
std::string withoutHome(std::string text, const std::string& home);

enum class Status : uint8_t {
    Idle,
    Working,
    Done,
    Failed,
};

void start(); // does the work on another thread
Status status();
std::filesystem::path result(); // the archive, once done

}