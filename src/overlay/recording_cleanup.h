#pragma once

// Keeps the recordings from filling up the disk.

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace spacecal::reentry {

constexpr uintmax_t k_SHORT_RECORDING_BYTES = 5ull * 1024 * 1024; // a few minutes. doesn't count as a session
constexpr uintmax_t k_MAX_PREVIOUS_BYTES = 1024ull * 1024 * 1024; // the previous session isn't kept if it's larger

// Which recordings can go when a new one starts: everything older than the previous session. Recordings have the time
// as their name, and any from before keepBefore are left alone
std::vector<std::filesystem::path> findOldRecordings(const std::filesystem::path& root, const std::string& current, const std::string& keepBefore,
    uintmax_t shortBytes = k_SHORT_RECORDING_BYTES, uintmax_t maxBytes = k_MAX_PREVIOUS_BYTES);

// Which recordings can go when only so many are kept, counting the current one. The newest stay
std::vector<std::filesystem::path> findRecordingsBeyond(const std::filesystem::path& root, const std::string& current, const std::string& keepBefore, size_t maxRecordings);

// Every recording from before a time, for when recording was turned off a while ago
std::vector<std::filesystem::path> findRecordingsBefore(const std::filesystem::path& root, const std::string& before, const std::string& keepBefore);

// removes the files the recorder made, and the folder if there's nothing else in it
void deleteRecording(const std::filesystem::path& dir);

}