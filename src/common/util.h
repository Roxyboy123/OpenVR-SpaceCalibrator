#pragma once

#include <bit>
#include <cstdio>
#include <filesystem>
#include <inttypes.h>
#include <optional>
#include <string>

namespace util {
void init();
// the same with the settings, logs and dumps in another folder, which is what the tests use
void initIn(const std::filesystem::path& configDirectory);

// The whole file, or nothing if it can't be read. Another program, such as a virus scanner or a backup, can have it
// open for a moment, so it tries for a second
std::optional<std::string> readFile(const std::filesystem::path& path);
// The old file stays in place until the new one is completely on the disk, so a crash can't leave half a file
bool replaceFile(const std::filesystem::path& path, const std::string& content);

// Windows keeps paths as UTF-16, and path.string() turns them into the PC's own code page, which fails (and ends the
// app) for a folder name with a character that isn't in it. So paths are never turned into text that way:
// - toUtf8 for logs, SteamVR, the window's text, images and JSON, which all want UTF-8
// - fromUtf8 for a path that was read from one of those
// - openFile instead of fopen
std::string toUtf8(const std::filesystem::path& path);
std::filesystem::path fromUtf8(const std::string& text);
FILE* openFile(const std::filesystem::path& path, const char* mode);

const std::filesystem::path& getSpaceCalibratorInstallDir();
const std::filesystem::path& getSpaceCalibratorLangsDir();
const std::filesystem::path& getSpaceCalibratorImagesDir();
const std::filesystem::path& getSpaceCalibratorConfigDir();

const std::filesystem::path& getSpaceCalibratorLogsDir();
const std::filesystem::path& getSpaceCalibratorDumpsDir();
const std::filesystem::path& getSpaceCalibratorConfigPath();
}

#ifndef _DEBUG
#define ASSERT(cond, msg)
#else
#include <assert.h>
#define ASSERT(cond, msg) assert(cond)
#endif

#define ARRAY_SIZE(x) (sizeof(x) / sizeof(x[0]))

// for base station comms
inline uint16_t make_be16(uint16_t value)
{
    if constexpr (std::endian::native == std::endian::big) {
        return value;
    } else {
        return (uint16_t)((value >> 8) | (value << 8));
    }
}
