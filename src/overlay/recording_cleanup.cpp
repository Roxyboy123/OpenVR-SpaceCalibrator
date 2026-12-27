#include "recording_cleanup.h"

#include <algorithm>
#include <cctype>

namespace spacecal::reentry {

namespace fs = std::filesystem;

namespace {
    // 2026-01-31_23-59-59
    bool isRecordingName(const std::string& name)
    {
        const std::string pattern = "0000-00-00_00-00-00";
        return name.size() == pattern.size() && std::equal(name.begin(), name.end(), pattern.begin(), [](const char c, const char p) { return p == '0' ? std::isdigit((unsigned char)c) != 0 : c == p; });
    }

    uintmax_t posesSize(const fs::path& dir)
    {
        std::error_code ec;
        const uintmax_t size = fs::file_size(dir / "poses.csv", ec);
        return ec ? 0 : size;
    }
}

std::vector<fs::path> findRecordingsBefore(const fs::path& root, const std::string& before, const std::string& keepBefore)
{
    std::vector<fs::path> older; // newest first
    std::error_code ec;
    for (fs::directory_iterator it(root, ec), end; !ec && it != end; it.increment(ec)) {
        // not string(), which fails for a name with a character that isn't in the Windows code page
        const std::u8string u8name = it->path().filename().u8string();
        const std::string name(u8name.begin(), u8name.end());
        std::error_code typeError;
        if (isRecordingName(name) && name < before && name >= keepBefore && !it->is_symlink(typeError) && it->is_directory(typeError))
            older.push_back(it->path());
    }
    std::sort(older.rbegin(), older.rend());
    return older;
}

std::vector<fs::path> findOldRecordings(const fs::path& root, const std::string& current, const std::string& keepBefore, const uintmax_t shortBytes, const uintmax_t maxBytes)
{
    const std::vector<fs::path> older = findRecordingsBefore(root, current, keepBefore);

    // a restart after a minute shouldn't push out the session before it
    const auto previous = std::find_if(older.begin(), older.end(), [&](const auto& dir) { return posesSize(dir) >= shortBytes; });
    if (previous == older.end())
        return {};
    return { posesSize(*previous) > maxBytes ? previous : previous + 1, older.end() };
}

std::vector<fs::path> findRecordingsBeyond(const fs::path& root, const std::string& current, const std::string& keepBefore, const size_t maxRecordings)
{
    const std::vector<fs::path> older = findRecordingsBefore(root, current, keepBefore);
    if (older.size() < maxRecordings)
        return {};
    return { older.begin() + (maxRecordings > 0 ? maxRecordings - 1 : 0), older.end() };
}

void deleteRecording(const fs::path& dir)
{
    std::error_code ec;
    for (const char* name : { "poses.csv", "events.csv", "jumps.csv", "devices.csv", "boundary.csv", "session.txt" })
        fs::remove(dir / name, ec);
    fs::remove(dir, ec); // only works on an empty folder
}

}