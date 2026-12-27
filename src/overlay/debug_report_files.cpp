#include "debug_report.h"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <vector>

namespace spacecal::debug_report {

namespace fs = std::filesystem;

namespace {
    constexpr size_t k_MAX_LOGS = 3; // of each kind
    constexpr size_t k_MAX_RECORDINGS = 3;

    void replaceAll(std::string& text, const std::string& from, const std::string& to)
    {
        for (size_t at = text.find(from); at != std::string::npos; at = text.find(from, at + to.size()))
            text.replace(at, from.size(), to);
    }

    std::string replaced(std::string text, const std::string& from, const std::string& to)
    {
        replaceAll(text, from, to);
        return text;
    }

    // the last part of a text file, starting at a whole line
    std::string readEnd(const fs::path& path, const uintmax_t maxBytes)
    {
        std::ifstream in(path, std::ios::binary);
        std::error_code ec;
        const uintmax_t size = fs::file_size(path, ec);
        if (!in || ec)
            return {};
        std::string skipped;
        if (size > maxBytes) {
            in.seekg((std::streamoff)(size - maxBytes));
            std::getline(in, skipped);
        }
        return std::string(std::istreambuf_iterator<char>(in), {});
    }

    bool write(const fs::path& path, const std::string& text)
    {
        std::ofstream out(path, std::ios::binary);
        out << text;
        return (bool)out;
    }

    // newest first. the names have the time in them
    std::vector<fs::path> newest(const fs::path& dir, const std::string& start, const bool folders, const size_t count)
    {
        std::vector<fs::path> found;
        std::error_code ec;
        for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
            // not string(), which fails for a name with a character that isn't in the Windows code page
            const std::u8string u8name = it->path().filename().u8string();
            const std::string name(u8name.begin(), u8name.end());
            std::error_code typeError;
            // the "latest" log is a copy of the newest one
            if (name.starts_with(start) && name.find("latest") == std::string::npos && it->is_directory(typeError) == folders)
                found.push_back(it->path());
        }
        std::sort(found.rbegin(), found.rend());
        if (found.size() > count)
            found.resize(count);
        return found;
    }
}

std::string withoutHome(std::string text, const std::string& home)
{
    if (home.size() < 4) // "/" or nothing would match everywhere
        return text;
    for (const auto& form : { home, replaced(home, "\\", "\\\\"), replaced(home, "\\", "/") })
        replaceAll(text, form, "<home>");
    return text;
}

bool collect(const Sources& sources, const fs::path& out, const uintmax_t maxPoseBytes)
{
    std::error_code ec;
    fs::create_directories(out, ec);
    if (ec || !write(out / "about.txt", withoutHome(sources.about, sources.home)))
        return false;

    const auto copy = [&](const fs::path& from, const fs::path& to, const uintmax_t maxBytes) {
        std::error_code missing;
        return !fs::is_regular_file(from, missing) || write(to, withoutHome(readEnd(from, maxBytes), sources.home));
    };

    bool ok = true;
    for (const char* name : { "config.json", "reentry_logger.ini" })
        ok &= copy(sources.configDir / name, out / name, k_MAX_LOG_BYTES);

    fs::create_directories(out / "logs", ec);
    for (const char* kind : { "log_overlay_", "log_driver_" }) {
        for (const auto& log : newest(sources.logsDir, kind, false, k_MAX_LOGS))
            ok &= copy(log, out / "logs" / log.filename(), k_MAX_LOG_BYTES);
    }
    // from INSTALL and UNDO, if they were used
    ok &= copy(sources.logsDir / "install.log", out / "logs" / "install.log", k_MAX_LOG_BYTES);

    uintmax_t left = maxPoseBytes;
    for (const auto& recording : newest(sources.logsDir / "reentry", "", true, k_MAX_RECORDINGS)) {
        const fs::path to = out / "recordings" / recording.filename();
        fs::create_directories(to, ec);
        // jumps.csv is only in older recordings
        for (const char* name : { "session.txt", "events.csv", "jumps.csv", "devices.csv", "boundary.csv" })
            ok &= copy(recording / name, to / name, k_MAX_LOG_BYTES);

        // by far the largest, so only the end of it if needed
        const fs::path poses = recording / "poses.csv";
        std::error_code sizeError;
        const uintmax_t size = fs::file_size(poses, sizeError);
        if (sizeError || left == 0)
            continue;
        std::string header;
        if (size > left) {
            std::ifstream in(poses, std::ios::binary);
            std::getline(in, header);
            header += "\n";
        }
        ok &= write(to / "poses.csv", header + readEnd(poses, left));
        left -= std::min(left, size);
    }
    return ok;
}

}