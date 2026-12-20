#include "recording_cleanup.h"

#include <cstdio>
#include <fstream>

namespace fs = std::filesystem;
using namespace spacecal::reentry;

static int failures = 0;
static void check(bool ok, const char* what)
{
    std::printf("%s: %s\n", ok ? "ok" : "FAIL", what);
    failures += !ok;
}

int main()
{
    const fs::path root = fs::temp_directory_path() / "spacecal-cleanup-test";
    fs::remove_all(root);
    const auto put = [&](const std::string& name, const size_t bytes) {
        fs::create_directories(root / name);
        std::ofstream(root / name / "poses.csv", std::ios::binary) << std::string(bytes, 'x');
        std::ofstream(root / name / "events.csv") << "e";
    };
    const auto names = [&](const std::string& current, const std::string& keepBefore) {
        std::string all;
        for (const auto& dir : findOldRecordings(root, current, keepBefore, 100, 1000))
            all += dir.filename().string().substr(8, 2) + " ";
        return all;
    };
    const std::string now = "2026-01-09_10-00-00";

    check(names(now, "").empty(), "nothing to do without any recordings");
    put("2026-01-01_10-00-00", 500);
    put("2026-01-02_10-00-00", 500);
    put("2026-01-03_10-00-00", 500);
    fs::create_directories(root / "my notes");
    fs::create_directories(root / "2026-01-01_copy");
    check(names(now, "") == "02 01 ", "keeps the previous session, and folders that aren't recordings");
    check(names(now, "2026-01-02_00-00-00") == "02 ", "leaves alone what was there before");
    put("2026-01-04_10-00-00", 10);
    put(now, 0);
    check(names(now, "") == "02 01 ", "a very short one doesn't push out a real session");
    put("2026-01-05_10-00-00", 2000);
    check(names(now, "") == "05 04 03 02 01 ", "doesn't keep a huge one");

    check(findRecordingsBefore(root, "2026-01-05_00-00-00", "2026-01-02_00-00-00").size() == 3, "turned off: finds all of them, except later ones and what was there before");

    check(findRecordingsBeyond(root, now, "", 10).empty() && findRecordingsBeyond(root, now, "", 6).empty(), "at most ten: nothing to do below that");
    const auto beyond = findRecordingsBeyond(root, now, "", 4);
    check(beyond.size() == 2 && beyond[0].filename() == "2026-01-02_10-00-00" && beyond[1].filename() == "2026-01-01_10-00-00", "at most four: the oldest go, the new one counts");
    check(findRecordingsBeyond(root, now, "2026-01-02_00-00-00", 4).size() == 1, "at most four: leaves alone what was there before");

    std::ofstream(root / "2026-01-01_10-00-00" / "mine.txt") << "x";
    for (const auto& dir : findOldRecordings(root, now, "2026-01-01_00-00-00", 100, 1000))
        deleteRecording(dir);
    check(!fs::exists(root / "2026-01-02_10-00-00") && fs::exists(root / now / "events.csv"), "deletes them, but not the new one");
    check(fs::exists(root / "2026-01-01_10-00-00" / "mine.txt") && !fs::exists(root / "2026-01-01_10-00-00" / "poses.csv"), "keeps files it didn't make");
    check(fs::exists(root / "my notes") && fs::exists(root / "2026-01-01_copy"), "keeps other folders");

    fs::remove_all(root);
    std::printf("%d failed\n", failures);
    return failures != 0;
}