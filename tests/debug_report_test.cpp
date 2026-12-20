#include "debug_report.h"

#include <cstdio>
#include <fstream>
#include <iterator>

namespace fs = std::filesystem;
using namespace spacecal::debug_report;

static int failures = 0;
static void check(bool ok, const char* what)
{
    std::printf("%s: %s\n", ok ? "ok" : "FAIL", what);
    failures += !ok;
}
static void put(const fs::path& p, const std::string& text)
{
    fs::create_directories(p.parent_path());
    std::ofstream(p, std::ios::binary) << text;
}
static std::string get(const fs::path& p)
{
    std::ifstream in(p, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(in), {});
}

int main()
{
    const fs::path root = fs::temp_directory_path() / "spacecal-debug-report-test";
    fs::remove_all(root);
    const std::string home = "C:\\Users\\some.one";

    check(withoutHome("a C:\\Users\\some.one\\x C:/Users/some.one/y C:\\\\Users\\\\some.one\\\\z", home) == "a <home>\\x <home>/y <home>\\\\z", "leaves out the user's name, however the path is written");
    check(withoutHome("/a/b", "/") == "/a/b" && withoutHome("ab", "") == "ab", "an odd home folder changes nothing");

    Sources s { root / "in", root / "in" / "logs", "about " + home, home };
    check(collect(s, root / "empty") && get(root / "empty" / "about.txt") == "about <home>", "works without any files");

    put(s.configDir / "config.json", "{\"path\": \"C:\\\\Users\\\\some.one\\\\a\"}");
    put(s.configDir / "config.json.bak", "old");
    for (int i = 1; i <= 5; i++)
        put(s.logsDir / ("log_overlay_2026_01_0" + std::to_string(i) + "_00_00_00.log"), "log " + home);
    put(s.logsDir / "log_overlay_latest.log", "copy");
    put(s.logsDir / "install.log", "installed in " + home);
    std::string rows;
    for (int i = 100; i < 200; i++)
        rows += std::to_string(i) + ",1\n"; // 600 bytes
    for (int i = 1; i <= 4; i++) {
        put(s.logsDir / "reentry" / ("2026-01-0" + std::to_string(i)) / "poses.csv", "t,dev\n" + rows);
        put(s.logsDir / "reentry" / ("2026-01-0" + std::to_string(i)) / "events.csv", "e");
    }
    const fs::path out = root / "out";
    check(collect(s, out, 906), "collects everything");
    check(get(out / "config.json") == "{\"path\": \"<home>\\\\a\"}" && !fs::exists(out / "config.json.bak"), "has the settings, without the name");
    check(!fs::exists(out / "logs" / "log_overlay_2026_01_02_00_00_00.log") && !fs::exists(out / "logs" / "log_overlay_latest.log") && get(out / "logs" / "log_overlay_2026_01_05_00_00_00.log") == "log <home>", "has the three newest logs");
    check(get(out / "logs" / "install.log") == "installed in <home>", "has the installer's log, without the name");
    check(get(out / "recordings" / "2026-01-04" / "poses.csv") == "t,dev\n" + rows, "has the newest recording in full");
    const std::string part = get(out / "recordings" / "2026-01-03" / "poses.csv");
    check(part.starts_with("t,dev\n1") && part.ends_with("199,1\n") && part.size() < 320 && part.size() > 280, "has the end of the one before, with its header and whole lines");
    check(!fs::exists(out / "recordings" / "2026-01-02" / "poses.csv") && fs::exists(out / "recordings" / "2026-01-02" / "events.csv") && !fs::exists(out / "recordings" / "2026-01-01"), "and only the events of the one before that");

    fs::remove_all(root);
    std::printf("%d failed\n", failures);
    return failures != 0;
}