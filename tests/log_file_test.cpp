#include "log.h"
#include "util.h"

#include <quill/Backend.h>

#include <chrono>
#include <cstdio>
#include <string>

static int g_failed = 0;
#define CHECK(x)                                          \
    do {                                                  \
        if (!(x)) {                                       \
            printf("FAILED line %d: %s\n", __LINE__, #x); \
            g_failed++;                                   \
        }                                                 \
    } while (0)

namespace fs = std::filesystem;

int main()
{
    // the log folder is in the user's folder, and a Windows user name can have an umlaut, Japanese, or a snowman
    // that no Windows code page has
    const std::string name = "spacecal logs \xC3\xBC \xE6\x97\xA5\xE6\x9C\xAC \xE2\x98\x83";
    std::error_code ec;
    const fs::path dir = fs::temp_directory_path(ec) / util::fromUtf8(name + " " + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(dir, ec);
    CHECK(!ec);
    if (ec) {
        printf("no temp folder to test in\n");
        return 1;
    }

    // what's in a log folder: old and new logs of the app and of the driver, the installer's log, and a folder
    const fs::path oldLog = dir / "log_overlay_2020_01_02_03_04_05.log";
    const fs::path oldDriverLog = dir / "log_driver_2020_01_02_03_04_05.log";
    const fs::path futureLog = dir / "log_overlay_2100_01_02_03_04_05.log";
    const fs::path oddLog = dir / "log_overlay_not_a_date_at_all_.log";
    const fs::path installLog = dir / "install.log";
    const fs::path folder = dir / "log_overlay_2020_01_02_03_04_06.log";
    for (const fs::path& file : { oldLog, oldDriverLog, futureLog, oddLog, installLog })
        CHECK(util::replaceFile(file, "old"));
    fs::create_directories(folder, ec);
    CHECK(util::replaceFile(dir / "log_overlay_latest.log", "from last time"));

    logging::InitIn(dir, true);
    CHECK(logging::s_logger != nullptr && logging::s_loggerOpenVr != nullptr && logging::s_loggerBluetooth != nullptr);
    if (!logging::s_logger || !logging::s_loggerOpenVr)
        return 1;

    // only the app's own logs from more than a month ago are gone
    CHECK(!fs::exists(oldLog, ec));
    CHECK(fs::exists(oldDriverLog, ec));
    CHECK(fs::exists(futureLog, ec));
    CHECK(fs::exists(oddLog, ec));
    CHECK(fs::exists(installLog, ec));
    CHECK(fs::is_directory(folder, ec));

    LOG_INFO("first line {}", 42);
    LOG_OPENVR_WARN("second line {}", "x");
    LOG_ERROR("third line");
    logging::s_logger->flush_log();
    logging::s_loggerOpenVr->flush_log();
    quill::Backend::stop();

    // both files hold every line, from every logger, and the one from last time started over
    int logs = 0;
    for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
        const std::string fileName = util::toUtf8(it->path().filename());
        if (it->path() == futureLog || it->path() == oddLog || it->path() == oldDriverLog || it->path() == installLog || it->path() == folder)
            continue;
        logs++;
        CHECK(fileName.rfind("log_overlay_", 0) == 0);
        const std::string text = util::readFile(it->path()).value_or("");
        CHECK(text.find("first line 42") != std::string::npos);
        CHECK(text.find("second line x") != std::string::npos);
        CHECK(text.find("third line") != std::string::npos);
        CHECK(text.find("from last time") == std::string::npos);
        CHECK(!text.empty() && text.back() == '\n');
    }
    CHECK(logs == 2);

    // the two logs are still open, so on Windows they stay behind in the temp folder
    fs::remove_all(dir, ec);
    printf("%d failed\n", g_failed);
    return g_failed == 0 ? 0 : 1;
}
