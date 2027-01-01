#include "configuration.h"
#include "log.h"
#include "platform.h"
#include "util.h"

#include <quill/Backend.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>

#if OS_WINDOWS
#include <share.h>
#else
#include <unistd.h>
#endif

static int g_failed = 0;
#define CHECK(x)                                          \
    do {                                                  \
        if (!(x)) {                                       \
            printf("FAILED line %d: %s\n", __LINE__, #x); \
            g_failed++;                                   \
        }                                                 \
    } while (0)

namespace fs = std::filesystem;
using spacecal::ConfigurationError;
using spacecal::ConfigurationManager;

static bool contains(const std::string& text, const char* part)
{
    return text.find(part) != std::string::npos;
}

static std::string fileText(const fs::path& path)
{
    return util::readFile(path).value_or("<no file>");
}

// what someone new gets: everything except for the T-poses and what's only for Index controllers
static bool fixesAreOn(const spacecal::Configuration& config)
{
    if (config.calibrations.empty())
        return false;
    const auto& c = config.calibrations[0];
    return config.warn_station_moves && c.hold_base_stations && c.realign_after_sleep && c.realign_after_restart && c.realign_any_time_t_pose
        && c.remember_worn_trackers == true && c.realign_height && c.realign_turn_from_walk && c.realign_with_touch && c.undo_headset_jumps
        && c.restart_stuck_trackers == bool(OS_WINDOWS) && !c.realign_with_t_pose && !c.realign_manual_t_pose
        && !config.system_button_opens_menu && !config.desktop_pointer;
}

// One case per run, as the settings can only be started once per program. Each gets its own settings folder, with a
// name like a Windows user folder can have
int main(int argc, char** argv)
{
    const std::string which = argc > 1 ? argv[1] : "";
    std::error_code ec;
    const fs::path dir = fs::temp_directory_path(ec) / util::fromUtf8("spacecal settings \xC3\xBC \xE6\x97\xA5 \xE2\x98\x83 " + which + " " + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    util::initIn(dir);
    if (!fs::is_directory(dir, ec)) {
        printf("no temp folder to test in\n");
        return 1;
    }
    logging::InitIn(util::getSpaceCalibratorLogsDir(), true);
    const fs::path file = util::getSpaceCalibratorConfigPath();
    fs::path kept = file;
    kept += ".unreadable";
    CHECK(file == dir / "config.json");

    ConfigurationManager manager;
    auto& config = *manager.getConfiguration();

    // without a file, Windows looks for the settings of the original 1.5 in the registry, and a PC can have those
    const auto isFirstStart = [](const ConfigurationError started) {
        return started == ConfigurationError::FileNotExist || (OS_WINDOWS && started == ConfigurationError::Ok);
    };

    if (which == "missing") {
        // first start: default settings, and the file is made
        const ConfigurationError started = manager.init();
        CHECK(isFirstStart(started));
        CHECK(ConfigurationManager::getInstance() == &manager);
        CHECK(contains(fileText(file), "\"dataVersion\""));
        CHECK(!fs::exists(kept, ec));
        CHECK(config.start_minimized && config.stop_stuck_calibrations);
        CHECK(fixesAreOn(config));
        // and it can be read again
        config.start_minimized = false;
        CHECK(manager.loadConfiguration() == ConfigurationError::Ok);
        CHECK(config.start_minimized);
        CHECK(config.calibrations.size() == 1);
        // what came from the registry is saved before the fixes are turned on. each start does that again until the notice
        // is answered, but this only reads the file
        CHECK(started == ConfigurationError::Ok || fixesAreOn(config));
        // resetting the settings turns them on again too
        config.experimental_offered = true;
        config.calibrations[0].hold_base_stations = config.warn_station_moves = false;
        manager.resetConfiguration();
        CHECK(!config.experimental_offered && fixesAreOn(config));
        // a second one in the same program is refused and changes nothing
        ConfigurationManager second;
        CHECK(second.init() == ConfigurationError::SingletonExists);
    } else if (which == "corrupt") {
        // a file that isn't settings is set aside, not lost, and the app starts with default settings
        const std::string broken = "{ \"dataVersion\": 2, \"calibrations\": [ { \"scale\": 1.0, ";
        CHECK(util::replaceFile(file, broken));
        CHECK(manager.init() == ConfigurationError::JsonCorrupt);
        CHECK(fileText(kept) == broken);
        CHECK(contains(fileText(file), "\"dataVersion\""));
        CHECK(manager.loadConfiguration() == ConfigurationError::Ok);
    } else if (which == "empty") {
        // what a full disk or a crash while saving left behind in older versions
        CHECK(util::replaceFile(file, ""));
        CHECK(manager.init() == ConfigurationError::JsonCorrupt);
        CHECK(fs::exists(kept, ec));
        CHECK(manager.loadConfiguration() == ConfigurationError::Ok);
    } else if (which == "roundtrip") {
        CHECK(isFirstStart(manager.init()));
        config.calibrations.assign(2, {}); // without what a first start turns on
        auto& calibration = config.calibrations[0];
        calibration.is_active = true;
        calibration.calibrated_transform = { 1.25f, -0.5f, 3.0f, 170.5f, -2.0f, 0.25f };
        calibration.relative_transform = { 0.1f, 0.2f, 0.3f, 10.0f, 20.0f, 30.0f };
        calibration.scale = 1.01f;
        calibration.hold_base_stations = true;
        calibration.realign_after_sleep = true;
        calibration.remember_worn_trackers = false;
        calibration.worn_trackers.push_back({ "LHR-12345678", 0.1, -0.9, 0.05 });
        calibration.worn_head_height = 1.71;
        calibration.reference_device = { "Steam Frame", "serial \xE2\x98\x83", "frame" };
        calibration.target_device = { "Vive Tracker 3.0", "LHR-12345678", "lighthouse" };
        config.calibrations[1].scale = 2.0f;
        config.ui_locale = "ja";
        config.start_minimized = false;
        config.warn_station_moves = true;
        config.base_stations.nicknames["LHB-AABBCCDD"] = "by the window \xC3\xBC";
        CHECK(manager.saveConfiguration() == ConfigurationError::Ok);
        const std::string saved = fileText(file);

        manager.resetConfiguration();
        CHECK(config.calibrations.size() == 1 && !config.calibrations[0].is_active && config.start_minimized);
        CHECK(manager.loadConfiguration() == ConfigurationError::Ok);
        CHECK(config.calibrations.size() == 2);
        if (config.calibrations.size() == 2) {
            const auto& read = config.calibrations[0];
            CHECK(read.is_active && read.hold_base_stations && read.realign_after_sleep && !read.realign_after_restart);
            CHECK(read.calibrated_transform.x == 1.25f && read.calibrated_transform.y == -0.5f && read.calibrated_transform.z == 3.0f);
            CHECK(read.calibrated_transform.yaw == 170.5f && read.calibrated_transform.pitch == -2.0f && read.calibrated_transform.roll == 0.25f);
            CHECK(read.relative_transform.x == 0.1f && read.relative_transform.roll == 30.0f);
            CHECK(read.scale == 1.01f);
            CHECK(read.remember_worn_trackers.has_value() && !*read.remember_worn_trackers);
            CHECK(read.worn_trackers.size() == 1 && read.worn_trackers[0].serial == "LHR-12345678" && read.worn_trackers[0].y == -0.9);
            CHECK(read.worn_head_height == 1.71);
            CHECK(read.reference_device.serial == "serial \xE2\x98\x83" && read.reference_device.tracking_system == "frame");
            CHECK(read.target_device.model == "Vive Tracker 3.0" && read.target_device.tracking_system == "lighthouse");
            CHECK(config.calibrations[1].scale == 2.0f && !config.calibrations[1].remember_worn_trackers.has_value());
        }
        CHECK(config.ui_locale == "ja" && !config.start_minimized && config.warn_station_moves);
        CHECK(config.base_stations.nicknames["LHB-AABBCCDD"] == "by the window \xC3\xBC");

        // saving the same again gives the same file
        CHECK(manager.saveConfiguration() == ConfigurationError::Ok);
        CHECK(fileText(file) == saved);

        // a number that can't be written is refused, and the file from before stays
        config.calibrations[0].calibrated_transform.x = NAN;
        CHECK(manager.saveConfiguration() == ConfigurationError::SerialiseFail);
        CHECK(fileText(file) == saved);
        config.calibrations[0].calibrated_transform.x = 1.25f;
        config.calibrations[0].worn_head_height = INFINITY;
        CHECK(manager.saveConfiguration() == ConfigurationError::SerialiseFail);
        CHECK(fileText(file) == saved);
    } else if (which == "upgrade1") {
        // version 1 kept the relative calibration where the normal one is
        CHECK(util::replaceFile(file, R"({
  "dataVersion": 1,
  "ui_locale": "de",
  "start_minimized": false,
  "warn_station_moves": true,
  "an_unknown_key": 5,
  "base_stations": { "nicknames": { "LHB-AABBCCDD": "left" } },
  "calibrations": [
    {
      "is_active": true,
      "calibrated_transform": { "x": 1.5, "y": -0.25, "z": 2.0, "yaw": 90.0, "pitch": 1.0, "roll": -1.0 },
      "scale": 1.0,
      "anchor_mode": "HmdRelative",
      "hold_base_stations": true,
      "realign_after_restart": true,
      "calibration_speed": 2,
      "reference_device": { "model": "Steam Frame", "serial": "A", "tracking_system": "frame" },
      "target_device": { "model": "Vive Tracker 3.0", "serial": "LHR-1", "tracking_system": "lighthouse" }
    },
    { "is_active": false, "calibrated_transform": { "x": 7.0 } }
  ]
})"));
        CHECK(manager.init() == ConfigurationError::Ok);
        CHECK(!fs::exists(kept, ec));
        CHECK(config.dataVersion == spacecal::config::versioned::DataVersions::_2);
        CHECK(config.ui_locale == "de" && !config.start_minimized && config.warn_station_moves && config.stop_stuck_calibrations);
        CHECK(config.base_stations.nicknames["LHB-AABBCCDD"] == "left");
        CHECK(config.calibrations.size() == 2);
        if (config.calibrations.size() == 2) {
            const auto& read = config.calibrations[0];
            CHECK(read.is_active && read.hold_base_stations && read.realign_after_restart && !read.realign_with_t_pose);
            CHECK(fixesAreOn(config)); // it was never told about them
            CHECK(read.calibrated_transform.x == 1.5f && read.calibrated_transform.yaw == 90.0f);
            CHECK(read.relative_transform.x == 1.5f && read.relative_transform.y == -0.25f && read.relative_transform.z == 2.0f);
            CHECK(read.relative_transform.yaw == 90.0f && read.relative_transform.pitch == 1.0f && read.relative_transform.roll == -1.0f);
            CHECK(read.calibration_speed == 2);
            CHECK(read.reference_device.model == "Steam Frame" && read.target_device.serial == "LHR-1");
            CHECK(config.calibrations[1].calibrated_transform.x == 7.0f && config.calibrations[1].relative_transform.x == 0.0f);
        }
        // the upgraded settings were saved, and read the same at the next start
        CHECK(contains(fileText(file), "\"relative_transform\""));
        manager.resetConfiguration();
        CHECK(manager.loadConfiguration() == ConfigurationError::Ok);
        CHECK(config.calibrations.size() == 2 && config.calibrations[0].relative_transform.yaw == 90.0f && config.ui_locale == "de");
    } else if (which == "upgrade0") {
        CHECK(util::replaceFile(file, R"({
  "dataVersion": 0,
  "ui_locale": "fr",
  "advanced_settings": true,
  "calibrations": [
    {
      "is_active": true,
      "calibrated_transform": { "x": 0.5, "y": 0.25, "z": -2.0, "yaw": -45.0, "pitch": 0.0, "roll": 0.0 },
      "scale": 1.0,
      "calibration_speed": 1,
      "reference_device": { "model": "Quest", "serial": "Q", "tracking_system": "oculus" },
      "target_device": { "model": "Tracker", "serial": "LHR-2", "tracking_system": "lighthouse" }
    }
  ]
})"));
        CHECK(manager.init() == ConfigurationError::Ok);
        CHECK(config.dataVersion == spacecal::config::versioned::DataVersions::_2);
        CHECK(config.ui_locale == "fr" && config.advanced_settings);
        // what version 0 didn't have gets its default
        CHECK(config.start_minimized && config.stop_stuck_calibrations && fixesAreOn(config));
        CHECK(config.calibrations.size() == 1);
        if (config.calibrations.size() == 1) {
            const auto& read = config.calibrations[0];
            CHECK(read.is_active);
            CHECK(read.calibrated_transform.x == 0.5f && read.calibrated_transform.z == -2.0f && read.calibrated_transform.yaw == -45.0f);
            CHECK(read.calibration_speed == 1);
            CHECK(read.reference_device.tracking_system == "oculus" && read.target_device.serial == "LHR-2");
        }
        manager.resetConfiguration();
        CHECK(manager.loadConfiguration() == ConfigurationError::Ok);
        CHECK(config.calibrations.size() == 1 && config.calibrations[0].calibrated_transform.yaw == -45.0f);
    } else if (which == "newer") {
        // settings with keys this version doesn't know, and without ones it does: read what's there
        CHECK(util::replaceFile(file, R"({ "dataVersion": 2, "from_a_newer_version": [1, 2], "start_minimized": false,
  "calibrations": [ { "is_active": true, "some_new_switch": true, "scale": 1.5 } ] })"));
        CHECK(manager.init() == ConfigurationError::Ok);
        CHECK(!config.start_minimized && config.stop_stuck_calibrations);
        CHECK(config.calibrations.size() == 1 && config.calibrations[0].is_active && config.calibrations[0].scale == 1.5f);
        CHECK(!fs::exists(kept, ec));
    } else if (which == "answered") {
        // someone who already used this fork: their switches stay as they are, and ones they never had stay off
        CHECK(util::replaceFile(file, R"({ "dataVersion": 2, "experimental_offered": true,
  "calibrations": [ { "is_active": true, "hold_base_stations": true, "realign_with_t_pose": true, "realign_height": false } ] })"));
        CHECK(manager.init() == ConfigurationError::Ok);
        CHECK(config.calibrations.size() == 1);
        if (config.calibrations.size() == 1) {
            const auto& read = config.calibrations[0];
            CHECK(read.hold_base_stations && read.realign_with_t_pose);
            CHECK(!read.realign_height && !read.realign_with_touch && !read.realign_after_sleep && !read.undo_headset_jumps);
        }
        CHECK(!config.warn_station_moves);
    } else if (which == "continuous") {
        // from the original, with continuous calibration on: the fixes would get in its way
        CHECK(util::replaceFile(file, R"({ "dataVersion": 2, "calibrations": [ { "is_active": true, "continuous": { "is_active": true } } ] })"));
        CHECK(manager.init() == ConfigurationError::Ok);
        CHECK(config.experimental_offered && !config.warn_station_moves);
        CHECK(config.calibrations.size() == 1 && config.calibrations[0].continuous.is_active && !config.calibrations[0].hold_base_stations && !config.calibrations[0].realign_after_sleep);
    } else if (which == "unreadable") {
#if OS_WINDOWS
        printf("not on Windows: it needs a link that points at itself\n");
#else
        // A file that can't even be looked at: it starts with default settings and leaves the file alone. The first
        // save after that sets it aside
        fs::create_symlink(file, file, ec);
        CHECK(!ec);
        CHECK(manager.init() == ConfigurationError::Unreadable);
        CHECK(fs::is_symlink(fs::symlink_status(file, ec)));
        CHECK(!fs::exists(fs::symlink_status(kept, ec)));
        CHECK(config.start_minimized);
        config.start_minimized = false;
        CHECK(manager.saveConfiguration() == ConfigurationError::Ok);
        CHECK(fs::is_symlink(fs::symlink_status(kept, ec)));
        CHECK(fs::is_regular_file(fs::symlink_status(file, ec)));
        config.start_minimized = true;
        CHECK(manager.loadConfiguration() == ConfigurationError::Ok);
        CHECK(!config.start_minimized);
#endif
    } else if (which == "held") {
        // Good settings that can't be read at startup, as another program holds the file (or it isn't ours to read):
        // the app starts with default settings, and nothing is ever saved over the file. It's set aside at the first
        // save that can do that
        const std::string good = R"({ "dataVersion": 2, "start_minimized": false, "calibrations": [ { "is_active": true, "scale": 1.5 } ] })";
        CHECK(util::replaceFile(file, good));
#if OS_WINDOWS
        FILE* held = _wfsopen(file.c_str(), L"rb", _SH_DENYRW);
        CHECK(held != nullptr);
        const auto letGo = [&] { if (held) fclose(held); };
        const bool canTest = held != nullptr;
#else
        // the administrator can read everything, so this can't be tried as that user
        const bool canTest = geteuid() != 0;
        if (!canTest)
            printf("not as root: every file can be read then\n");
        fs::permissions(file, fs::perms::none, ec);
        fs::permissions(dir, fs::perms::owner_read | fs::perms::owner_exec, ec); // nothing can be renamed in it
        const auto letGo = [&] {
            fs::permissions(dir, fs::perms::owner_all, ec);
            fs::permissions(file, fs::perms::owner_read | fs::perms::owner_write, ec);
            fs::permissions(kept, fs::perms::owner_read | fs::perms::owner_write, ec);
        };
#endif
        if (canTest) {
            CHECK(manager.init() == ConfigurationError::Unreadable);
            CHECK(config.start_minimized);
            // still held: saving fails, and leaves the file as it is
            config.start_minimized = false;
            config.stop_stuck_calibrations = false;
            CHECK(manager.saveConfiguration() == ConfigurationError::SerialiseFail);
            CHECK(manager.saveConfiguration() == ConfigurationError::SerialiseFail);
            CHECK(!fs::exists(fs::symlink_status(kept, ec)));
            letGo();
            CHECK(fileText(file) == good);
            // let go of: the next save sets it aside first
            CHECK(manager.saveConfiguration() == ConfigurationError::Ok);
            letGo();
            CHECK(fileText(kept) == good);
            CHECK(contains(fileText(file), "\"stop_stuck_calibrations\": false"));
            // and after that it's saved as always
            config.stop_stuck_calibrations = true;
            CHECK(manager.saveConfiguration() == ConfigurationError::Ok);
            CHECK(fileText(kept) == good);
            CHECK(contains(fileText(file), "\"stop_stuck_calibrations\": true"));
        } else {
            letGo();
        }
    } else {
        printf("which case? missing, corrupt, empty, roundtrip, upgrade1, upgrade0, newer, unreadable or held\n");
        return 1;
    }

    logging::s_logger->flush_log();
    quill::Backend::stop();
    // the two logs are still open, so on Windows they stay behind in the temp folder
    fs::remove_all(dir, ec);
    printf("%d failed\n", g_failed);
    return g_failed == 0 ? 0 : 1;
}
