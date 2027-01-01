#include "configuration.h"
#include "config/configuration_text.h"
#include "calibration.h"
#include "log.h"
#include "platform.h"
#include "util.h"

BEGIN_EXTERNAL_HEADERS
#include <filesystem>
#include <glaze/glaze.hpp>
END_EXTERNAL_HEADERS

namespace spacecal {

ConfigurationManager* ConfigurationManager::s_instance = nullptr;

#if OS_WINDOWS
std::string getLegacySettingsString()
{
    // Check registry for legacy config
    // HKEY_CURRENT_USER\Software\Classes\Local Settings\Software\OpenVR-SpaceCalibrator
    constexpr const char* RegistryKey = "Software\\OpenVR-SpaceCalibrator";

    DWORD size = 0;
    auto result = RegGetValueA(HKEY_CURRENT_USER_LOCAL_SETTINGS, RegistryKey, "Config", RRF_RT_REG_SZ, 0, 0, &size);
    if (result != ERROR_SUCCESS) {
        char* message;
        FormatMessageA(FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_ALLOCATE_BUFFER, 0, result, LANG_USER_DEFAULT, (LPSTR)&message, 0, NULL);
        LOG_ERROR("{}", message);
        return "";
    }

    std::string str;
    str.resize(size);

    result = RegGetValueA(HKEY_CURRENT_USER_LOCAL_SETTINGS, RegistryKey, "Config", RRF_RT_REG_SZ, 0, &str[0], &size);
    if (result != ERROR_SUCCESS) {
        char* message;
        FormatMessageA(FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_ALLOCATE_BUFFER, 0, result, LANG_USER_DEFAULT, (LPSTR)&message, 0, NULL);
        LOG_ERROR("{}", result);
        return "";
    }

    str.resize(size - 1);
    return str;
}
#endif

ConfigurationError ConfigurationManager::init()
{
    if (s_instance != nullptr) {
        LOG_FATAL("Tried creating ConfigurationManager more than once! Breaking singleton. Aborting...");
        return ConfigurationError::SingletonExists;
    }
    s_instance = this;
    m_configPath = util::toUtf8(util::getSpaceCalibratorConfigPath()); // only for the log

    // Load config from disk. If it does not exist, create a new config
    ConfigurationError err = loadConfiguration();
    // when it couldn't even be looked at, it may be there and fine, so nothing is written over it now
    m_keepOldFileOnSave = err == ConfigurationError::Unreadable;
    if (err != ConfigurationError::Ok && err != ConfigurationError::Unreadable) {
        if (err == ConfigurationError::JsonCorrupt) {
            // keep it, as the calibration may still be readable by hand
            std::error_code error;
            std::filesystem::path kept = util::getSpaceCalibratorConfigPath();
            kept += ".unreadable";
            std::filesystem::rename(util::getSpaceCalibratorConfigPath(), kept, error);
            if (error)
                LOG_WARNING("Couldn't keep the unreadable configuration file: {}", error.message());
        }
        turnOnTrackingFixes();
        saveConfiguration();
    } else {
        turnOnTrackingFixes();
    }
    return err;
}

// Everything on by default except for the T-poses, which are being phased out, and what needs certain hardware (see
// setUpIndexFixes). Until the notice about it is answered, so the switches of someone who already used this fork stay as
// they are. They aren't the defaults in the struct, as a switch that's missing in an older file has to stay off too
void ConfigurationManager::turnOnTrackingFixes()
{
    if (m_config.experimental_offered)
        return;
    for (const auto& calibration : m_config.calibrations) {
        // the two don't mix, and this one was chosen
        if (calibration.continuous.is_active) {
            LOG_INFO("Continuous calibration is on, leaving the tracking fixes as they are");
            m_config.experimental_offered = true;
            return;
        }
    }
    if (m_config.calibrations.empty()) // the very first start, without a file
        m_config.calibrations.emplace_back();
    for (auto& calibration : m_config.calibrations) {
        calibration.hold_base_stations = true;
        calibration.realign_after_sleep = true;
        calibration.realign_after_restart = true;
        calibration.realign_any_time_t_pose = true; // doesn't need a T-pose, despite the name
        calibration.remember_worn_trackers = true;
        calibration.realign_height = true;
        calibration.realign_turn_from_walk = true;
        calibration.realign_with_touch = true;
        calibration.undo_headset_jumps = true;
        calibration.restart_stuck_trackers = OS_WINDOWS;
    }
    m_config.warn_station_moves = true;
}

ConfigurationError ConfigurationManager::loadConfiguration()
{

    LOG_INFO("Attempting to load calibration...");

    bool isLegacyConfig = false;
    std::string jsonConfigRaw;
    // without the error code, a folder that can't be looked at ends the app here
    std::error_code statusError;
    const std::filesystem::file_status status = std::filesystem::status(util::getSpaceCalibratorConfigPath(), statusError);
    if (status.type() == std::filesystem::file_type::none || status.type() == std::filesystem::file_type::unknown) {
        LOG_WARNING("Couldn't look at configuration file \"{0}\": {1}. Using default settings, without saving them over it", m_configPath, statusError.message());
        return ConfigurationError::Unreadable;
    }
    if (!std::filesystem::is_regular_file(status)) {

#if OS_WINDOWS
        LOG_WARN("Failed to find config at {}!", m_configPath);
        LOG_INFO("Attempting to load from legacy registry key...");

        jsonConfigRaw = getLegacySettingsString();
        if (jsonConfigRaw.empty()) {
            LOG_WARNING("Failed to locate configuration file \"{0}\" on disk, and legacy registry key was absent. Using default settings...", m_configPath);
            return ConfigurationError::FileNotExist;
        }
        isLegacyConfig = true;
#else
        LOG_WARNING("Failed to locate configuration file \"{0}\" on disk. Using default settings...", m_configPath);
        return ConfigurationError::FileNotExist;
#endif
    }

    constexpr glz::opts options {
        .comments = true,
        .error_on_unknown_keys = false,
        .error_on_missing_keys = false,
        .error_on_const_read = false
    };

    // Get data version to decode config correctly
    if (jsonConfigRaw.empty()) {
        auto content = util::readFile(util::getSpaceCalibratorConfigPath());
        if (!content) {
            // it's there and another program holds it, or it isn't ours to read: that doesn't make it damaged
            LOG_WARNING("Couldn't read configuration file \"{0}\". Using default settings, without saving them over it", m_configPath);
            return ConfigurationError::Unreadable;
        }
        jsonConfigRaw = std::move(*content);
    }

    glz::generic json {};
    glz::error_ctx deserialiseErrorVersion = glz::read<glz::set_json<options>()>(json, jsonConfigRaw, glz::context {});
    if (deserialiseErrorVersion.ec != glz::error_code::none) {
        // FUCK
        LOG_WARNING("Failed to parse configuration file \"{0}\". {1}", m_configPath, deserialiseErrorVersion.custom_error_message);
        return ConfigurationError::JsonCorrupt;
    }

    uint32_t version = isLegacyConfig ? (uint32_t)spacecal::config::versioned::DataVersions::Legacy : (uint32_t)spacecal::config::versioned::DataVersions::Current;

    if (json.contains("dataVersion") && !json.at("dataVersion").is_null() && json.at("dataVersion").is_number()) {
        version = (uint32_t)json.at("dataVersion").get_number();
        // Legacy is the u32 max, so treat it as a special case here
        if (version == (uint32_t)spacecal::config::versioned::DataVersions::Legacy) {
            LOG_INFO("Config version :: Legacy");
        } else {
            LOG_INFO("Config version :: {}", version);
        }
    } else {
        LOG_WARNING("Configuration file at \"{0}\" did not have a dataVersion field, is it malformed?", m_configPath);
    }

    bool hasUpgradedConfig = false;
    if (version < (uint32_t)spacecal::config::versioned::DataVersions::Current || version == (uint32_t)spacecal::config::versioned::DataVersions::Legacy) {
        // perform upgrade on config
        hasUpgradedConfig = upgradeConfigToLatest(version, &json);
        if (hasUpgradedConfig) {
            saveConfiguration();
        }
    }

    if (!hasUpgradedConfig) {
        glz::error_ctx deserialiseError = glz::read<glz::set_json<options>()>(m_config, jsonConfigRaw, glz::context {});
        if (deserialiseError.ec != glz::error_code::none) {
            // FUCK
            LOG_WARNING("Failed to parse configuration file \"{0}\". {1}", m_configPath, deserialiseError.custom_error_message);
            return ConfigurationError::JsonCorrupt;
        }
    }

    // @FIXME: remove once we support multiple calibrations in the UI
    // ensure at least one calibration exists until we add support in the ui for dynamically making new ones
    if (m_config.calibrations.empty()) {
        LOG_WARN("Config loaded with 0 calibrations. Creating initial calibration entry...");
        m_config.calibrations.emplace_back();
    }

    return ConfigurationError::Ok;
}

ConfigurationError ConfigurationManager::saveConfiguration() const
{
    // the file from before is worth more than one that can't be read at the next start
    std::string content, error;
    if (!config::toCheckedText(m_config, content, error)) {
        LOG_ERROR("Not saving the configuration to \"{0}\": it {1}. The file from before is kept", m_configPath, error);
        return ConfigurationError::SerialiseFail;
    }
    if (m_keepOldFileOnSave) {
        // these settings didn't come from the file, so what's in it is set aside first
        std::error_code error;
        std::filesystem::path kept = util::getSpaceCalibratorConfigPath();
        kept += ".unreadable";
        std::filesystem::rename(util::getSpaceCalibratorConfigPath(), kept, error);
        // while it can't be set aside it isn't written over either: it may hold a calibration, these settings started
        // from nothing
        std::error_code gone;
        if (error && std::filesystem::symlink_status(util::getSpaceCalibratorConfigPath(), gone).type() != std::filesystem::file_type::not_found) {
            LOG_WARNING("Not saving the configuration: the file that couldn't be read at startup, \"{0}\", can't be set aside: {1}", m_configPath, error.message());
            return ConfigurationError::SerialiseFail;
        }
        m_keepOldFileOnSave = false;
    }
    if (!util::replaceFile(util::getSpaceCalibratorConfigPath(), content)) {
        LOG_WARNING("Failed to write configuration file \"{0}\"", m_configPath);
        return ConfigurationError::SerialiseFail;
    }

    LOG_INFO("Configuration file saved to \"{0}\"", m_configPath);

    return ConfigurationError::Ok;
}

bool ConfigurationManager::upgradeConfigToLatest(const uint32_t readVersion, glz::generic* jsonData)
{
    using namespace spacecal::config::versioned;
    if (!jsonData)
        return false;

    constexpr glz::opts options {
        .comments = true,
        .error_on_unknown_keys = false,
        .error_on_missing_keys = false,
        .error_on_const_read = false
    };

    DataVersions version = (DataVersions)readVersion;
    const DataVersions initial_version = (DataVersions)readVersion;

    if (version == DataVersions::Legacy) {
        LOG_INFO("Upgrading legacy (pre 2.0) config...");
    } else {
        LOG_INFO("Upgrading config version {}...", readVersion);
    }

    // upgrade pre 2.0 to nova config
    if (version == DataVersions::Legacy) {
        // we dont know which version of pre-nova spacecal may have been used so we're not going to take any chances here

        // since pre-nova doesn't support multiple playspaces we create an implicit calibration
        m_config.calibrations.resize(1);

        if (jsonData->contains("calibration_speed") && !jsonData->at("calibration_speed").is_null() && jsonData->at("calibration_speed").is_number()) {
            m_config.calibrations[0].calibration_speed = (uint32_t)jsonData->at("calibration_speed").get_number();
            // remap to new range
            switch (m_config.calibrations[0].calibration_speed) {
            case 0: // FAST
                m_config.calibrations[0].calibration_speed = (uint32_t)spacecal::CalibrationSpeed::FAST;
                break;
            case 1: // SLOW
                m_config.calibrations[0].calibration_speed = (uint32_t)spacecal::CalibrationSpeed::SLOW;
                break;
            case 2: // VERY_SLOW
                m_config.calibrations[0].calibration_speed = (uint32_t)spacecal::CalibrationSpeed::VERY_SLOW;
                break;
            }
        }

        // ref device
        if (jsonData->contains("reference_device") && !jsonData->at("reference_device").is_null() && jsonData->at("reference_device").is_object()) {
            const auto& refDeviceJson = jsonData->at("reference_device").get_object();
            if (refDeviceJson.contains("model") && !refDeviceJson.at("model").is_null() && refDeviceJson.at("model").is_string()) {
                m_config.calibrations[0].reference_device.model = refDeviceJson.at("model").get_string();
            }
            if (refDeviceJson.contains("serial") && !refDeviceJson.at("serial").is_null() && refDeviceJson.at("serial").is_string()) {
                m_config.calibrations[0].reference_device.serial = refDeviceJson.at("serial").get_string();
            }
            if (refDeviceJson.contains("tracking_system") && !refDeviceJson.at("tracking_system").is_null() && refDeviceJson.at("tracking_system").is_string()) {
                m_config.calibrations[0].reference_device.tracking_system = refDeviceJson.at("tracking_system").get_string();
            }
        }

        // target device
        if (jsonData->contains("target_device") && !jsonData->at("target_device").is_null() && jsonData->at("target_device").is_object()) {
            const auto& targetDeviceJson = jsonData->at("target_device").get_object();
            if (targetDeviceJson.contains("model") && !targetDeviceJson.at("model").is_null() && targetDeviceJson.at("model").is_string()) {
                m_config.calibrations[0].target_device.model = targetDeviceJson.at("model").get_string();
            }
            if (targetDeviceJson.contains("serial") && !targetDeviceJson.at("serial").is_null() && targetDeviceJson.at("serial").is_string()) {
                m_config.calibrations[0].target_device.serial = targetDeviceJson.at("serial").get_string();
            }
            if (targetDeviceJson.contains("tracking_system") && !targetDeviceJson.at("tracking_system").is_null() && targetDeviceJson.at("tracking_system").is_string()) {
                m_config.calibrations[0].target_device.tracking_system = targetDeviceJson.at("tracking_system").get_string();
            }
        }

        // calibration
        if (jsonData->contains("x") && !jsonData->at("x").is_null() && jsonData->at("x").is_number()) {
            m_config.calibrations[0].calibrated_transform.x = (float)jsonData->at("x").get_number();
        }
        if (jsonData->contains("y") && !jsonData->at("y").is_null() && jsonData->at("y").is_number()) {
            m_config.calibrations[0].calibrated_transform.y = (float)jsonData->at("y").get_number();
        }
        if (jsonData->contains("z") && !jsonData->at("z").is_null() && jsonData->at("z").is_number()) {
            m_config.calibrations[0].calibrated_transform.z = (float)jsonData->at("z").get_number();
        }
        if (jsonData->contains("yaw") && !jsonData->at("yaw").is_null() && jsonData->at("yaw").is_number()) {
            m_config.calibrations[0].calibrated_transform.yaw = (float)jsonData->at("yaw").get_number();
        }
        if (jsonData->contains("pitch") && !jsonData->at("pitch").is_null() && jsonData->at("pitch").is_number()) {
            m_config.calibrations[0].calibrated_transform.pitch = (float)jsonData->at("pitch").get_number();
        }
        if (jsonData->contains("roll") && !jsonData->at("roll").is_null() && jsonData->at("roll").is_number()) {
            m_config.calibrations[0].calibrated_transform.roll = (float)jsonData->at("roll").get_number();
        }

        // continuous calibration
        if (jsonData->contains("autostart_continuous_calibration") && !jsonData->at("autostart_continuous_calibration").is_null() && jsonData->at("autostart_continuous_calibration").is_boolean()) {
            m_config.calibrations[0].continuous.is_active = jsonData->at("autostart_continuous_calibration").get_boolean();
        }
        if (jsonData->contains("quash_target_in_continuous") && !jsonData->at("quash_target_in_continuous").is_null() && jsonData->at("quash_target_in_continuous").is_boolean()) {
            m_config.calibrations[0].continuous.hide_reference_tracker = jsonData->at("quash_target_in_continuous").get_boolean();
        }
        version = DataVersions::_0;
    }

    Configuration_1 config_v1 = {};

    if (version == DataVersions::_0) {
        // parse into struct and re-map
        Configuration_0 calib = {};
        Configuration_1 nextConfig = {};
        auto ec = glz::read_json<Configuration_0>(calib, *jsonData);
        if (!ec) {
            nextConfig.dataVersion = DataVersions::_1;

            nextConfig.advanced_settings = calib.advanced_settings;
            nextConfig.ignore_stage_tracking_warning = calib.ignore_stage_tracking_warning;
            nextConfig.ui_locale = calib.ui_locale;

            nextConfig.base_stations.auto_power_management_enabled = calib.base_stations.auto_power_management_enabled;
            nextConfig.base_stations.auto_turn_on_during_startup = calib.base_stations.auto_turn_on_during_startup;
            nextConfig.base_stations.auto_turn_off_during_shutdown = calib.base_stations.auto_turn_off_during_shutdown;
            nextConfig.base_stations.off_should_use_standby = calib.base_stations.off_should_use_standby;
            nextConfig.base_stations.nicknames = std::move(calib.base_stations.nicknames);

            nextConfig.calibrations.resize(calib.calibrations.size());
            for (size_t i = 0; i < calib.calibrations.size(); i++) {
                nextConfig.calibrations[i].target_device.model = calib.calibrations[i].target_device.model;
                nextConfig.calibrations[i].target_device.serial = calib.calibrations[i].target_device.serial;
                nextConfig.calibrations[i].target_device.tracking_system = calib.calibrations[i].target_device.tracking_system;

                nextConfig.calibrations[i].reference_device.model = calib.calibrations[i].reference_device.model;
                nextConfig.calibrations[i].reference_device.serial = calib.calibrations[i].reference_device.serial;
                nextConfig.calibrations[i].reference_device.tracking_system = calib.calibrations[i].reference_device.tracking_system;

                nextConfig.calibrations[i].is_active = calib.calibrations[i].is_active;
                nextConfig.calibrations[i].scale = calib.calibrations[i].scale;
                nextConfig.calibrations[i].anchor_mode = (Configuration_1::AnchorMode)calib.calibrations[i].anchor_mode;
                nextConfig.calibrations[i].calibrate_motion_vectors = calib.calibrations[i].calibrate_motion_vectors;
                nextConfig.calibrations[i].attempt_auto_fix_playspace_jumps = calib.calibrations[i].attempt_auto_fix_playspace_jumps;
                nextConfig.calibrations[i].enforce_minimum_rotation_variance = calib.calibrations[i].enforce_minimum_rotation_variance;
                nextConfig.calibrations[i].calibration_speed = calib.calibrations[i].calibration_speed;

                nextConfig.calibrations[i].continuous.is_active = calib.calibrations[i].continuous.is_active;
                nextConfig.calibrations[i].continuous.hide_reference_tracker = calib.calibrations[i].continuous.hide_reference_tracker;

                nextConfig.calibrations[i].calibrated_transform.x = calib.calibrations[i].calibrated_transform.x;
                nextConfig.calibrations[i].calibrated_transform.y = calib.calibrations[i].calibrated_transform.y;
                nextConfig.calibrations[i].calibrated_transform.z = calib.calibrations[i].calibrated_transform.z;
                nextConfig.calibrations[i].calibrated_transform.yaw = calib.calibrations[i].calibrated_transform.yaw;
                nextConfig.calibrations[i].calibrated_transform.pitch = calib.calibrations[i].calibrated_transform.pitch;
                nextConfig.calibrations[i].calibrated_transform.roll = calib.calibrations[i].calibrated_transform.roll;
            }

            config_v1 = std::move(nextConfig);
            version = DataVersions::_1;
        }
    }

    if (version == DataVersions::_1) {
        // parse into struct and re-map
        Configuration_1 calib = {};
        Configuration_2 nextConfig = {};
        bool doParse = false;
        if (initial_version != DataVersions::_1) {
            calib = config_v1;
            doParse = true;
        } else {
            auto ec = glz::read<options>(calib, *jsonData);
            if (!ec) {
                doParse = true;
            }
        }
        if (doParse) {
            nextConfig.dataVersion = DataVersions::_2;

            nextConfig.advanced_settings = calib.advanced_settings;
            nextConfig.ignore_stage_tracking_warning = calib.ignore_stage_tracking_warning;
            nextConfig.ui_locale = calib.ui_locale;

            nextConfig.start_minimized = calib.start_minimized;
            nextConfig.stop_stuck_calibrations = calib.stop_stuck_calibrations;
            nextConfig.ignore_boundary_reloads = calib.ignore_boundary_reloads;
            nextConfig.wait_for_late_devices = calib.wait_for_late_devices;
            nextConfig.system_button_opens_menu = calib.system_button_opens_menu;
            nextConfig.desktop_pointer = calib.desktop_pointer;
            nextConfig.warn_station_moves = calib.warn_station_moves;
            nextConfig.index_fixes_set_up = calib.index_fixes_set_up;
            nextConfig.index_notice = calib.index_notice;
            nextConfig.auto_launch_set_up = calib.auto_launch_set_up;
            nextConfig.experimental_offered = calib.experimental_offered;
            nextConfig.station_links = std::move(calib.station_links);

            nextConfig.base_stations.auto_power_management_enabled = calib.base_stations.auto_power_management_enabled;
            nextConfig.base_stations.auto_turn_on_during_startup = calib.base_stations.auto_turn_on_during_startup;
            nextConfig.base_stations.auto_turn_off_during_shutdown = calib.base_stations.auto_turn_off_during_shutdown;
            nextConfig.base_stations.off_should_use_standby = calib.base_stations.off_should_use_standby;
            nextConfig.base_stations.nicknames = std::move(calib.base_stations.nicknames);

            nextConfig.calibrations.resize(calib.calibrations.size());
            for (size_t i = 0; i < calib.calibrations.size(); i++) {
                nextConfig.calibrations[i].target_device.model = calib.calibrations[i].target_device.model;
                nextConfig.calibrations[i].target_device.serial = calib.calibrations[i].target_device.serial;
                nextConfig.calibrations[i].target_device.tracking_system = calib.calibrations[i].target_device.tracking_system;

                nextConfig.calibrations[i].reference_device.model = calib.calibrations[i].reference_device.model;
                nextConfig.calibrations[i].reference_device.serial = calib.calibrations[i].reference_device.serial;
                nextConfig.calibrations[i].reference_device.tracking_system = calib.calibrations[i].reference_device.tracking_system;

                nextConfig.calibrations[i].is_active = calib.calibrations[i].is_active;
                nextConfig.calibrations[i].scale = calib.calibrations[i].scale;
                nextConfig.calibrations[i].anchor_mode = (Configuration_2::AnchorMode)calib.calibrations[i].anchor_mode;
                nextConfig.calibrations[i].attempt_auto_fix_playspace_jumps = calib.calibrations[i].attempt_auto_fix_playspace_jumps;
                nextConfig.calibrations[i].hold_base_stations = calib.calibrations[i].hold_base_stations;
                nextConfig.calibrations[i].station_references = std::move(calib.calibrations[i].station_references);
                nextConfig.calibrations[i].room_boundary = std::move(calib.calibrations[i].room_boundary);
                nextConfig.calibrations[i].realign_after_sleep = calib.calibrations[i].realign_after_sleep;
                nextConfig.calibrations[i].realign_after_restart = calib.calibrations[i].realign_after_restart;
                nextConfig.calibrations[i].realign_with_t_pose = calib.calibrations[i].realign_with_t_pose;
                nextConfig.calibrations[i].realign_any_time_t_pose = calib.calibrations[i].realign_any_time_t_pose;
                nextConfig.calibrations[i].enforce_minimum_rotation_variance = calib.calibrations[i].enforce_minimum_rotation_variance;
                nextConfig.calibrations[i].calibration_speed = calib.calibrations[i].calibration_speed;

                nextConfig.calibrations[i].continuous.is_active = calib.calibrations[i].continuous.is_active;
                nextConfig.calibrations[i].continuous.hide_reference_tracker = calib.calibrations[i].continuous.hide_reference_tracker;

                nextConfig.calibrations[i].calibrated_transform.x = calib.calibrations[i].calibrated_transform.x;
                nextConfig.calibrations[i].calibrated_transform.y = calib.calibrations[i].calibrated_transform.y;
                nextConfig.calibrations[i].calibrated_transform.z = calib.calibrations[i].calibrated_transform.z;
                nextConfig.calibrations[i].calibrated_transform.yaw = calib.calibrations[i].calibrated_transform.yaw;
                nextConfig.calibrations[i].calibrated_transform.pitch = calib.calibrations[i].calibrated_transform.pitch;
                nextConfig.calibrations[i].calibrated_transform.roll = calib.calibrations[i].calibrated_transform.roll;

                // version 1 kept the relative calibration in the same place as the normal one
                if (nextConfig.calibrations[i].anchor_mode == Configuration_2::AnchorMode::HmdRelative) {
                    const auto& t = calib.calibrations[i].calibrated_transform;
                    nextConfig.calibrations[i].relative_transform = { t.x, t.y, t.z, t.yaw, t.pitch, t.roll };
                }
            }

            m_config = std::move(nextConfig);
            version = DataVersions::_2;
        } else {
            // don't replace a config that can't be upgraded with an empty one, read what's there instead
            return false;
        }
    }

    if (version == DataVersions::_2) {
        // @TODO: fill on config version bump
    }

    return true;
}

void ConfigurationManager::resetConfiguration()
{
    Configuration defaultConfig;
    m_config = defaultConfig;

    // @FIXME: remove once we support multiple calibrations in the UI
    // ensure at least one calibration exists until we add support in the ui for dynamically making new ones
    if (m_config.calibrations.empty()) {
        LOG_WARN("Config loaded with 0 calibrations. Creating initial calibration entry...");
        m_config.calibrations.emplace_back();
    }
    turnOnTrackingFixes();
}
}
