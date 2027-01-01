#pragma once

// clang-format off
#include "platform.h"
#include <inttypes.h>
#include <optional>
#include <string>
#include <vector>
#include <unordered_map>

BEGIN_EXTERNAL_HEADERS
#include <glaze/glaze.hpp>
END_EXTERNAL_HEADERS

namespace spacecal {
    namespace config {
        namespace versioned {

            enum class DataVersions : uint32_t {
                Legacy = 0xFFFFFFFFU, // pushrax / bd versions
                _0 = 0,               // nova v1
                _1,                   // nova v1 (enum anchor mode)
                _2,                   // nova v2 (relative mode committed to disk always)

                Current = _2,
                Count,
            };

            // this is a pre-nova config. do NOT write to this, as we upgrade it to a nova
            // calibration upon first load
            struct ConfigurationLegacy {
                struct LegacyTrackingDevice {
                    std::string model;
                    std::string serial;
                    std::string tracking_system;
                };

                struct LegacyAlignmentParams {
                    double align_speed_large = 0.0;
                    double align_speed_small = 0.0;
                    double align_speed_tiny = 0.0;
                    float continuousCalibrationThreshold = 0.0f;
                    double thr_rot_large = 0.0;
                    double thr_rot_small = 0.0;
                    double thr_rot_tiny = 0.0;
                    double thr_trans_large = 0.0;
                    double thr_trans_small = 0.0;
                    double thr_trans_tiny = 0.0;
                } alignmentParams;

                bool autostart_continuous_calibration = false;
                bool ignore_outliers = false;
                bool lock_relative_position = false;
                bool quash_target_in_continuous = false; // hide tracker (why was it called quash in legacy??)
                bool relative_pos_calibrated = false;
                bool require_trigger_press_to_apply = false;
                bool static_calibration = false;
                uint32_t calibration_speed = 0; // enum: FAST: 0, SLOW: 1, VERY_SLOW: 2
                double continuous_calibration_target_offset_x = 0.0;
                double continuous_calibration_target_offset_y = 0.0;
                double continuous_calibration_target_offset_z = 0.0;

                int jitter_threshold = 0;
                float max_relative_error_threshold = 0.0;
                LegacyTrackingDevice reference_device;
                std::string reference_tracking_system;
                struct LegacyRelativeTransform {
                    double x = 0.0;
                    double y = 0.0;
                    double z = 0.0;
                    double yaw = 0.0;
                    double pitch = 0.0;
                    double roll = 0.0;
                } relative_transform;
                double scale = 1.0;
                LegacyTrackingDevice target_device;
                std::string target_tracking_system;
                double x = 0.0;
                double y = 0.0;
                double z = 0.0;
                double yaw = 0.0;
                double roll = 0.0;
                double pitch = 0.0;
            };

            struct Configuration_0 {
                spacecal::config::versioned::DataVersions dataVersion = spacecal::config::versioned::DataVersions::_0;

                enum class AnchorMode : uint32_t {
                    FixedWorld = 0,         // Worldspace calibration
                    HmdRelative = 1         // Relative to reference device (typically HMD)
                };

                struct TrackingDevice {
                    std::string model;
                    std::string serial;
                    std::string tracking_system;
                };
                struct Transform {
                    float x = 0.0f, y = 0.0f, z = 0.0f; // pos, meters
                    float yaw = 0.0f, pitch = 0.0f, roll = 0.0f; // rot, deg
                };

                struct ContinuousCalibrationData {
                    bool is_active = false;
                    bool hide_reference_tracker = false;
                };

                struct Calibration_t {
                    bool is_active = false;

                    Transform calibrated_transform;
                    float scale = 1.0f;

                    AnchorMode anchor_mode = AnchorMode::FixedWorld;
                    ContinuousCalibrationData continuous;

                    bool calibrate_motion_vectors = true;
                    bool attempt_auto_fix_playspace_jumps = true;
                    bool enforce_minimum_rotation_variance = true;
                    uint64_t calibration_speed = 100;

                    TrackingDevice reference_device;
                    TrackingDevice target_device;
                };

                struct BaseStationManagementData {
                    bool auto_power_management_enabled = false;
                    bool auto_turn_on_during_startup = true;
                    bool auto_turn_off_during_shutdown = true;
                    bool off_should_use_standby = false;
                    std::unordered_map<std::string, std::string> nicknames; // KV pair -> "LHB XXXXXXXX" to "my nick name"
                };

                std::string ui_locale = "system";
                bool advanced_settings = false;
                bool ignore_stage_tracking_warning = false;

                BaseStationManagementData base_stations;

                std::vector<Calibration_t> calibrations;
            };

            struct Configuration_1 {
                spacecal::config::versioned::DataVersions dataVersion = spacecal::config::versioned::DataVersions::_1;

                enum class AnchorMode : uint32_t {
                    FixedWorld = 0,         // Worldspace calibration
                    HmdRelative = 1         // Relative to reference device (typically HMD)
                };

                struct TrackingDevice {
                    std::string model;
                    std::string serial;
                    std::string tracking_system;
                };
                struct Transform {
                    float x = 0.0f, y = 0.0f, z = 0.0f; // pos, meters
                    float yaw = 0.0f, pitch = 0.0f, roll = 0.0f; // rot, deg
                };

                struct ContinuousCalibrationData {
                    bool is_active = false;
                    bool hide_reference_tracker = false;
                };

                struct Point {
                    double x = 0.0, y = 0.0, z = 0.0; // meters
                };

                struct StationReference {
                    std::string serial;
                    double x = 0.0, y = 0.0, z = 0.0; // pos, meters
                    double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;
                };

                // where a base station is relative to another one, averaged over time
                struct StationLink {
                    std::string from;
                    StationReference to;
                    double seconds = 0.0;
                };

                struct Calibration_t {
                    bool is_active = false;

                    Transform calibrated_transform;
                    float scale = 1.0f;

                    AnchorMode anchor_mode = AnchorMode::FixedWorld;
                    ContinuousCalibrationData continuous;

                    bool calibrate_motion_vectors = true;
                    bool attempt_auto_fix_playspace_jumps = false; // @TODO: default to true whenever i fix it
                    bool hold_base_stations = false; // experimental: keep base stations where they were at calibration time
                    std::vector<StationReference> station_references; // where they were
                    std::vector<Point> room_boundary; // corners in the headset's own space when the calibration was right
                    bool realign_after_sleep = false; // experimental: after the headset sleeps, put the trackers back
                    bool realign_after_restart = false; // experimental: same when SteamVR was restarted
                    bool realign_with_t_pose = false; // experimental: when the room boundary can't tell, use a T-pose
                    bool realign_any_time_t_pose = false; // experimental: checks where the trackers are worn after a walk-out. it needed a T-pose at first, hence the name
                    bool enforce_minimum_rotation_variance = true;
                    uint64_t calibration_speed = 100;

                    TrackingDevice reference_device;
                    TrackingDevice target_device;
                };

                struct BaseStationManagementData {
                    bool auto_power_management_enabled = false;
                    bool auto_turn_on_during_startup = true;
                    bool auto_turn_off_during_shutdown = true;
                    bool off_should_use_standby = false;
                    std::unordered_map<std::string, std::string> nicknames; // KV pair -> "LHB XXXXXXXX" to "my nick name"
                };

                std::string ui_locale = "system";
                bool advanced_settings = false;
                bool ignore_stage_tracking_warning = false;
                // everything this fork changes has a switch. with all of them off it behaves like the original. on by
                // default, except for what's experimental
                bool start_minimized = true;
                bool stop_stuck_calibrations = true;
                bool ignore_boundary_reloads = true;
                bool wait_for_late_devices = true;
                bool system_button_opens_menu = false; // experimental: for Index controllers with a Steam Frame
                bool desktop_pointer = false; // experimental: the same, for pointing at the desktops in the SteamVR menu
                bool warn_station_moves = false; // experimental: say so when a base station was bumped. only a warning
                bool index_fixes_set_up = false; // whether those two were turned on once, when that combination was found
                bool index_notice = false; // whether to still tell the user about that
                bool auto_launch_set_up = false; // whether opening with SteamVR was turned on once. SteamVR keeps the switch
                bool experimental_offered = false; // whether the question about the experimental features was answered

                BaseStationManagementData base_stations;
                std::vector<StationLink> station_links;

                std::vector<Calibration_t> calibrations;
            };

            struct Configuration_2 {
                spacecal::config::versioned::DataVersions dataVersion = spacecal::config::versioned::DataVersions::_2;

                enum class AnchorMode : uint32_t {
                    FixedWorld = 0,         // Worldspace calibration
                    HmdRelative = 1         // Relative to reference device (typically HMD)
                };

                struct TrackingDevice {
                    std::string model;
                    std::string serial;
                    std::string tracking_system;
                };
                struct Transform {
                    float x = 0.0f, y = 0.0f, z = 0.0f; // pos, meters
                    float yaw = 0.0f, pitch = 0.0f, roll = 0.0f; // rot, deg
                };

                struct ContinuousCalibrationData {
                    bool is_active = false;
                    bool hide_reference_tracker = false;
                };

                using Point = Configuration_1::Point;
                using StationReference = Configuration_1::StationReference;
                using StationLink = Configuration_1::StationLink;

                // where a tracker is usually worn, from the head
                struct WornTracker {
                    std::string serial;
                    double x = 0.0, y = 0.0, z = 0.0; // meters
                };

                struct Calibration_t {
                    bool is_active = false;

                    Transform calibrated_transform;
                    Transform relative_transform;
                    float scale = 1.0f;

                    AnchorMode anchor_mode = AnchorMode::FixedWorld;
                    ContinuousCalibrationData continuous;

                    bool attempt_auto_fix_playspace_jumps = false; // @TODO: default to true whenever i fix it
                    bool hold_base_stations = false; // experimental: keep base stations where they were at calibration time
                    std::vector<StationReference> station_references; // where they were
                    std::vector<Point> room_boundary; // corners in the headset's own space when the calibration was right
                    std::vector<WornTracker> worn_trackers; // with this calibration, to check them after a restart
                    uint64_t room_map = 0; // the headset's map that the room boundary is from, 0 if unknown
                    double worn_head_height = 0.0; // meters
                    bool worn_from_neck = false; // worn_trackers has its heights from the top of the neck. older versions saved them from the headset
                    bool realign_after_sleep = false; // experimental: after the headset sleeps, put the trackers back
                    bool realign_after_restart = false; // experimental: same when SteamVR was restarted
                    bool realign_with_t_pose = false; // experimental: when the room boundary can't tell, use a T-pose
                    bool realign_any_time_t_pose = false; // experimental: checks where the trackers are worn after a walk-out. it needed a T-pose at first, hence the name
                    bool realign_height = false; // experimental: those checks, and the one after a restart, also compare the height
                    bool realign_turn_from_walk = false; // experimental: a few steps after a start or a sleep fix trackers that are turned by 12 degrees or more
                    bool realign_with_touch = false; // experimental: the user can fix them by touching them with the controllers
                    bool realign_manual_t_pose = false; // experimental: the user can fix them with a T-pose for a while after they could have come off
                    std::optional<bool> remember_worn_trackers; // experimental: keep worn_trackers and use them. it was part of realign_any_time_t_pose at first, so that decides while this isn't set
                    bool undo_headset_jumps = false; // experimental: when the headset loses its place for a moment, put the trackers back
                    bool restart_stuck_trackers = false; // experimental: restart a tracker that comes back below the floor
                    bool enforce_minimum_rotation_variance = true;
                    uint64_t calibration_speed = 100;

                    TrackingDevice reference_device;
                    TrackingDevice target_device;
                };

                struct BaseStationManagementData {
                    bool auto_power_management_enabled = false;
                    bool auto_turn_on_during_startup = true;
                    bool auto_turn_off_during_shutdown = true;
                    bool off_should_use_standby = false;
                    std::unordered_map<std::string, std::string> nicknames; // KV pair -> "LHB XXXXXXXX" to "my nick name"
                };

                std::string ui_locale = "system";
                bool advanced_settings = false;
                bool ignore_stage_tracking_warning = false;

                // everything this fork changes has a switch. with all of them off it behaves like the original. the
                // experimental ones get turned on by ConfigurationManager::turnOnTrackingFixes, except for the T-poses,
                // and those for Index controllers by setUpIndexFixes
                bool start_minimized = true;
                bool stop_stuck_calibrations = true;
                bool ignore_boundary_reloads = true;
                bool wait_for_late_devices = true;
                bool system_button_opens_menu = false; // experimental: for Index controllers with a Steam Frame
                bool desktop_pointer = false; // experimental: the same, for pointing at the desktops in the SteamVR menu
                bool warn_station_moves = false; // experimental: say so when a base station was bumped. only a warning
                bool index_fixes_set_up = false; // whether those two were turned on once, when that combination was found
                bool index_notice = false; // whether to still tell the user about that
                bool auto_launch_set_up = false; // whether opening with SteamVR was turned on once. SteamVR keeps the switch
                bool experimental_offered = false; // whether the notice that the tracking fixes are on was answered. it was a question at first, hence the name

                BaseStationManagementData base_stations;
                std::vector<StationLink> station_links;

                std::vector<Calibration_t> calibrations;
            };

            typedef Configuration_2 Configuration_Latest;
        } // namespace versioned
    } // namespace config
} // namespace spacecal

// enum to str:

template <>
struct glz::meta<spacecal::config::versioned::Configuration_1::AnchorMode> {
    using enum spacecal::config::versioned::Configuration_1::AnchorMode;
    static constexpr auto value = glz::enumerate(
        FixedWorld,
        HmdRelative
    );
};
template <>
struct glz::meta<spacecal::config::versioned::Configuration_2::AnchorMode> {
    using enum spacecal::config::versioned::Configuration_2::AnchorMode;
    static constexpr auto value = glz::enumerate(
        FixedWorld,
        HmdRelative
    );
};
// clang-format on
