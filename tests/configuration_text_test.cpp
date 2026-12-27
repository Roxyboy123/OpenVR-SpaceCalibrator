#include "config/configuration_text.h"

#include <cmath>
#include <cstdio>
#include <limits>

static int g_failed = 0;
#define CHECK(x)                                          \
    do {                                                  \
        if (!(x)) {                                       \
            printf("FAILED line %d: %s\n", __LINE__, #x); \
            g_failed++;                                   \
        }                                                 \
    } while (0)

using Configuration = spacecal::config::versioned::Configuration_Latest;
using spacecal::config::toCheckedText;

// what's saved has to come back the same, or a setting would change by itself at the next start
static bool comesBackTheSame(const Configuration& config)
{
    std::string content, error, again;
    if (!toCheckedText(config, content, error)) {
        printf("refused: %s\n", error.c_str());
        return false;
    }
    Configuration read;
    if (glz::read<glz::set_json<spacecal::config::k_READ_OPTIONS>()>(read, content, glz::context {}).ec != glz::error_code::none)
        return false;
    return toCheckedText(read, again, error) && again == content;
}

int main()
{
    std::string content, error;

    // a new install
    Configuration config;
    CHECK(comesBackTheSame(config));

    // one that has been used, with everything filled in
    config.calibrations.resize(2);
    auto& calibration = config.calibrations[0];
    calibration.is_active = true;
    calibration.target_device = { "Vive Tracker \"3.0\"", "LHR-1234ABCD", "lighthouse" };
    calibration.reference_device.serial = "back\\slash and \xC3\xBCml\xC3\xA4ut";
    calibration.calibrated_transform.x = -1.2345678f;
    calibration.calibrated_transform.yaw = 179.99f;
    calibration.scale = 1.0001f;
    calibration.room_boundary.push_back({ 1.5, 0.0, -2.25 });
    calibration.room_boundary.push_back({ -1.5, 0.0, 2.25 });
    calibration.worn_head_height = 1.71;
    calibration.worn_trackers.push_back({ "LHR-1", 0.1, 0.9, -0.05 });
    calibration.station_references.push_back({ "LHB-1", 1.0, 2.5, -3.0, 0.5, 0.5, -0.5, 0.5 });
    calibration.remember_worn_trackers = true;
    config.base_stations.nicknames["LHB-1"] = "By the window";
    CHECK(comesBackTheSame(config));
    calibration.remember_worn_trackers = false;
    CHECK(comesBackTheSame(config));
    calibration.remember_worn_trackers.reset(); // never chosen is written as null, and that one can be read
    CHECK(comesBackTheSame(config));

    // very small and very large numbers are still numbers
    calibration.calibrated_transform.x = std::numeric_limits<float>::max();
    calibration.calibrated_transform.y = std::numeric_limits<float>::denorm_min();
    calibration.worn_head_height = std::numeric_limits<double>::max();
    CHECK(comesBackTheSame(config));

    // one number that isn't one would make the whole file unreadable: refused, and it says so
    for (const float bad : { std::nanf(""), std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity() }) {
        Configuration broken = config;
        broken.calibrations[1].calibrated_transform.z = bad;
        error.clear();
        CHECK(!toCheckedText(broken, content, error));
        CHECK(!error.empty());

        broken = config;
        broken.calibrations[0].station_references[0].qw = bad;
        CHECK(!toCheckedText(broken, content, error));

        broken = config;
        broken.calibrations[0].worn_head_height = bad;
        CHECK(!toCheckedText(broken, content, error));
    }

    // and the good one still passes after that
    CHECK(toCheckedText(config, content, error));

    printf("%d failed\n", g_failed);
    return g_failed == 0 ? 0 : 1;
}
