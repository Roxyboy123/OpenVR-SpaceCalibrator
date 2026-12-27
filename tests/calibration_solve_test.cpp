#include <algorithm>
#include <cmath>

#include "calibration.h"
#include "log.h"
#include "util.h"

#include <quill/Backend.h>

#include <chrono>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

static int g_failed = 0;
#define CHECK(x)                                          \
    do {                                                  \
        if (!(x)) {                                       \
            printf("FAILED line %d: %s\n", __LINE__, #x); \
            g_failed++;                                   \
        }                                                 \
    } while (0)

using spacecal::CalibrationError;
using spacecal::Sample_t;
using spacecal::TrackingSystemCalibration;

static const double k_PI = 3.14159265358979323846;

struct Setup {
    Eigen::Quaterniond rotation; // what a calibration should find: from the tracker's space to the headset's
    Eigen::Vector3d translation;
    Eigen::Quaterniond heldRotation; // how the tracker is held against the controller
    Eigen::Vector3d heldOffset;
};

static std::mt19937 g_random(12345);

static double between(const double low, const double high)
{
    return low + (high - low) * (double)(g_random() - g_random.min()) / (double)(g_random.max() - g_random.min());
}

static Eigen::Quaterniond turn(const double x, const double y, const double z)
{
    return Eigen::AngleAxisd(z, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(y, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(x, Eigen::Vector3d::UnitX());
}

static Eigen::Vector3d noise(const double size)
{
    return Eigen::Vector3d(between(-size, size), between(-size, size), between(-size, size));
}

// what both tracking systems report when the controller is here, with the tracker held against it
static Sample_t sampleAt(const Setup& setup, const Eigen::Quaterniond& controllerRotation, const Eigen::Vector3d& controllerPosition, const double positionNoise, const double rotationNoise)
{
    const Eigen::Quaterniond trackerRotation = controllerRotation * setup.heldRotation;
    const Eigen::Vector3d trackerPosition = controllerPosition + controllerRotation * setup.heldOffset;

    Sample_t sample;
    sample.isPoseValid = true;
    sample.reference.rot = (turn(between(-rotationNoise, rotationNoise), between(-rotationNoise, rotationNoise), between(-rotationNoise, rotationNoise)) * controllerRotation).toRotationMatrix();
    sample.reference.trans = controllerPosition + noise(positionNoise);
    sample.target.rot = (setup.rotation.inverse() * turn(between(-rotationNoise, rotationNoise), between(-rotationNoise, rotationNoise), between(-rotationNoise, rotationNoise)) * trackerRotation).toRotationMatrix();
    sample.target.trans = setup.rotation.inverse() * (trackerPosition + noise(positionNoise) - setup.translation);
    return sample;
}

// moved around and turned every way, like the calibration asks for
static std::vector<Sample_t> wavedAround(const Setup& setup, const size_t count, const double positionNoise, const double rotationNoise)
{
    std::vector<Sample_t> samples;
    for (size_t i = 0; i < count; i++) {
        const Eigen::Quaterniond rotation = turn(between(-1.5, 1.5), between(-1.5, 1.5), between(-k_PI, k_PI));
        const Eigen::Vector3d position(between(-0.5, 0.5), between(0.8, 1.6), between(-0.5, 0.5));
        samples.push_back(sampleAt(setup, rotation, position, positionNoise, rotationNoise));
    }
    return samples;
}

struct Result {
    CalibrationError rotationError, translationError;
    double rotationOff; // radians
    double translationOff; // meters
    bool finite;
};

static Result solve(const Setup& setup, const std::vector<Sample_t>& samples)
{
    Result result {};
    const Eigen::Quaterniond rotation = TrackingSystemCalibration::calibrateRotation(samples, result.rotationError);
    const Eigen::Vector3d translation = TrackingSystemCalibration::calibrateTranslation(samples, rotation, result.translationError);
    result.finite = rotation.coeffs().allFinite() && translation.allFinite();
    result.rotationOff = rotation.angularDistance(setup.rotation);
    result.translationOff = (translation - setup.translation).norm();
    return result;
}

int main()
{
    // the maths writes to the log
    std::error_code ec;
    const std::filesystem::path dir = std::filesystem::temp_directory_path(ec) / ("spacecal solve test " + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(dir, ec);
    logging::InitIn(dir, true);

    const Setup setups[] = {
        // the same space
        { Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero() },
        // base stations turned and moved against the headset's room, like after setting them up
        { turn(0.0, 0.0, 2.1), Eigen::Vector3d(1.5, 0.02, -2.25), turn(0.3, -0.2, 1.0), Eigen::Vector3d(0.03, -0.08, 0.05) },
        // and with a floor that isn't level between the two
        { turn(0.04, -0.03, -1.2), Eigen::Vector3d(-3.0, 0.4, 0.75), turn(1.2, 0.7, -2.0), Eigen::Vector3d(-0.1, 0.02, 0.04) },
    };

    for (const Setup& setup : setups) {
        // exact samples give the exact answer, with every number of samples the app uses
        for (const size_t count : { (size_t)100, (size_t)250, (size_t)500 }) {
            const Result exact = solve(setup, wavedAround(setup, count, 0.0, 0.0));
            CHECK(exact.rotationError == CalibrationError::None);
            CHECK(exact.translationError == CalibrationError::None);
            CHECK(exact.rotationOff < 1e-9);
            CHECK(exact.translationOff < 1e-9);
        }

        // tracking that jitters by 1 mm and 0.1 degrees still gives an answer within a few mm
        const Result jitter = solve(setup, wavedAround(setup, 100, 0.001, 0.1 * k_PI / 180.0));
        CHECK(jitter.rotationError == CalibrationError::None);
        CHECK(jitter.translationError == CalibrationError::None);
        CHECK(jitter.rotationOff < 0.2 * k_PI / 180.0);
        CHECK(jitter.translationOff < 0.005);

        // only moved, never turned: there's nothing to tell the rotation from
        std::vector<Sample_t> notTurned;
        for (int i = 0; i < 100; i++)
            notTurned.push_back(sampleAt(setup, turn(0.2, 0.1, 0.5), Eigen::Vector3d(between(-0.5, 0.5), between(0.8, 1.6), between(-0.5, 0.5)), 0.0, 0.0));
        const Result still = solve(setup, notTurned);
        CHECK(still.rotationError == CalibrationError::LackOfRotationalVariance);
        CHECK(still.translationError == CalibrationError::LackOfTranslationVariance);
        CHECK(still.finite);

        // only turned one way, like a tracker on a turntable: not enough either
        std::vector<Sample_t> oneWay;
        for (int i = 0; i < 100; i++)
            oneWay.push_back(sampleAt(setup, turn(0.0, 0.0, between(-k_PI, k_PI)), Eigen::Vector3d(between(-0.5, 0.5), 1.0, between(-0.5, 0.5)), 0.0, 0.0));
        const Result flat = solve(setup, oneWay);
        CHECK(flat.rotationError == CalibrationError::LackOfRotationalVariance || flat.translationError == CalibrationError::LackOfTranslationVariance);
        CHECK(flat.finite);

        // too few samples
        const Result few = solve(setup, wavedAround(setup, 10, 0.0, 0.0));
        CHECK(few.rotationError == CalibrationError::LackOfRotationalVariance);
        CHECK(few.finite);
    }

    // nothing at all, and a single sample: an error, not a crash
    const Result none = solve(setups[1], {});
    CHECK(none.rotationError != CalibrationError::None && none.translationError != CalibrationError::None && none.finite);
    const Result one = solve(setups[1], wavedAround(setups[1], 1, 0.0, 0.0));
    CHECK(one.rotationError != CalibrationError::None && one.translationError != CalibrationError::None && one.finite);

    // a sample with a number that isn't one: an error, and nothing that could be sent to the trackers
    std::vector<Sample_t> broken = wavedAround(setups[1], 100, 0.0, 0.0);
    broken[40].target.trans.x() = NAN;
    CalibrationError brokenError = CalibrationError::None;
    const Eigen::Vector3d brokenTranslation = TrackingSystemCalibration::calibrateTranslation(broken, setups[1].rotation, brokenError);
    CHECK(brokenError != CalibrationError::None);
    CHECK(brokenTranslation.allFinite());
    broken[40].target.trans.x() = INFINITY;
    brokenError = CalibrationError::None;
    CHECK(TrackingSystemCalibration::calibrateTranslation(broken, setups[1].rotation, brokenError).allFinite());
    CHECK(brokenError != CalibrationError::None);

    logging::s_loggerCalibration->flush_log();
    quill::Backend::stop();
    std::filesystem::remove_all(dir, ec);
    printf("%d failed\n", g_failed);
    return g_failed == 0 ? 0 : 1;
}
