#include "calibration.h"
#include "reentry_logger.h"
#include "config/configuration_data_versions.h"
#include "configuration.h"
#include "constants.h"
#include "Eigen/Core"
#include "Eigen/Geometry"
#include "log.h"
#include "openvr.h"
#include "platform.h"
#include "util.h"
#include "vr_core.h"
#include <algorithm>
#include <cmath>
#include <fmt/format.h>
#include <GLFW/glfw3.h>
#include <math.h>
#include <utility>

namespace spacecal {

CalibrationManager* CalibrationManager::s_instance = nullptr;

constexpr double k_STATION_LINK_INTERVAL_SEC = 1.0;
constexpr double k_STATION_LINK_SAVE_INTERVAL_SEC = 120.0; // and only if they changed
constexpr double k_STATION_LINK_SAVE_METERS = 0.001;
constexpr double k_STATION_LINK_SAVE_RAD = 0.05 * EIGEN_PI / 180.0;
constexpr double k_STATION_LINK_SAVE_SECONDS = 600.0; // this much more data counts as a change too
constexpr double k_STATION_LINK_RELEARN_SEC = 5.0 * 60.0; // disagreeing for this long means a station was moved

static bool readStationFrame(vr::TrackedDeviceIndex_t index, station_hold::Frame& frame)
{
    const vr::DriverPose_t& pose = CalibrationManager::getInstance()->m_poses[index];
    if (!pose.poseIsValid || pose.result != vr::ETrackingResult::TrackingResult_Running_OK)
        return false;
    frame.rot = Eigen::Quaterniond(pose.qWorldFromDriverRotation.w, pose.qWorldFromDriverRotation.x, pose.qWorldFromDriverRotation.y, pose.qWorldFromDriverRotation.z);
    frame.pos = Eigen::Vector3d(pose.vecWorldFromDriverTranslation[0], pose.vecWorldFromDriverTranslation[1], pose.vecWorldFromDriverTranslation[2]);
    return station_hold::isUsable(frame);
}

// Which base station a device is measured from right now, by serial. Empty when that can't be told
static std::string findStationOf(const CalibrationDevice& device)
{
    station_hold::Frame live;
    if (!readStationFrame(device.deviceId, live))
        return {};
    std::vector<station_hold::Frame> frames;
    std::vector<std::string> serials;
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        const auto& station = VRState::getInstance()->getVrDevice(i);
        station_hold::Frame frame;
        if (station.eDeviceClass != vr::TrackedDeviceClass_TrackingReference || !station.bIsConnected || station.szTrackingSystemId != device.trackingSystem || !readStationFrame(i, frame))
            continue;
        frames.push_back(frame);
        serials.push_back(station.szSerial);
    }
    const int match = station_hold::matchStation(live, frames.data(), frames.size());
    return match == station_hold::k_NO_MATCH ? std::string {} : serials[match];
}

// Format mapping table. The rows must be in the exactly same order as Format enum members are defined.
static const CalibrationErrorMapping c_calibrationErrorMapping[] = {
    { CalibrationError::None, "no error", "calibration_error_ok" },
    { CalibrationError::LackOfRotationalVariance, "lack of rotational variance", "calibration_error_lack_of_rotational_variance" },
    { CalibrationError::LackOfTranslationVariance, "lack of translational variance", "calibration_error_lack_of_translational_variance" },
    { CalibrationError::RmsErrorTooHigh, "high RMS error", "calibration_error_rms_error_too_high" },
    { CalibrationError::WorseRmsThanLast, "worse RMS error than the last attempt", "calibration_error_worse_rms_than_last" },
    { CalibrationError::AxisVarianceTooHigh, "axis variance being too high", "calibration_error_axis_variance_too_high" },
    { CalibrationError::WorseAxisVarianceThanLast, "worse axis variance than the last attempt", "calibration_error_worse_axis_variance_than_last" },
    { CalibrationError::BadRelativeCalibration, "bad relative calibration", "calibration_error_bad_relative_calibration" },
};

CalibrationErrorMapping getCalibrationErrorMapping(CalibrationError eCalibrationError)
{
    static_assert(sizeof(c_calibrationErrorMapping) / sizeof(CalibrationErrorMapping) == size_t(CalibrationError::Unknown),
        "The format mapping table doesn't have the correct number of elements");

    const CalibrationErrorMapping mapping = c_calibrationErrorMapping[uint32_t(eCalibrationError)];
    ASSERT(mapping.eError == eCalibrationError, "Format mapping is invalid!");
    return mapping;
}

// 3x4 pose matrix decomposition
Pose_t::Pose_t(const vr::HmdMatrix34_t hmdMatrix)
{
    // [r] [r] [r] [t]
    // [r] [r] [r] [t]
    // [r] [r] [r] [t]
    //    where r is a 3x3 rot matrix, t is a 3 element vector
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            rot(i, j) = hmdMatrix.m[i][j];
        }
    }
    trans = Eigen::Vector3d(hmdMatrix.m[0][3], hmdMatrix.m[1][3], hmdMatrix.m[2][3]);
}

Pose_t::Pose_t(const Eigen::AffineCompact3d& transform)
{
    rot = transform.rotation();
    trans = transform.translation();
}

Pose_t::Pose_t(const vr::DriverPose_t& driverPose)
{
    // apply offsets to get worldspace pose
    Eigen::Quaterniond driverToWorldQ(
        driverPose.qWorldFromDriverRotation.w,
        driverPose.qWorldFromDriverRotation.x,
        driverPose.qWorldFromDriverRotation.y,
        driverPose.qWorldFromDriverRotation.z);
    Eigen::Vector3d driverToWorldV(
        driverPose.vecWorldFromDriverTranslation[0],
        driverPose.vecWorldFromDriverTranslation[1],
        driverPose.vecWorldFromDriverTranslation[2]);

    Eigen::Quaterniond driverRot = driverToWorldQ * Eigen::Quaterniond(driverPose.qRotation.w, driverPose.qRotation.x, driverPose.qRotation.y, driverPose.qRotation.z);

    Eigen::Vector3d driverPos = driverToWorldV + driverToWorldQ * Eigen::Vector3d(driverPose.vecPosition[0], driverPose.vecPosition[1], driverPose.vecPosition[2]);

    Eigen::AffineCompact3d xform = Eigen::Translation3d(driverPos) * driverRot;

    rot = xform.rotation();
    trans = xform.translation();
}

inline vr::HmdQuaternion_t eigenAsVrQuat(const Eigen::Quaterniond& quat)
{
    vr::HmdQuaternion_t q = {
        .w = quat.w(),
        .x = quat.x(),
        .y = quat.y(),
        .z = quat.z(),
    };
    return q;
}

inline vr::HmdVector3_t eigenAsVrVec3(const Eigen::Vector3d& trans)
{
    vr::HmdVector3_t pos = {
        .v = {
            (float)trans.x(),
            (float)trans.y(),
            (float)trans.z(),
        }
    };
    return pos;
}

inline vr::HmdVector3d_t eigenAsVrVec3d(const Eigen::Vector3d& trans)
{
    vr::HmdVector3d_t pos = {
        .v = {
            trans.x(),
            trans.y(),
            trans.z(),
        }
    };
    return pos;
}

void TrackingSystemCalibration::trackCollectedSamplesForErrorTracking()
{
    if (m_samples.empty())
        return;

    // m_sampleHistory is sort of like a ring buffer here, we use it to keep track of 5 calibrations' worth of samples, we append here
    // and keep the size constrained to keep speed and recency bias acceptable
    m_sampleHistory.insert(m_sampleHistory.end(), m_samples.begin(), m_samples.end());

    if (m_sampleHistory.size() > getMaxSampleHistorySize()) {
        size_t numElementsToRemove = m_sampleHistory.size() - getMaxSampleHistorySize();
        m_sampleHistory.erase(m_sampleHistory.begin(), m_sampleHistory.begin() + numElementsToRemove);
    }
}

CalibrationError TrackingSystemCalibration::computeCalibrationOneshot(double currentTime, bool bForceCalibration)
{
    auto startTime = std::chrono::high_resolution_clock::now();

    // @TODO: do NOT apply until we are certain this is a better calibration.

    // we clear calibration history if the calibration was invalid for a long time. this is to prevent a deadlock.
    // say im using continuous and i took my hmd off, and when i came back it recentered. the calibration history would be invalid and thus we want to invalidate it.
    if (m_lastSuccessfulCalibTime > 0.0 && (currentTime - m_lastSuccessfulCalibTime) > k_MAX_INVALID_CALIBRATION_TIME_SEC) {
        LOG_CALIB_INFO("Clearing calibration history due to old calibration data expiring.");
        m_sampleHistory.clear();
    }

    // apply samples to avoid sampling twice
    CalibrationError eCalibrationError = CalibrationError::None;
    CalibrationError eTmpCalibErr = CalibrationError::None;

    // ensure rotation is valid
    Eigen::Quaterniond computedRotation = calibrateRotation(m_samples, eTmpCalibErr);
    if (eTmpCalibErr != CalibrationError::None) {
        eCalibrationError = eTmpCalibErr;
    }

    // ensure translation is valid
    Eigen::Vector3d computedTranslation = calibrateTranslation(m_samples, computedRotation, eTmpCalibErr);
    if (eCalibrationError == CalibrationError::None && eTmpCalibErr != CalibrationError::None) {
        eCalibrationError = eTmpCalibErr;
    }

    if (isContinuousCalibration()) {
        // re-compute the rms error for the current sample set, to ensure we keep state in sync with reality
        // this handles the case of a hmd drifting over time
        // this also handles the case of recentering (eg assume quest + vive trackers, i take headset off to do something, i come back, headset auto recenters invalidating calibration so we must reject the old calibration)
        Eigen::Vector3d _posOffset_temp = Eigen::Vector3d::Zero();
        if (isContinuousCalibration() && isRelativeCalibration) {
            validateCalibration(relativeRotation, relativeTranslation, m_lastRmsError, _posOffset_temp, true);
            // also keep axis variance in sync, we want to compute reality and not the (possibly incorrect) past!
            m_lastAxisVariance = computeAxisVariance(relativeRotation, relativeTranslation, true)(1);
        } else {
            validateCalibration(calibratedRotation, calibratedTranslation, m_lastRmsError, _posOffset_temp, false);
            // also keep axis variance in sync, we want to compute reality and not the (possibly incorrect) past!
            m_lastAxisVariance = computeAxisVariance(calibratedRotation, calibratedTranslation, false)(1);
        }
    }

    double rmsError = 0.0;
    Eigen::Vector3d posOffset = Eigen::Vector3d::Zero();
    bool isValidCalibration = validateCalibration(computedRotation, computedTranslation, rmsError, posOffset, false);
    if (eCalibrationError == CalibrationError::None && !isValidCalibration) {
        eCalibrationError = CalibrationError::RmsErrorTooHigh;
    }

    if (eCalibrationError == CalibrationError::None && (isContinuousCalibration() && rmsError > m_lastRmsError)) {
        eCalibrationError = CalibrationError::WorseRmsThanLast;
    }

    double axisVariance = computeAxisVariance(computedRotation, computedTranslation, false)(1);
    if (eCalibrationError == CalibrationError::None && axisVariance < k_MAX_AXIS_VARIANCE_THRESHOLD) {
        eCalibrationError = CalibrationError::AxisVarianceTooHigh;
    }

    if (eCalibrationError == CalibrationError::None && axisVariance < m_lastAxisVariance) {
        eCalibrationError = CalibrationError::WorseAxisVarianceThanLast;
    }

    Eigen::Quaterniond computedRelativeRotation = computedRotation;
    Eigen::Vector3d computedRelativeTranslation = computedTranslation;
    bool relativeCalibrationResult = makeCalibrationLocal(computedRelativeRotation, computedRelativeTranslation);

    if (eCalibrationError == CalibrationError::None && (isContinuousCalibration() && isRelativeCalibration && !relativeCalibrationResult)) {
        eCalibrationError = CalibrationError::BadRelativeCalibration;
    }

    // @TODO: calibration metrics
    auto endTime = std::chrono::high_resolution_clock::now();
    double elapsedMs = std::chrono::duration<double, std::milli>(endTime - startTime).count();
    // a result with a number that isn't one is never used, also not when it's forced: the trackers would be gone
    const bool bFinite = computedRotation.coeffs().allFinite() && computedTranslation.allFinite();
    if (!bFinite && eCalibrationError == CalibrationError::None) {
        eCalibrationError = CalibrationError::RmsErrorTooHigh;
    }
    bool bApplied = bFinite && (eCalibrationError == CalibrationError::None || bForceCalibration);

    errorMetrics.rmsError.push(currentTime, k_METRIC_HISTORY_TIMESPAN, rmsError);
    errorMetrics.axisIndependence.push(currentTime, k_METRIC_HISTORY_TIMESPAN, axisVariance);
    errorMetrics.calibrationApplied.push(currentTime, k_METRIC_HISTORY_TIMESPAN, bApplied);
    errorMetrics.computationTime.push(currentTime, k_METRIC_HISTORY_TIMESPAN, elapsedMs);
    errorMetrics.posOffset_rmsError.push(currentTime, k_METRIC_HISTORY_TIMESPAN, posOffset);
    errorMetrics.posOffset_rawComputed.push(currentTime, k_METRIC_HISTORY_TIMESPAN, computedTranslation);
    errorMetrics.posOffset_currentCal.push(currentTime, k_METRIC_HISTORY_TIMESPAN, bApplied ? computedTranslation : calibratedTranslation);

    if (bApplied) {
        calibrationError = bForceCalibration ? CalibrationError::None : eCalibrationError;
        calibratedRotation = computedRotation;
        calibratedTranslation = computedTranslation;
        relativeRotation = computedRelativeRotation;
        relativeTranslation = computedRelativeTranslation;
        // a calibration is only valid together with the base station poses its samples were taken in
        stationReferences = isContinuousCalibration() ? std::vector<StationReference> {} : m_pendingStationReferences;
        stationMoved = false;

        m_lastRmsError = rmsError;
        m_lastAxisVariance = axisVariance;

        if (eCalibrationError == CalibrationError::None && isContinuousCalibration()) {
            trackCollectedSamplesForErrorTracking();
            m_lastSuccessfulCalibTime = currentTime;
        }

        if (bForceCalibration) {
            LOG_CALIB_INFO("Forcibly applying calibration...");
        }
        LOG_CALIB_INFO("Using new calibration RMS: {} axis var: {}", rmsError, axisVariance);
        apply();
        CalibrationManager::getInstance()->saveConfig();
    } else {
        // @TODO: propagate rejection reason to UI to provide user with feedback on how to improve calibration
        std::string calibErrString = getCalibrationErrorMapping(eCalibrationError).szLogString;
        LOG_CALIB_WARN("Rejecting calibration due to {}; RMS: {}", calibErrString, rmsError);
    }

    return eCalibrationError;
}

bool TrackingSystemCalibration::makeCalibrationLocal(Eigen::Quaterniond& rotation, Eigen::Vector3d& translation)
{
    if (isRelativeCalibration && !m_samples.empty()) {
        Sample_t& lastSample = m_samples.back();
        // take calibration as a worldspace transformation matrix; take its inverse and apply it to the last known worldspace pose of the ref device
        Eigen::Affine3d worldCalib = Eigen::Translation3d(translation) * rotation;
        Eigen::Affine3d refPose = Eigen::Translation3d(lastSample.reference.trans) * lastSample.reference.rot;
        Eigen::Affine3d targetPose = Eigen::Translation3d(lastSample.target.trans) * lastSample.target.rot;

        // We estimate C_L, a matrix mapping the tracker to it's position in HMD space relative to the HMD.
        // To do this we apply the calibration and then make it relative to the HMD.

        // T_W = C * T
        Eigen::Affine3d calibratedTarget = worldCalib * targetPose;

        // C_L = H^-1 * T_W
        Eigen::Affine3d localCalib = refPose.inverse() * calibratedTarget;

        rotation = Eigen::Quaterniond(localCalib.rotation());
        translation = localCalib.translation();

        Eigen::Vector3d euler = rotation.toRotationMatrix().canonicalEulerAngles(2, 1, 0) * (180.0 / EIGEN_PI);
        LOG_CALIB_INFO("Converted to local space. rotation (deg): yaw={:.2f} pitch={:.2f} roll={:.2f} ; translation (cm): x={:.2f} y={:.2f} z={:.2f}",
            euler[0], euler[1], euler[2],
            translation[0] * 100.0, translation[1] * 100.0, translation[2] * 100.0);
        return true;
    }
    return false;
}

Pose_t TrackingSystemCalibration::applyTransform(const Pose_t& originalPose, const Eigen::AffineCompact3d& transform) const
{
    Pose_t pose(originalPose);
    pose.rot = transform.rotation() * pose.rot;
    pose.trans = transform * pose.trans;
    return pose;
}

double TrackingSystemCalibration::retargetingErrorRMS(const Eigen::Vector3d& hmdToTargetPos, const Eigen::AffineCompact3d& calibration) const
{
    double errorAccum = 0;
    int sampleCount = 0;

    // we accumulate samples for the sample history + these samples, to hopefully have a trustworthy error term
    for (auto& sample : m_sampleHistory) {
        if (!sample.isPoseValid)
            continue;

        // Apply transformation
        const auto updatedPose = applyTransform(sample.target, calibration);

        const Eigen::Vector3d hmdPoseSpace = sample.reference.rot * hmdToTargetPos + sample.reference.trans;

        // Compute error term
        double error = (updatedPose.trans - hmdPoseSpace).squaredNorm();
        errorAccum += error;
        sampleCount++;
    }

    for (auto& sample : m_samples) {
        if (!sample.isPoseValid)
            continue;

        // Apply transformation
        const auto updatedPose = applyTransform(sample.target, calibration);

        const Eigen::Vector3d hmdPoseSpace = sample.reference.rot * hmdToTargetPos + sample.reference.trans;

        // Compute error term
        double error = (updatedPose.trans - hmdPoseSpace).squaredNorm();
        errorAccum += error;
        sampleCount++;
    }

    return sqrt(errorAccum / sampleCount);
}

Eigen::Vector3d TrackingSystemCalibration::computeRefToTargetOffset(const Eigen::AffineCompact3d& calibration) const
{
    Eigen::Vector3d accum = Eigen::Vector3d::Zero();
    int sampleCount = 0;

    // we accumulate samples for the sample history + these samples, to hopefully have a trustworthy error term
    for (auto& sample : m_sampleHistory) {
        if (!sample.isPoseValid)
            continue;

        // Apply transformation
        const auto updatedPose = applyTransform(sample.target, calibration);

        // Now move the transform from world to HMD space
        const auto hmdOriginPos = updatedPose.trans - sample.reference.trans;
        const auto hmdSpace = sample.reference.rot.inverse() * hmdOriginPos;

        accum += hmdSpace;
        sampleCount++;
    }

    for (auto& sample : m_samples) {
        if (!sample.isPoseValid)
            continue;

        // Apply transformation
        const auto updatedPose = applyTransform(sample.target, calibration);

        // Now move the transform from world to HMD space
        const auto hmdOriginPos = updatedPose.trans - sample.reference.trans;
        const auto hmdSpace = sample.reference.rot.inverse() * hmdOriginPos;

        accum += hmdSpace;
        sampleCount++;
    }

    accum /= sampleCount;

    return accum;
}

// taken from legacy codebase
Eigen::Vector4d TrackingSystemCalibration::computeAxisVariance(const Eigen::Quaterniond& rotation, const Eigen::Vector3d& translation, bool isRelativeCalibration) const
{
    // We want to determine if the user rotated in enough axis to find a unique solution.
    // It's sufficient to rotate in two axis - this is because once we constrain the mapping
    // of those two orthogonal basis vectors, the third is determined by the cross product of
    // those two basis vectors. So, the question we then have to answer is - after accounting for
    // translational movement of the HMD itself, are we too close to having only moved on a plane?

    // To determine this, we perform primary component analysis on the rotation quaternions themselves.
    // Since an angle axis quaternion is defined as the sum of Qidentity*cos(angle/2) + Qaxis*sin(angle/2),
    // we expect that rotations around a single axis will have two primary components: One corresponding
    // to the identity component, and one to the axis component. Thus, we check the variance (eigenvalue) of
    // the third primary component to see if we've moved in two axis.
    Eigen::Affine3d calibration = Eigen::Translation3d(translation) * rotation;

    // recompute world space calibration from relative calibration
    if (isRelativeCalibration) {
        Eigen::Vector3d sampleCalibTrans = Eigen::Vector3d::Zero();
        Eigen::Quaterniond sampleCalibRot = Eigen::Quaterniond::Identity();
        size_t validCount = 0;

        for (auto& sample : m_samples) {
            if (!sample.isPoseValid)
                continue;

            // compute H' and T'
            Eigen::Affine3d refWorldNow = Eigen::Translation3d(sample.reference.trans) * sample.reference.rot;
            Eigen::Affine3d targetWorldNow = Eigen::Translation3d(sample.target.trans) * sample.target.rot;

            // T_H = H' * C_L
            Eigen::Affine3d expectedTargetWorld = refWorldNow * calibration;

            // C' = T_H * (T')^-1
            Eigen::Affine3d worldCalib = expectedTargetWorld * targetWorldNow.inverse();

            // averaging
            sampleCalibTrans += worldCalib.translation();
            Eigen::Quaterniond q(worldCalib.linear());
            if (validCount == 0) {
                sampleCalibRot = q;
            } else {
                sampleCalibRot = sampleCalibRot.slerp(1.0 / (validCount + 1), q);
            }
            validCount++;
        }

        if (validCount > 0) {
            calibration = Eigen::Translation3d(sampleCalibTrans / static_cast<double>(validCount)) * sampleCalibRot;
        }
    }

    std::vector<Eigen::Vector4d> points;
    points.reserve(m_samples.size());

    Eigen::Vector4d mean = Eigen::Vector4d::Zero();

    for (auto& sample : m_samples) {
        if (!sample.isPoseValid)
            continue;

        const auto updatedTarget = applyTransform(sample.target, calibration);

        auto q = Eigen::Quaterniond(updatedTarget.rot);
        Eigen::Vector4d point(q.w(), q.x(), q.y(), q.z());
        // ensure consistent sign
        if (!points.empty() && point.dot(points.front()) < 0.0) {
            point = -point;
        }
        mean += point;

        points.push_back(point);
    }
    mean /= (double)points.size();

    // Compute covariance matrix
    Eigen::Matrix4d covMatrix = Eigen::Matrix4d::Zero();

    for (auto& point : points) {
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                covMatrix(i, j) += (point(i) - mean(i)) * (point(j) - mean(j));
            }
        }
    }
    covMatrix /= (double)points.size();

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver;
    solver.compute(covMatrix);

    return solver.eigenvalues();
}

bool TrackingSystemCalibration::validateCalibration(const Eigen::Quaterniond& rotation, const Eigen::Vector3d& translation, double& rmsError, Eigen::Vector3d& posOffset, bool isRelative)
{
    bool ok = true;

    Eigen::Affine3d calibrationMatrix = Eigen::Translation3d(translation) * rotation;

    // recompute world space calibration from relative calibration
    if (isRelative) {
        Eigen::Vector3d sampleCalibTrans = Eigen::Vector3d::Zero();
        Eigen::Quaterniond sampleCalibRot = Eigen::Quaterniond::Identity();
        size_t validCount = 0;

        for (auto& sample : m_samples) {
            if (!sample.isPoseValid)
                continue;

            // compute H' and T'
            Eigen::Affine3d refWorldNow = Eigen::Translation3d(sample.reference.trans) * sample.reference.rot;
            Eigen::Affine3d targetWorldNow = Eigen::Translation3d(sample.target.trans) * sample.target.rot;

            // T_H = H' * C_L
            Eigen::Affine3d expectedTargetWorld = refWorldNow * calibrationMatrix;

            // C' = T_H * (T')^-1
            Eigen::Affine3d worldCalib = expectedTargetWorld * targetWorldNow.inverse();

            // averaging
            sampleCalibTrans += worldCalib.translation();
            Eigen::Quaterniond q(worldCalib.linear());
            if (validCount == 0) {
                sampleCalibRot = q;
            } else {
                sampleCalibRot = sampleCalibRot.slerp(1.0 / (validCount + 1), q);
            }
            validCount++;
        }

        if (validCount > 0) {
            calibrationMatrix = Eigen::Translation3d(sampleCalibTrans / static_cast<double>(validCount)) * sampleCalibRot;
        }
    }

    posOffset = computeRefToTargetOffset(calibrationMatrix);
    rmsError = retargetingErrorRMS(posOffset, calibrationMatrix);
    if (rmsError > k_MAX_RETARGETING_RMS_ERROR_THRESHOLD)
        ok = false;

    return ok;
}

void TrackingSystemCalibration::updateLiveMetrics(double currentTime)
{
    if (m_samples.size() < 2 || (currentTime - m_lastLiveMetricTime) < k_LIVE_METRIC_INTERVAL_SEC)
        return;
    m_lastLiveMetricTime = currentTime;

    double rmsError = 0.0;
    Eigen::Vector3d posOffset = Eigen::Vector3d::Zero();
    double axisVariance = 0.0;
    if (isContinuousCalibration() && isRelativeCalibration) {
        validateCalibration(relativeRotation, relativeTranslation, rmsError, posOffset, true);
        axisVariance = computeAxisVariance(relativeRotation, relativeTranslation, true)(1);
    } else {
        validateCalibration(calibratedRotation, calibratedTranslation, rmsError, posOffset, false);
        axisVariance = computeAxisVariance(calibratedRotation, calibratedTranslation, false)(1);
    }

    errorMetrics.rmsError.push(currentTime, k_METRIC_HISTORY_TIMESPAN, rmsError);
    errorMetrics.axisIndependence.push(currentTime, k_METRIC_HISTORY_TIMESPAN, axisVariance);
    errorMetrics.posOffset_rmsError.push(currentTime, k_METRIC_HISTORY_TIMESPAN, posOffset);
}

bool TrackingSystemCalibration::isDeviceTracking(const CalibrationDevice& device) const
{
    if (device.deviceId >= vr::k_unMaxTrackedDeviceCount)
        return false;
    const auto& pose = CalibrationManager::getInstance()->m_poses[device.deviceId];
    return VRState::getInstance()->getVrDevice(device.deviceId).bIsConnected && pose.poseIsValid && pose.result == vr::ETrackingResult::TrackingResult_Running_OK;
}

CalibrationStopReason TrackingSystemCalibration::whyItFailed(const CalibrationError error) const
{
    // how far each device turned in total
    double referenceTurned = 0.0, targetTurned = 0.0;
    for (size_t i = 1; i < m_samples.size(); i++) {
        referenceTurned += Eigen::AngleAxisd(m_samples[i].reference.rot * m_samples[i - 1].reference.rot.transpose()).angle();
        targetTurned += Eigen::AngleAxisd(m_samples[i].target.rot * m_samples[i - 1].target.rot.transpose()).angle();
    }
    if (std::max(referenceTurned, targetTurned) > k_FAILED_MIN_TURN_RAD) {
        if (targetTurned < k_FAILED_BARELY_MOVED_RATIO * referenceTurned)
            return CalibrationStopReason::TargetNotMoving;
        if (referenceTurned < k_FAILED_BARELY_MOVED_RATIO * targetTurned)
            return CalibrationStopReason::ReferenceNotMoving;
    }
    return error == CalibrationError::RmsErrorTooHigh ? CalibrationStopReason::NotMovingTogether : CalibrationStopReason::NotEnoughTurning;
}

void TrackingSystemCalibration::stopNotTracking()
{
    // blame the reference only if the target is fine, the target is the usual culprit
    stopReason = isDeviceTracking(targetDevice) ? CalibrationStopReason::ReferenceNotTracking : CalibrationStopReason::TargetNotTracking;
    state = CalibrationState::NONE;
    wantedUpdateInterval = 1.0;
    m_samples.clear();
    LOG_CALIB_WARN("Stopping calibration, the {} device isn't tracking", stopReason == CalibrationStopReason::TargetNotTracking ? "target" : "reference");
}

Sample_t TrackingSystemCalibration::collectSample(double currentTime) const
{
    vr::DriverPose_t reference, target;
    reference.poseIsValid = false;
    target.poseIsValid = false;

    bool bIsTrackingOk = true;

    if (referenceDevice.deviceId < vr::k_unMaxTrackedDeviceCount) {
        bool actuallyConnected = VRState::getInstance()->getVrDevice(referenceDevice.deviceId).bIsConnected;
        reference = CalibrationManager::getInstance()->m_poses[this->referenceDevice.deviceId];
        if (!(actuallyConnected && reference.poseIsValid && reference.result == vr::ETrackingResult::TrackingResult_Running_OK)) {
            // dont spam logs
            if (actuallyConnected) {
                LOG_CALIB_WARN("Reference device is not tracking");
            }
            bIsTrackingOk = false;
        }
    } else {
        bIsTrackingOk = false;
    }
    if (targetDevice.deviceId < vr::k_unMaxTrackedDeviceCount) {
        bool actuallyConnected = VRState::getInstance()->getVrDevice(targetDevice.deviceId).bIsConnected;
        target = CalibrationManager::getInstance()->m_poses[this->targetDevice.deviceId];
        if (!(actuallyConnected && target.poseIsValid && target.result == vr::ETrackingResult::TrackingResult_Running_OK)) {
            // dont spam logs
            if (actuallyConnected) {
                LOG_CALIB_WARN("Target device is not tracking");
            }
            bIsTrackingOk = false;
        }
    } else {
        bIsTrackingOk = false;
    }

    // sample in the same frame the driver will apply the calibration in
    const bool holdPending = isCalibrating() && !m_pendingStationReferences.empty();
    if (bIsTrackingOk && (holdPending || (!isCalibrating() && isStationHoldActive()))) {
        std::vector<station_hold::Frame> frames;
        for (const auto& station : holdPending ? m_pendingStationReferences : stationReferences)
            frames.push_back(station.frame);
        station_hold::holdPose(target, frames.data(), frames.size());
    }

    if (!bIsTrackingOk) {
        return Sample_t { .isPoseValid = bIsTrackingOk };
    }

    return Sample_t {
        .reference = Pose_t(reference),
        .target = Pose_t(target),
        .timestamp = currentTime,
        .isPoseValid = bIsTrackingOk
    };
}

std::vector<StationReference> TrackingSystemCalibration::captureStationReferences() const
{
    std::vector<StationReference> result;
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount && result.size() < ipc::protocol::k_unMaxHeldStations; i++) {
        const auto& device = VRState::getInstance()->getVrDevice(i);
        if (device.eDeviceClass != vr::TrackedDeviceClass_TrackingReference || !device.bIsConnected || device.szTrackingSystemId != targetDevice.trackingSystem)
            continue;
        StationReference station;
        station.serial = device.szSerial;
        if (!readStationFrame(i, station.frame))
            continue;
        LOG_CALIB_INFO("Base station {} is at x={:.3f} y={:.3f} z={:.3f}", station.serial, station.frame.pos.x(), station.frame.pos.y(), station.frame.pos.z());
        result.push_back(station);
    }

    // keep the station that sees the target where it is, and place the others relative to it
    station_hold::Frame targetFrame;
    if (targetDevice.deviceId < vr::k_unMaxTrackedDeviceCount && readStationFrame(targetDevice.deviceId, targetFrame)) {
        std::vector<station_hold::Frame> frames;
        for (const auto& station : result)
            frames.push_back(station.frame);
        const int anchor = station_hold::matchStation(targetFrame, frames.data(), frames.size());
        if (anchor != station_hold::k_NO_MATCH)
            CalibrationManager::getInstance()->alignStations(result, (size_t)anchor);
    }
    return result;
}

bool TrackingSystemCalibration::checkAndUpdateWorldFromDriver(const CalibrationDevice& device, Eigen::Quaterniond& lastRot, Eigen::Vector3d& lastTrans, std::string& lastStation, Eigen::AffineCompact3d& outDelta) const
{
    if (device.deviceId >= vr::k_unMaxTrackedDeviceCount)
        return false;

    const auto& pose = CalibrationManager::getInstance()->m_poses[device.deviceId];
    bool actuallyConnected = VRState::getInstance()->getVrDevice(device.deviceId).bIsConnected;
    if (!actuallyConnected || !pose.poseIsValid || pose.result != vr::ETrackingResult::TrackingResult_Running_OK)
        return false;

    Eigen::Quaterniond curRot(pose.qWorldFromDriverRotation.w, pose.qWorldFromDriverRotation.x, pose.qWorldFromDriverRotation.y, pose.qWorldFromDriverRotation.z);
    Eigen::Vector3d curTrans(pose.vecWorldFromDriverTranslation[0], pose.vecWorldFromDriverTranslation[1], pose.vecWorldFromDriverTranslation[2]);

    // every base station has its own world-from-driver, so a tracker that is now measured from another one gets a very
    // different one, although nothing moved
    const bool usesBaseStations = device.trackingSystem == "lighthouse";

    if (lastTrans.hasNaN()) {
        lastRot = curRot;
        lastTrans = curTrans;
        lastStation = usesBaseStations ? findStationOf(device) : std::string {};
        return false;
    }

    double angleDelta = curRot.angularDistance(lastRot);
    double posDelta = (curTrans - lastTrans).norm();
    bool changed = (angleDelta > k_PLAYSPACE_JUMP_WORLD_FROM_DRIVER_ANGLE_THRESHOLD_RAD) ||
        (posDelta > k_PLAYSPACE_JUMP_WORLD_FROM_DRIVER_POS_THRESHOLD_METERS);

    if (changed) {
        Eigen::AffineCompact3d oldWFD = Eigen::Translation3d(lastTrans) * lastRot;
        Eigen::AffineCompact3d newWFD = Eigen::Translation3d(curTrans) * curRot;
        outDelta = newWFD * oldWFD.inverse();
        if (usesBaseStations) {
            const std::string station = findStationOf(device);
            // The station can't be told for a moment, for example while SteamVR moves the stations after the tracker.
            // Keep what was there and look again, so that a real jump isn't lost
            if (station.empty() && !lastStation.empty())
                return false;
            // if it could never be told there's nothing to compare, and it counts as a jump like in the original
            if (!station.empty())
                changed = station == lastStation;
            lastStation = station;
        }
    } else if (usesBaseStations && lastStation.empty()) {
        lastStation = findStationOf(device);
    }

    lastRot = curRot;
    lastTrans = curTrans;
    return changed;
}

bool TrackingSystemCalibration::checkWorldFromDriverJump()
{
    Eigen::AffineCompact3d deltaRef = Eigen::AffineCompact3d::Identity();
    Eigen::AffineCompact3d deltaTarget = Eigen::AffineCompact3d::Identity();

    bool refChanged = checkAndUpdateWorldFromDriver(referenceDevice, m_lastRefWorldFromDriverRot, m_lastRefWorldFromDriverTrans, m_lastRefStation, deltaRef);
    bool targetChanged = checkAndUpdateWorldFromDriver(targetDevice, m_lastTargetWorldFromDriverRot, m_lastTargetWorldFromDriverTrans, m_lastTargetStation, deltaTarget);

    if (!refChanged && !targetChanged) {
        return false;
    }
    if (refChanged && targetChanged) {
        // both tracking systems changed together, so attempting to recover calibration will simply break the calibration catastrophically!
        return false;
    }

    LOG_CALIB_WARN("Detected tracking discontinuity (ref={} target={}), attempting to recover calibration...", refChanged, targetChanged);
    if (refChanged) {
        Eigen::Vector3d trans = deltaRef.translation();
        Eigen::Vector3d euler = deltaRef.rotation().canonicalEulerAngles(2, 1, 0) * (180.0 / EIGEN_PI);
        LOG_CALIB_WARN("  Ref change: pos x={:.2f} y={:.2f} z={:.2f}  rot yaw={:.2f} pitch={:.2f} roll={:.2f}", trans.x(), trans.y(), trans.z(), euler[0], euler[1], euler[2]);
    }
    if (targetChanged) {
        Eigen::Vector3d trans = deltaTarget.translation();
        Eigen::Vector3d euler = deltaTarget.rotation().canonicalEulerAngles(2, 1, 0) * (180.0 / EIGEN_PI);
        LOG_CALIB_WARN("  Tgt change: pos x={:.2f} y={:.2f} z={:.2f}  rot yaw={:.2f} pitch={:.2f} roll={:.2f}", trans.x(), trans.y(), trans.z(), euler[0], euler[1], euler[2]);
    }

    // clear sample data as it'll have invalid data since we detected this discontinuity
    m_sampleHistory.clear();
    m_samples.clear();
    m_lastRmsError = INFINITY;
    m_lastAxisVariance = 0.0;

    // attempt to recover the calibration so that the user doesn't notice
    Eigen::AffineCompact3d calib = Eigen::Translation3d(calibratedTranslation) * calibratedRotation;
    if (targetChanged) {
        calib = calib * deltaTarget.inverse();
    }
    if (refChanged) {
        calib = deltaRef * calib;
    }

    calibratedRotation = Eigen::Quaterniond(calib.rotation()).normalized();
    calibratedTranslation = calib.translation();

    // update relative calibration
    Eigen::Quaterniond computedRelativeRotation = calibratedRotation;
    Eigen::Vector3d computedRelativeTranslation = calibratedTranslation;
    bool relativeCalibrationResult = makeCalibrationLocal(computedRelativeRotation, computedRelativeTranslation);
    // the samples were just cleared, so this normally can't be converted. a jump of either tracking system doesn't change
    // the relative calibration, so the current one stays right
    if (relativeCalibrationResult) {
        relativeRotation = computedRelativeRotation;
        relativeTranslation = computedRelativeTranslation;
    }

    return true;
}

void TrackingSystemCalibration::init()
{
    m_samples.reserve((size_t)CalibrationSpeed::VERY_SLOW);
}

void TrackingSystemCalibration::reset()
{
    LOG_CALIB_INFO("Resetting calibration...");
    m_samples.clear();
    m_sampleHistory.clear();

    m_lastRmsError = INFINITY;
    m_lastAxisVariance = 0.0;
    m_lastSuccessfulCalibTime = 0.0;

    m_lastRefWorldFromDriverTrans = Eigen::Vector3d::Constant(NAN);
    m_lastTargetWorldFromDriverTrans = Eigen::Vector3d::Constant(NAN);

    m_shouldForceCalibrateNextTime = true;
}

void TrackingSystemCalibration::clearCurrentCalibration()
{
    LOG_CALIB_INFO("Clearing calibration to identity...");
    
    // tell the driver that we have an identity pose
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        const auto& device = VRState::getInstance()->getVrDevice(i);
        if (device.eDeviceClass != vr::TrackedDeviceClass_Invalid) {
            // all of them, as another tracking system may have been selected since it was calibrated
            resetCalibrationForDevice(i);
        }
    }

    calibrationError = CalibrationError::Unknown;
    calibratedRotation = Eigen::Quaterniond::Identity();
    calibratedTranslation = Eigen::Vector3d::Zero();
    calibratedScale = 1.0;
    relativeRotation = Eigen::Quaterniond::Identity();
    relativeTranslation = Eigen::Vector3d::Zero();
    stationReferences.clear();
    stationMoved = false;

    // commit it to show the user that the current calibration got nuked
    apply();
    // every device was reset, so another tracking system with its own calibration gets that one back
    CalibrationManager::getInstance()->apply();
    CalibrationManager::getInstance()->saveConfig();
}

void TrackingSystemCalibration::start()
{
    reset();
    state = CalibrationState::START;
    stopReason = CalibrationStopReason::None;
    m_lastBothTrackingTime = NAN;
    wantedUpdateInterval = 0.0;
    assignTarget(referenceDevice);
    assignTarget(targetDevice);

    if (auto* pReentryLogger = reentry::ReentryLogger::getInstance())
        pReentryLogger->onCalibrationStarted();

    m_pendingStationReferences = holdBaseStations ? captureStationReferences() : std::vector<StationReference> {};
    if (holdBaseStations && m_pendingStationReferences.empty()) {
        LOG_CALIB_WARN("No base stations are tracking, so this calibration can't hold them still");
    }

    // update state
    const auto& hmdDevice = VRState::getInstance()->getVrDevice(vr::k_unTrackedDeviceIndex_Hmd);
    hmdIsInReferenceTrackingSystem = hmdDevice.szTrackingSystemId == referenceDevice.trackingSystem;
}

void TrackingSystemCalibration::startContinuous()
{
    reset();
    state = CalibrationState::CONTINUOUS_IDLE;
    stopReason = CalibrationStopReason::None;
    wantedUpdateInterval = 0.0;
    assignTarget(referenceDevice);
    assignTarget(targetDevice);

    // update state
    const auto& hmdDevice = VRState::getInstance()->getVrDevice(vr::k_unTrackedDeviceIndex_Hmd);
    hmdIsInReferenceTrackingSystem = hmdDevice.szTrackingSystemId == referenceDevice.trackingSystem;
}

bool TrackingSystemCalibration::isSampleVariedEnough(const Sample_t& newSample)
{
    if (!enforceMinimumRotationVariance || m_samples.empty())
        return true;

    // reject similar rotations
    const Eigen::Quaterniond newSampleRotation(newSample.reference.rot);
    const double duplicateAngleRadians = k_ROTATION_VARIANCE_DUPLICATE_DEGREES * (M_PI / 180.0);
    // angle between rotations = 2 * acos(|dot|) so we compare dot against cos(angle / 2)
    const double minimumQuaternionDot = cos(duplicateAngleRadians * 0.5);

    int nearbySampleCount = 0;
    for (const Sample_t& existingSample : m_samples) {
        const Eigen::Quaterniond existingSampleRotation(existingSample.reference.rot);

        if (abs(newSampleRotation.dot(existingSampleRotation)) > minimumQuaternionDot) {
            nearbySampleCount++;
            if (nearbySampleCount >= k_ROTATION_VARIANCE_MAX_DUPLICATES)
                return false;
        }
    }
    return true;
}

void TrackingSystemCalibration::calibrationTick(const double currentTime)
{
    if (!vr::VRSystem())
        return;

    if ((currentTime - m_lastTick) < (1.0 / k_TICK_RATE_HZ))
        return;

    // the devices from before don't have to be tracking for this
    if (state == CalibrationState::AUTO_DETECT_DEVICES_STANDARD || state == CalibrationState::AUTO_DETECT_DEVICES_CONTINUOUS) {
        if (detectCorrelatingDevices(currentTime)) {
            state = state == CalibrationState::AUTO_DETECT_DEVICES_STANDARD ? CalibrationState::NONE : CalibrationState::CONTINUOUS_IDLE;
            wantedUpdateInterval = 1.0;
        }
        m_lastTick = currentTime;
        return;
    }

    // don't sit at the same progress forever when a device isn't tracking
    const bool stopWhenStuck = ConfigurationManager::getInstance()->getConfiguration()->stop_stuck_calibrations;
    if (stopWhenStuck && isCalibrating()) {
        if (isnan(m_lastBothTrackingTime)) {
            m_lastBothTrackingTime = currentTime;
        } else if (currentTime - m_lastBothTrackingTime >= k_CALIBRATION_NOT_TRACKING_TIMEOUT_SEC) {
            stopNotTracking();
            return;
        }
    }

    // original code checks hmd specifically, we should check that the hmd and ref arent at 0 0 0
    // check that ref is not at origin
    if (hmdIsInReferenceTrackingSystem) {
        if (targetDevice.deviceId < vr::k_unMaxTrackedDeviceCount) {
            auto targetPose = CalibrationManager::getInstance()->m_poses[targetDevice.deviceId].vecPosition;
            if ((targetPose[0] == 0.0 && targetPose[1] == 0.0 && targetPose[2] == 0.0) || (m_xTargetPrev == targetPose[0] && m_yTargetPrev == targetPose[1] && m_zTargetPrev == targetPose[2])) {
                if (state != CalibrationState::NONE && currentTime - m_lastNotTrackingTargetWarnTime >= k_WARN_DEVICE_NOT_TRACKING_INTERVAL_SEC) {
                    LOG_CALIB_WARN("Target device tracking didn't update, skipping update");
                    m_lastNotTrackingTargetWarnTime = currentTime;
                }
                return;
            }
        }
        if (referenceDevice.deviceId < vr::k_unMaxTrackedDeviceCount) {
            auto refPose = CalibrationManager::getInstance()->m_poses[referenceDevice.deviceId].vecPosition;
            if ((refPose[0] == 0.0 && refPose[1] == 0.0 && refPose[2] == 0.0) || (m_xRefPrev == refPose[0] && m_yRefPrev == refPose[1] && m_zRefPrev == refPose[2])) {
                if (state != CalibrationState::NONE && currentTime - m_lastNotTrackingRefWarnTime >= k_WARN_DEVICE_NOT_TRACKING_INTERVAL_SEC) {
                    LOG_CALIB_WARN("Reference device tracking didn't update, skipping update");
                    m_lastNotTrackingRefWarnTime = currentTime;
                }
                return;
            }
        }
    }

    // only counts when the positions above changed too, as a device can report a frozen pose as valid
    if (isCalibrating() && isDeviceTracking(referenceDevice) && isDeviceTracking(targetDevice)) {
        m_lastBothTrackingTime = currentTime;
    }

    // detect playspace jumps and try auto-correcting for it.
    if (autoFixPlayspaceJumps && !holdBaseStations) {
        if (checkWorldFromDriverJump()) {
            apply();
        }
    }

    if (hmdIsInReferenceTrackingSystem) {
        if (targetDevice.deviceId < vr::k_unMaxTrackedDeviceCount) {
            auto targetPose = CalibrationManager::getInstance()->m_poses[targetDevice.deviceId].vecPosition;
            m_xTargetPrev = targetPose[0];
            m_yTargetPrev = targetPose[1];
            m_zTargetPrev = targetPose[2];
        }
        if (referenceDevice.deviceId < vr::k_unMaxTrackedDeviceCount) {
            auto refPose = CalibrationManager::getInstance()->m_poses[referenceDevice.deviceId].vecPosition;
            m_xRefPrev = refPose[0];
            m_yRefPrev = refPose[1];
            m_zRefPrev = refPose[2];
        }
    }

    m_lastTick = currentTime;

    if (state == CalibrationState::CONTINUOUS_IDLE) {
        wantedUpdateInterval = 1.0;
        if ((currentTime - m_lastScan) >= 1.0) {
            assignTarget(referenceDevice);
            assignTarget(targetDevice);
            const auto& hmdDevice = VRState::getInstance()->getVrDevice(vr::k_unTrackedDeviceIndex_Hmd);
            hmdIsInReferenceTrackingSystem = hmdDevice.szTrackingSystemId == referenceDevice.trackingSystem;
            m_lastScan = currentTime;
        }
    }

    if (state == CalibrationState::NONE) {
        wantedUpdateInterval = 1.0;
        if ((currentTime - m_lastScan) >= 1.0) {
            assignTarget(referenceDevice);
            assignTarget(targetDevice);
            m_lastScan = currentTime;
        }
        return;
    }

    if (state == CalibrationState::EDITING) {
        wantedUpdateInterval = 0.1;
        if ((currentTime - m_lastScan) >= 0.1) {
            assignTarget(referenceDevice);
            assignTarget(targetDevice);
            m_lastScan = currentTime;
        }
        return;
    }

    if (state == CalibrationState::START || state == CalibrationState::CONTINUOUS_IDLE) {
        bool ok = true;

        bool bLogCalibrationState = false;

        if (currentTime - m_lastNoDevicesWarnTime >= k_WARN_DEVICE_NOT_TRACKING_INTERVAL_SEC) {
            if (state == CalibrationState::CONTINUOUS_IDLE) {
                LOG_CALIB_INFO("Beginning continuous calibration...");
            } else {
                LOG_CALIB_INFO("Beginning calibration...");
            }
            LOG_CALIB_INFO("  Reference device: ID: {}, tracking system: {}, model: {} serial: {}", referenceDevice.deviceId, referenceDevice.trackingSystem, referenceDevice.deviceModel, referenceDevice.deviceSerialNumber);
            LOG_CALIB_INFO("  Target device: ID: {}, tracking system: {}, model: {} serial: {}", targetDevice.deviceId, targetDevice.trackingSystem, targetDevice.deviceModel, targetDevice.deviceSerialNumber);
            m_lastNoDevicesWarnTime = currentTime;
            bLogCalibrationState = true;
        }

        if (referenceDevice.deviceId >= vr::k_unMaxTrackedDeviceCount) {
            if (bLogCalibrationState) {
                LOG_CALIB_ERROR("Missing reference device");
            }
            ok = false;
        }
        if (targetDevice.deviceId >= vr::k_unMaxTrackedDeviceCount) {
            if (bLogCalibrationState) {
                LOG_CALIB_ERROR("Missing target device");
            }
            ok = false;
        }

        Sample_t sample = collectSample(currentTime);
        if (!sample.isPoseValid) {
            ok = false;
        }

        if (!ok) {
            if (state == CalibrationState::START) {
                if (stopWhenStuck)
                    stopNotTracking();
                else
                    state = CalibrationState::NONE;
                wantedUpdateInterval = 1.0;
            }
            if (bLogCalibrationState) {
                LOG_CALIB_ERROR("Aborting calibration!");
            }
            return;
        }

        if (state == CalibrationState::CONTINUOUS_IDLE) {
            state = CalibrationState::CONTINUOUS;
            LOG_CALIB_INFO("Starting continuous calibration...");
        } else {
            state = CalibrationState::SAMPLE;
            LOG_CALIB_INFO("Starting calibration...");
        }
        wantedUpdateInterval = 0.0;

        return;
    }

    // prevent overfitting with possibly poor data
    if (m_samples.size() < getSampleCount()) {
        auto sample = collectSample(currentTime);
        if (sample.isPoseValid && isSampleVariedEnough(sample)) {
            // we want to completely ignore poor samples during calibration
            m_samples.push_back(sample);

            // metrics: velocity
            // magnitude of velocity of ref and tgt
            if (m_samples.size() >= 2) {
                const Sample_t& currentFrame = m_samples.back();
                size_t stride = std::min(static_cast<size_t>(10), m_samples.size() - 1);
                const Sample_t& previousFrame = m_samples[m_samples.size() - 1 - stride];
                double dt = currentFrame.timestamp - previousFrame.timestamp;

                // epsilon
                if (dt > 1e-5) {
                    Eigen::Vector3d refDeltaTrans = currentFrame.reference.trans - previousFrame.reference.trans;
                    double refVelocityMag = refDeltaTrans.norm() / dt;
                    Eigen::Vector3d tgtDeltaTrans = currentFrame.target.trans - previousFrame.target.trans;
                    double tgtVelocityMag = tgtDeltaTrans.norm() / dt;
                    errorMetrics.pose_ref_velocity_mag.push(currentTime, k_METRIC_HISTORY_TIMESPAN, refVelocityMag);
                    errorMetrics.pose_tgt_velocity_mag.push(currentTime, k_METRIC_HISTORY_TIMESPAN, tgtVelocityMag);
                }
            }
        }

        updateLiveMetrics(currentTime);
    }

    if (m_samples.size() >= getSampleCount()) {
        switch (state) {
        case CalibrationState::SAMPLE: {
            // a bad result would replace a calibration that works
            const CalibrationError error = computeCalibrationOneshot(currentTime, false);
            if (error == CalibrationError::None) {
                LOG_CALIB_INFO("Finished standard calibration, profile saved");
            } else {
                stopReason = whyItFailed(error);
                LOG_CALIB_WARN("The calibration failed, {}", isValidCalibration() ? "keeping the previous one" : "there is no previous one to keep");
            }

            state = CalibrationState::NONE;
            wantedUpdateInterval = 1.0;
            break;
        }
        case CalibrationState::CONTINUOUS: {
            if (computeCalibrationOneshot(currentTime, m_shouldForceCalibrateNextTime) == CalibrationError::None) {
                LOG_CALIB_INFO("Finished continuous calibration, profile saved");
            }

            // clear half the samples for the next calibration
            size_t dwEraseSampleSize = getSampleCount() / 2;
            m_samples.erase(m_samples.begin(), m_samples.begin() + dwEraseSampleSize);

            // state should remain as continuous
            m_shouldForceCalibrateNextTime = false;
            break;
        }
        default:
            break;
        }
    }
}

void TrackingSystemCalibration::assignTarget(CalibrationDevice& device)
{
    // prevent stale state, check if the device is valid and wasnt disconnected, else reset and find it again (may not work!)
    if (device.deviceId < vr::k_unMaxTrackedDeviceCount) {
        const auto& currentDev = VRState::getInstance()->getVrDevice(device.deviceId);

        if (!currentDev.bIsConnected || (!device.deviceSerialNumber.empty() && currentDev.szSerial != device.deviceSerialNumber)) {
            device.deviceId = vr::k_unTrackedDeviceIndexInvalid;
        }
    }

    if (device.deviceId == vr::k_unTrackedDeviceIndexInvalid) {
        auto theDevice = VRState::getInstance()->findVrDevice(device.trackingSystem, device.deviceModel, device.deviceSerialNumber);
        if (theDevice.bIsConnected && theDevice.dwDeviceIndex < vr::k_unMaxTrackedDeviceCount) {
            LOG_CALIB_INFO("Assigning device from tracking system {}; model: {} SN: ({})...", device.trackingSystem, device.deviceModel, device.deviceSerialNumber);
            device.deviceId = theDevice.dwDeviceIndex;
        }
    }
}

void TrackingSystemCalibration::tryAssigningTargets()
{
    if (!devicesAreValid()) {
        // successfully loaded calibration; update runtime state
        const auto& hmdDevice = VRState::getInstance()->getVrDevice(vr::k_unTrackedDeviceIndex_Hmd);

        assignTarget(referenceDevice);
        assignTarget(targetDevice);

        // update state
        hmdIsInReferenceTrackingSystem = hmdDevice.szTrackingSystemId == referenceDevice.trackingSystem;
    } else if (ConfigurationManager::getInstance()->getConfiguration()->wait_for_late_devices && !referenceDevice.trackingSystem.empty() && VRState::getInstance()->getVrDevice(vr::k_unTrackedDeviceIndex_Hmd).szTrackingSystemId == referenceDevice.trackingSystem) {
        // the headset can be the last one to connect
        hmdIsInReferenceTrackingSystem = true;
    }
}

void TrackingSystemCalibration::applyWhenTracking(const double currentTime)
{
    if (isActive || !isValidCalibration() || state != CalibrationState::NONE || currentTime - m_lastApplyRetryTime < 1.0)
        return;
    m_lastApplyRetryTime = currentTime;
    if (!ConfigurationManager::getInstance()->getConfiguration()->wait_for_late_devices || !canBeApplied())
        return;
    if (hmdIsInReferenceTrackingSystem && VRState::getInstance()->getVrDevice(vr::k_unTrackedDeviceIndex_Hmd).szTrackingSystemId != referenceDevice.trackingSystem)
        return;
    apply();
}

void TrackingSystemCalibration::autoDetectDevices()
{
    LOG_CALIB_INFO("Entering auto-detection mode...");
    state = isContinuousCalibration() ? CalibrationState::AUTO_DETECT_DEVICES_CONTINUOUS : CalibrationState::AUTO_DETECT_DEVICES_STANDARD;
    stopReason = CalibrationStopReason::None;
    wantedUpdateInterval = 0.0;
    m_autoDetectStartTime = NAN;
    m_autoDetectLastCheck = NAN;
    m_deviceMatcher.reset();
}

bool TrackingSystemCalibration::detectCorrelatingDevices(double currentTime)
{
    // init time (NAN = new auto detect run)
    if (isnan(m_autoDetectStartTime))
        m_autoDetectStartTime = m_autoDetectLastCheck = currentTime;

    const std::string hmdSystem = VRState::getInstance()->getVrDevice(vr::k_unTrackedDeviceIndex_Hmd).szTrackingSystemId;
    std::map<uint32_t, Eigen::Quaterniond> rotations;
    std::vector<uint32_t> references, targets;
    bool hasControllers = false;
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        const auto& device = VRState::getInstance()->getVrDevice(i);
        const auto& pose = CalibrationManager::getInstance()->m_poses[i];
        if (!device.bIsConnected || !pose.poseIsValid || pose.result != vr::ETrackingResult::TrackingResult_Running_OK)
            continue;
        const bool isController = device.eDeviceClass == vr::TrackedDeviceClass_Controller;
        const bool isTracker = device.eDeviceClass == vr::TrackedDeviceClass_GenericTracker;
        if (device.szTrackingSystemId == hmdSystem) {
            // the headset moves with trackers that are worn, so it only counts when one can be mounted on it
            if (!isController && !(i == vr::k_unTrackedDeviceIndex_Hmd))
                continue;
            hasControllers |= isController;
            references.push_back(i);
        } else if (isController || isTracker) {
            targets.push_back(i);
        } else {
            continue;
        }
        rotations[i] = Eigen::Quaterniond(Pose_t(pose).rot);
    }
    if (!isContinuousCalibration() && hasControllers)
        std::erase(references, (uint32_t)vr::k_unTrackedDeviceIndex_Hmd);
    m_deviceMatcher.add(currentTime, rotations);

    if (currentTime - m_autoDetectLastCheck >= k_AUTO_DETECT_CHECK_INTERVAL_SEC) {
        m_autoDetectLastCheck = currentTime;
        if (const auto match = m_deviceMatcher.find(references, targets)) {
            const auto assign = [](CalibrationDevice& device, const uint32_t id) {
                const auto& info = VRState::getInstance()->getVrDevice(id);
                device.deviceId = id;
                device.trackingSystem = info.szTrackingSystemId;
                device.deviceModel = info.szModel;
                device.deviceSerialNumber = info.szSerial;
            };
            assign(referenceDevice, match->reference);
            assign(targetDevice, match->target);
            hmdIsInReferenceTrackingSystem = true;
            LOG_CALIB_INFO("Automatically detected devices; ref: ID {}, target: ID {}", match->reference, match->target);

            // we found a new tracking system pair, update the settings
            CalibrationManager::getInstance()->saveConfig();
            return true;
        }
    }

    if (currentTime - m_autoDetectStartTime >= k_AUTO_DETECT_TIMEOUT_SEC) {
        stopReason = CalibrationStopReason::NothingDetected;
        LOG_CALIB_WARN("Failed to automatically detect devices. Did the user move them enough?");
        return true;
    }
    return false;
}

void TrackingSystemCalibration::resetCalibrationForDevice(const vr::TrackedDeviceIndex_t deviceIndex)
{
    vr::HmdVector3d_t posOrigin = { .v = { 0, 0, 0 } };
    vr::HmdQuaternion_t identityQuat = { .w = 1, .x = 0, .y = 0, .z = 0 };

    ipc::protocol::Command_SetDeviceTransform_t args = {};

    args.unTargetOpenVrDeviceId = deviceIndex;
    args.unRelativeReferenceOpenvrDeviceId = vr::k_unTrackedDeviceIndexInvalid;
    args.unRelativeTargetOpenvrDeviceId = vr::k_unTrackedDeviceIndexInvalid;
    args.enabled(false);
    args.relativeCoordSystem(false);
    args.translation = posOrigin;
    args.rotation = identityQuat;
    args.scale = 1.0;

    CalibrationManager::getInstance()->m_ipcClient.SetDeviceTransform(args);
}

bool TrackingSystemCalibration::canBeApplied() const
{
    const auto* pManager = CalibrationManager::getInstance();
    const auto isTracking = [&](const vr::TrackedDeviceIndex_t i) {
        return i < vr::k_unMaxTrackedDeviceCount && VRState::getInstance()->getVrDevice(i).bIsConnected && pManager->m_poses[i].poseIsValid;
    };
    if (isTracking(referenceDevice.deviceId) && isTracking(targetDevice.deviceId))
        return true;

    // a standard calibration is between the two tracking systems, so any of their devices will do. the ones it was made with may be put away
    // or have an empty battery. continuous calibration is different, it always needs its own two
    if (!ConfigurationManager::getInstance()->getConfiguration()->wait_for_late_devices || isContinuousCalibration() || targetDevice.trackingSystem.empty())
        return false;
    const auto& hmd = VRState::getInstance()->getVrDevice(vr::k_unTrackedDeviceIndex_Hmd);
    if (hmd.szTrackingSystemId != referenceDevice.trackingSystem || hmd.szTrackingSystemId == targetDevice.trackingSystem || !isTracking(vr::k_unTrackedDeviceIndex_Hmd))
        return false;
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        const auto& device = VRState::getInstance()->getVrDevice(i);
        const bool isWorn = device.eDeviceClass == vr::TrackedDeviceClass_GenericTracker || device.eDeviceClass == vr::TrackedDeviceClass_Controller; // base stations always look like they're tracking
        if (isWorn && device.szTrackingSystemId == targetDevice.trackingSystem && isTracking(i))
            return true;
    }
    return false;
}

// applies calibration to all devices under this tracking system
void TrackingSystemCalibration::apply()
{
    // if what it needs isn't tracking we shouldnt trust the calibration as its most likely stale anyway
    this->isActive = calibrationError == CalibrationError::None && canBeApplied();

    const auto& hmdDevice = VRState::getInstance()->getVrDevice(vr::k_unTrackedDeviceIndex_Hmd);
    if (this->hmdIsInReferenceTrackingSystem && hmdDevice.szTrackingSystemId != referenceDevice.trackingSystem) {
        // if the hmd's tracking system is not what was saved, handles users changing streamer / VR headset properly by not applying calibration
        this->isActive = false;
        LOG_CALIB_INFO("Skipping calibration: HMD tracking system changed from {} to {}", referenceDevice.trackingSystem, hmdDevice.szTrackingSystemId);
        return;
    }

    // if we update state the driver will reset calibration nullifying any existing calibrations!
    if (!this->isActive) {
        return;
    }

    LOG_CALIB_INFO("Applying calibration...");
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        const auto& device = VRState::getInstance()->getVrDevice(i);
        if (device.eDeviceClass != vr::TrackedDeviceClass_Invalid) {
            // if this is not the target tracking system
            if (device.szTrackingSystemId != targetDevice.trackingSystem) {
                continue;
            }

            ipc::protocol::Command_SetDeviceTransform_t args = {};

            args.unTargetOpenVrDeviceId = i;
            args.enabled(true);

            LOG_CALIB_INFO("  applying device [{}]: class: {} connected: {} role: {} tracking: {} model: {} serial: {} idx: {}", i, device.eDeviceClass, device.bIsConnected, device.eControllerRole, device.szTrackingSystemId, device.szModel, device.szSerial, device.dwDeviceIndex);
            args.quirks = ipc::protocol::DeviceQuirks_t::QUIRK_NONE;

            if (isContinuousCalibration() && isRelativeCalibration) {
                args.translation = eigenAsVrVec3d(relativeTranslation);
                args.rotation = eigenAsVrQuat(relativeRotation);
            } else {
                args.translation = eigenAsVrVec3d(calibratedTranslation);
                args.rotation = eigenAsVrQuat(calibratedRotation);
            }

            
            args.scale = calibratedScale;

            // for relative calibrations
            args.relativeCoordSystem(isContinuousCalibration() && isRelativeCalibration);
            args.unRelativeReferenceOpenvrDeviceId = referenceDevice.deviceId;
            args.unRelativeTargetOpenvrDeviceId = targetDevice.deviceId;

            // should only apply to hmd tracker (eg head tracker)
            args.hideContinuousTracker(isContinuousCalibration() && hideContinuousTracker && i == targetDevice.deviceId);
            args.lerpCalibrations(isContinuousCalibration());

            CalibrationManager::getInstance()->m_ipcClient.SetDeviceTransform(args);
        }
    }
}

CalibrationManager::CalibrationManager()
{
    if (s_instance != nullptr) {
        LOG_FATAL("Tried creating CalibrationManager more than once! Breaking singleton. Aborting...");
        return;
    }
    s_instance = this;

    // @FIXME: Need to figure out how to handle multiple calibrations

    // try loading calibrations from disk, if fail, fallback to a default one
    if (loadConfig()) {
        m_needToApplyTransformsAfterInit = true;
    } else {
        TrackingSystemCalibration mainCalibration;
        mainCalibration.hmdIsInReferenceTrackingSystem = true;
        m_calibrations.push_back(mainCalibration);
    }
}

void CalibrationManager::init()
{
    // @TODO:
    if (!m_ipcClient.IsConnected()) {
        m_ipcClient.Connect();

        // initialise memory properly
        m_ipcClient.RequestVirtualDesktopProps();
        m_ipcClient.PollPoses();
    }

    LOG_CALIB_INFO("Initialising CalibrationManager...");
    LOG_CALIB_INFO("Connected OpenVR devices:");
    VRState::getInstance()->debugListDevices();

    // re-use the last calibration now
    if (m_needToApplyTransformsAfterInit) {
        // successfully loaded calibration; update runtime state
        const auto& hmdDevice = VRState::getInstance()->getVrDevice(vr::k_unTrackedDeviceIndex_Hmd);

        for (size_t i = 0; i < m_calibrations.size(); i++) {
            m_calibrations[i].assignTarget(m_calibrations[i].referenceDevice);
            m_calibrations[i].assignTarget(m_calibrations[i].targetDevice);

            // update state
            m_calibrations[i].hmdIsInReferenceTrackingSystem = hmdDevice.szTrackingSystemId == m_calibrations[i].referenceDevice.trackingSystem;
        }
    }

    for (auto& calibration : m_calibrations) {
        calibration.init();
    }

    apply();
}

void CalibrationManager::shutdown()
{
    if (m_ipcClient.IsConnected()) {
        m_ipcClient.Shutdown();
    }
}

void CalibrationManager::start()
{
    // @TODO: maybe more logic here?

    LOG_CALIB_INFO("Starting calibration...");
    LOG_CALIB_INFO("Connected OpenVR devices:");
    VRState::getInstance()->debugListDevices();

    for (auto& calibration : m_calibrations) {
        calibration.start();
    }
}

void CalibrationManager::calibrationTick(const double currentTime)
{
    // try re-connecting to the IPC server (driver) if
    if (!m_ipcClient.IsConnected()) {
        if (currentTime - m_lastIpcConnectionAttemptTime >= k_IPC_CONNECTION_RETRY_INTERVAL_SEC) {
            m_lastIpcConnectionAttemptTime = currentTime;
            if (m_ipcClient.Connect()) {
                m_hasSentStationHold = false;
                // initialise memory properly
                m_ipcClient.RequestVirtualDesktopProps();
                m_ipcClient.PollPoses();
                apply();
            }
        }

        // driver is either not ready (we just connected to it) or unavailable (driver is disabled in steamvr addons), its pointless to do calibration logic now so early exit
        return;
    }

    m_ipcClient.RequestVirtualDesktopProps();
    m_ipcClient.PollPoses();

    double wantedInterval = 0;
    size_t countedCalibrations = 0;

    for (auto& calibration : m_calibrations) {
        calibration.calibrationTick(currentTime);
        calibration.applyWhenTracking(currentTime);
        if (calibration.isActive || calibration.state != CalibrationState::NONE) {
            wantedInterval += calibration.wantedUpdateInterval;
            countedCalibrations++;
        }
    }

    updateStationLinks(currentTime);
    updateStationHold();
    updateRealignment(currentTime);
    updateStationMoveCheck(currentTime);

    // @NOTE: is max better here?
    m_wantedUpdateInterval = countedCalibrations > 0 ? wantedInterval / countedCalibrations : 1.0;

    memcpy(m_lastPoses, m_poses, sizeof(m_lastPoses));
    // deviceIsConnected may be stale; keep it in sync
    for (size_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        m_lastPoses[i].deviceIsConnected = VRState::getInstance()->getVrDevice(i).bIsConnected;
    }
}

void CalibrationManager::updateStationLinks(const double currentTime)
{
    const double elapsed = currentTime - m_lastStationLinkTime;
    if (elapsed < k_STATION_LINK_INTERVAL_SEC)
        return;
    m_lastStationLinkTime = currentTime;
    if (std::none_of(m_calibrations.begin(), m_calibrations.end(), [](const auto& c) { return c.holdBaseStations; }))
        return;
    const double seconds = std::min(elapsed, 2.0 * k_STATION_LINK_INTERVAL_SEC); // don't count time we weren't watching

    std::vector<std::pair<StationReference, std::string>> stations; // and their tracking system
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        const auto& device = VRState::getInstance()->getVrDevice(i);
        StationReference station { device.szSerial, {} };
        if (device.eDeviceClass == vr::TrackedDeviceClass_TrackingReference && device.bIsConnected && !device.szSerial.empty() && readStationFrame(i, station.frame))
            stations.emplace_back(station, device.szTrackingSystemId);
    }

    for (const auto& a : stations) {
        for (const auto& b : stations) {
            const std::string& from = a.first.serial;
            const std::string& to = b.first.serial;
            if (a.second != b.second || !(from < to))
                continue;
            auto it = std::find_if(m_stationLinks.begin(), m_stationLinks.end(), [&](const auto& l) { return l.from == from && l.to == to; });
            if (it == m_stationLinks.end()) {
                m_stationLinks.push_back(LearnedStationLink { from, to });
                it = m_stationLinks.end() - 1;
            }
            if (station_hold::updateLink(it->link, a.first.frame, b.first.frame, seconds)) {
                it->secondsRejected = 0.0;
            } else if ((it->secondsRejected += seconds) >= k_STATION_LINK_RELEARN_SEC) {
                LOG_CALIB_INFO("Base station {} or {} seems to have been moved, learning their positions again", from, to);
                it->link = {};
                it->secondsRejected = 0.0;
            }
        }
    }

    if (stations.size() > 1 && currentTime - m_lastStationLinkSaveTime >= k_STATION_LINK_SAVE_INTERVAL_SEC) {
        m_lastStationLinkSaveTime = currentTime;
        if (stationLinksChanged()) {
            storeStationLinks();
            if (spacecal::ConfigurationManager::getInstance()->saveConfiguration() != ConfigurationError::Ok) {
                LOG_WARNING("Failed to save the base station positions");
            }
        }
    }
}

void CalibrationManager::alignStations(std::vector<StationReference>& stations, const size_t anchor) const
{
    const StationReference& first = stations[anchor];
    for (size_t i = 0; i < stations.size(); i++) {
        if (i == anchor)
            continue;
        StationReference& second = stations[i];
        for (const auto& learned : m_stationLinks) {
            const bool forward = learned.from == first.serial && learned.to == second.serial;
            if (!forward && !(learned.from == second.serial && learned.to == first.serial))
                continue;
            const Eigen::Vector3d before = second.frame.pos;
            if (station_hold::applyLink(forward ? learned.link : station_hold::reversed(learned.link), first.frame, second.frame)) {
                LOG_CALIB_INFO("Base station {} placed {:.1f} cm from SteamVR's current estimate, using {:.0f} minutes of data", second.serial, 100.0 * (second.frame.pos - before).norm(), learned.link.seconds / 60.0);
            } else {
                LOG_CALIB_INFO("Base station {} left at SteamVR's current estimate, have {:.0f} minutes of data", second.serial, learned.link.seconds / 60.0);
            }
        }
    }
}

bool CalibrationManager::stationLinksChanged() const
{
    const auto& saved = spacecal::ConfigurationManager::getInstance()->getConfiguration()->station_links;
    return std::any_of(m_stationLinks.begin(), m_stationLinks.end(), [&](const auto& l) {
        if (l.link.seconds <= 0.0)
            return false;
        const auto it = std::find_if(saved.begin(), saved.end(), [&](const auto& s) { return s.from == l.from && s.to.serial == l.to; });
        if (it == saved.end())
            return true;
        const auto& f = l.link.relative;
        return (f.pos - Eigen::Vector3d(it->to.x, it->to.y, it->to.z)).norm() > k_STATION_LINK_SAVE_METERS
            || f.rot.angularDistance(Eigen::Quaterniond(it->to.qw, it->to.qx, it->to.qy, it->to.qz)) > k_STATION_LINK_SAVE_RAD
            || l.link.seconds - it->seconds >= k_STATION_LINK_SAVE_SECONDS
            || (l.link.seconds >= station_hold::k_LINK_MIN_SECONDS && it->seconds < station_hold::k_LINK_MIN_SECONDS);
    });
}

void CalibrationManager::storeStationLinks() const
{
    auto& saved = spacecal::ConfigurationManager::getInstance()->getConfiguration()->station_links;
    saved.clear();
    for (const auto& l : m_stationLinks) {
        const auto& f = l.link.relative;
        if (l.link.seconds > 0.0)
            saved.push_back({ l.from, { l.to, f.pos.x(), f.pos.y(), f.pos.z(), f.rot.w(), f.rot.x(), f.rot.y(), f.rot.z() }, l.link.seconds });
    }
}

void CalibrationManager::onHeadsetSleepChanged()
{
    for (auto& calibration : m_calibrations)
        calibration.realigner.onSleep();
}

void CalibrationManager::onHeadsetPutOn()
{
    for (auto& calibration : m_calibrations)
        calibration.realigner.onHeadsetPutOn();
}

bool TrackingSystemCalibration::canRealign() const
{
    return (movesTrackersBack() || restartStuckTrackers) && hmdIsInReferenceTrackingSystem && state == CalibrationState::NONE && calibrationError == CalibrationError::None;
}

void TrackingSystemCalibration::realignTick(const double currentTime, const wake::Pose& standing, const std::vector<Eigen::Vector3d>& room, const uint64_t roomMap)
{
    realigner.options = {
        .afterSleep = realignAfterSleep,
        .afterRestart = realignAfterRestart,
        .tPose = realignWithTPose,
        .afterWalkOut = realignAnyTimeTPose,
        .checkHeight = realignHeight,
        .rememberWorn = rememberWornTrackers,
        .manualPose = realignManualTPose,
        .undoJumps = undoHeadsetJumps,
        .turnFromWalk = realignTurnFromWalk,
        .touch = realignWithTouch,
    };
    if (!restartStuckTrackers || !canRealign())
        stuckTrackers.reset();
    if (!canRealign()) {
        if (!movesTrackersBack())
            realigner.reset();
        return;
    }
    // anything else that changed the calibration makes what it learned useless
    if (!m_realignedRotation.isApprox(calibratedRotation, 1e-9) || !m_realignedTranslation.isApprox(calibratedTranslation, 1e-9)) {
        m_realignNeedsSave |= !realigner.worn().trackers.empty(); // the saved one belongs to the calibration before
        realigner.reset();
        stuckTrackers.reset();
        m_realignedRotation = calibratedRotation;
        m_realignedTranslation = calibratedTranslation;
        m_realignNeedsApply = false;
        m_realignNeedsRoom = true;
    }

    std::vector<station_hold::Frame> stations;
    if (isStationHoldActive()) {
        for (const auto& station : stationReferences)
            stations.push_back(station.frame);
    }

    wake::Snapshot now;
    now.time = currentTime;
    now.floor = -standing.pos.y();
    now.standing = standing;
    if (!m_realignNeedsRoom)
        now.room = room;
    now.roomMap = roomMap;
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        vr::DriverPose_t pose = CalibrationManager::getInstance()->m_poses[i];
        if (!pose.poseIsValid || pose.result != vr::ETrackingResult::TrackingResult_Running_OK)
            continue;
        const auto& device = VRState::getInstance()->getVrDevice(i);
        if (!device.bIsConnected)
            continue;
        const bool isTarget = device.szTrackingSystemId == targetDevice.trackingSystem;
        const auto shown = [&pose] { // with what the driver adds last, like SteamVR does
            const Pose_t p(pose);
            const auto& q = pose.qDriverFromHeadRotation;
            const auto& v = pose.vecDriverFromHeadTranslation;
            return wake::Pose { Eigen::Quaterniond(p.rot) * Eigen::Quaterniond(q.w, q.x, q.y, q.z), p.trans + p.rot * Eigen::Vector3d(v[0], v[1], v[2]) };
        };
        if (i == vr::k_unTrackedDeviceIndex_Hmd) {
            now.head = shown();
        } else if (device.eDeviceClass == vr::TrackedDeviceClass_Controller && !isTarget) {
            if (device.eControllerRole == vr::TrackedControllerRole_LeftHand) {
                now.leftHand = Pose_t(pose).trans;
                now.leftHandShown = shown().pos;
            } else if (device.eControllerRole == vr::TrackedControllerRole_RightHand) {
                now.rightHand = Pose_t(pose).trans;
                now.rightHandShown = shown().pos;
            }
        } else if (isTarget && (device.eDeviceClass == vr::TrackedDeviceClass_GenericTracker || device.eDeviceClass == vr::TrackedDeviceClass_Controller)) {
            if (!stations.empty())
                station_hold::holdPose(pose, stations.data(), stations.size());
            const Pose_t p(pose);
            const wake::Pose calibrated { calibratedRotation * Eigen::Quaterniond(p.rot), calibratedRotation * (calibratedScale * p.trans) + calibratedTranslation };
            if (device.eDeviceClass == vr::TrackedDeviceClass_GenericTracker) {
                now.trackers[device.szSerial] = calibrated;
                const wake::Pose s = shown();
                now.trackerTops[device.szSerial] = wake::topOf({ calibratedRotation * s.rot, calibratedRotation * (calibratedScale * s.pos) + calibratedTranslation });
            } else if (device.eControllerRole == vr::TrackedControllerRole_LeftHand)
                now.leftHandWithTrackers = calibrated.pos;
            else if (device.eControllerRole == vr::TrackedControllerRole_RightHand)
                now.rightHandWithTrackers = calibrated.pos;
        }
    }

    if (const auto correction = realigner.update(now); correction && std::isfinite(correction->turn) && correction->shift.allFinite()) {
        calibratedRotation = (correction->rotation() * calibratedRotation).normalized();
        calibratedTranslation = correction->apply(calibratedTranslation);
        m_realignedRotation = calibratedRotation;
        m_realignedTranslation = calibratedTranslation;
        m_realignNeedsApply = true;
        stuckTrackers.onTrackersMoved();
        if (realigner.lastEvent() != wake::Event::None) { // not every step of easing it out
            LOG_CALIB_INFO("Realigned: turned the trackers {:.1f} degrees, moved them ({:.3f} {:.3f} {:.3f}) m", correction->turn * 180.0 / EIGEN_PI, correction->shift.x(), correction->shift.y(), correction->shift.z());
        }
    }
    // while it's still finding out whether the room moved, being low can mean that. without the sleep fix it can stay asleep
    const bool roomIsUnclear = realigner.isStartingUp() || realigner.state() == wake::State::WaitingForPose || (realigner.state() == wake::State::Asleep && realignAfterSleep);
    if (restartStuckTrackers && targetDevice.trackingSystem == "lighthouse" && !roomIsUnclear) {
        stuck_tracker::Snapshot heights;
        heights.time = currentTime;
        for (const auto& [serial, pose] : now.trackers)
            heights.heights[serial] = pose.pos.y() - now.floor;
        stuckTrackerEvent = stuckTrackers.update(heights);
    }
    if (m_realignNeedsApply) {
        apply();
        m_realignNeedsApply = !isActive; // one of the devices isn't tracking right now
    }
}

void CalibrationManager::noteRestart(const std::string& what) const
{
    LOG_CALIB_INFO("Restart tracker: {}", what);
    if (auto* pReentryLogger = reentry::ReentryLogger::getInstance())
        pReentryLogger->noteEvent("tracker_restart", what);
}

void CalibrationManager::restartTracker(const std::string& serial)
{
    if (m_restartState != RestartState::Idle)
        return;
    std::string receiver;
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        if (VRState::getInstance()->getVrDevice(i).szSerial != serial)
            continue;
        char value[vr::k_unMaxPropertyStringSize] = {};
        vr::ETrackedPropertyError err = vr::TrackedProp_Success;
        vr::VRSystem()->GetStringTrackedDeviceProperty(i, vr::Prop_ConnectedWirelessDongle_String, value, sizeof(value), &err);
        if (err == vr::TrackedProp_Success)
            receiver = value;
    }
    char steamvr[4096] = {};
    uint32_t size = 0;
    if (!stuck_tracker::isUsableReceiver(receiver) || !vr::VR_GetRuntimePath(steamvr, sizeof(steamvr), &size)) {
        noteRestart(serial + " can't be restarted");
        return;
    }
    noteRestart(serial + " started");
    m_restartingSerial = serial;
    m_restartState = RestartState::Running;
    m_restartThread = std::jthread([this, receiver, path = std::filesystem::path(reinterpret_cast<const char8_t*>(steamvr))](std::stop_token stop) {
        m_restartState = platform::openLighthouseConsole(path, receiver, stop) ? RestartState::Worked : RestartState::Failed;
    });
}

bool CalibrationManager::takeRoomDue(const double currentTime)
{
    bool wanted = false, fast = false;
    for (const auto& c : m_calibrations) {
        wanted |= c.canRealign();
        fast |= c.canRealign() && (c.m_realignNeedsRoom || c.realigner.needsRoom());
    }
    if (!wanted || currentTime - m_lastRoomTime < (fast ? k_ROOM_FAST_INTERVAL_SEC : k_ROOM_INTERVAL_SEC))
        return false;
    m_lastRoomTime = currentTime;
    for (auto& c : m_calibrations)
        c.m_realignNeedsRoom = false;
    return true;
}

void CalibrationManager::updateRealignment(const double currentTime)
{
    if (!vr::VRSystem())
        return;
    if (currentTime < m_realignBuzzUntil) {
        for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
            if (VRState::getInstance()->getVrDevice(i).eDeviceClass == vr::TrackedDeviceClass_Controller)
                vr::VRSystem()->TriggerHapticPulse(i, 0, 3000);
        }
    }

    const Pose_t standing(vr::VRSystem()->GetRawZeroPoseToStandingAbsoluteTrackingPose());
    if (standing.trans != m_lastStanding.trans || standing.rot != m_lastStanding.rot) {
        m_lastStanding = standing;
        m_lastRoomTime = -1e9; // the room moved, so the boundary did too
    }
    if (takeRoomDue(currentTime)) {
        m_room.clear();
        m_roomMap = vr::VRSystem()->GetUint64TrackedDeviceProperty(vr::k_unTrackedDeviceIndex_Hmd, vr::Prop_CurrentUniverseId_Uint64);
        uint32_t count = 0;
        if (auto* pSetup = vr::VRChaperoneSetup()) {
            pSetup->GetLiveCollisionBoundsInfo(nullptr, &count);
            std::vector<vr::HmdQuad_t> walls(count);
            if (count > 0 && pSetup->GetLiveCollisionBoundsInfo(walls.data(), &count)) {
                for (size_t i = 0; i < std::min<size_t>(walls.size(), count); i++) {
                    const auto& v = walls[i].vCorners[0].v;
                    m_room.push_back(standing.rot.transpose() * (Eigen::Vector3d(v[0], v[1], v[2]) - standing.trans));
                }
                // SteamVR makes up a 1 m square while it doesn't know the room
                const bool madeUp = count == 4 && std::all_of(walls.begin(), walls.end(), [](const auto& w) { return std::abs(std::abs(w.vCorners[0].v[0]) - 0.5f) < 0.001f && std::abs(std::abs(w.vCorners[0].v[2]) - 0.5f) < 0.001f; });
                if (madeUp || !wake::hasSize(m_room))
                    m_room.clear();
            }
        }
    }
    if (m_restartState == RestartState::Worked || m_restartState == RestartState::Failed) {
        noteRestart(m_restartingSerial + (m_restartState == RestartState::Worked ? " done" : " failed"));
        m_restartState = RestartState::Idle;
    }
    for (auto& calibration : m_calibrations) {
        calibration.realignTick(currentTime, { Eigen::Quaterniond(standing.rot), standing.trans }, m_room, m_roomMap);
        if (calibration.canRealign()) {
            const auto& room = calibration.realigner.room();
            const auto& saved = calibration.m_savedRoom;
            const bool sameRoom = room.size() == saved.size() && std::equal(room.begin(), room.end(), saved.begin(), [](const auto& a, const auto& b) { return (a - b).norm() < k_ROOM_SAVE_METERS; });
            if ((!room.empty() && !sameRoom) || calibration.realigner.takeWornChanged())
                calibration.m_realignNeedsSave = true;
            // an inactive calibration would be saved as if there was none
            if (calibration.m_realignNeedsSave && calibration.isActive && !calibration.m_realignNeedsApply) {
                calibration.m_realignNeedsSave = false;
                calibration.m_savedRoom = room;
                saveConfig();
            }
        }
        switch (std::exchange(calibration.stuckTrackerEvent, stuck_tracker::Event::None)) {
        case stuck_tracker::Event::Restart:
            restartTracker(calibration.stuckTrackers.serial());
            break;
        case stuck_tracker::Event::Fixed:
            noteRestart(calibration.stuckTrackers.serial() + " is in a sensible place again");
            break;
        case stuck_tracker::Event::GaveUp:
            noteRestart(calibration.stuckTrackers.serial() + " is still below the floor, giving up");
            break;
        default:
            break;
        }
        // lastEvent() keeps the event from before while it can't run, which buzzed until the calibration was done
        if (!calibration.canRealign())
            continue;
        const char* what = nullptr;
        switch (calibration.realigner.lastEvent()) {
        case wake::Event::Waiting:
            what = "waiting_for_t_pose";
            break;
        case wake::Event::NotNeeded:
            what = "trackers_look_fine";
            m_realignBuzzUntil = currentTime + 0.15; // short, so it's clear that it checked
            break;
        case wake::Event::CannotTell:
            what = "cannot_tell";
            break;
        case wake::Event::SlightlyOff:
            what = "slightly_off";
            break;
        case wake::Event::RoomRealigned:
            what = "realigned_with_boundary";
            m_realignBuzzUntil = currentTime + 0.5;
            break;
        case wake::Event::Realigned:
            what = "realigned";
            m_realignBuzzUntil = currentTime + 0.5;
            break;
        case wake::Event::Refined:
            what = "refined";
            break;
        case wake::Event::WalkOutRealigned:
            what = "walk_out_realigned";
            m_realignBuzzUntil = currentTime + 0.5;
            break;
        case wake::Event::WalkOutFine:
            what = "walk_out_trackers_fine";
            m_realignBuzzUntil = currentTime + 0.15;
            break;
        case wake::Event::PoseRealigned:
            what = "t_pose_realigned";
            m_realignBuzzUntil = currentTime + 0.5;
            break;
        case wake::Event::PoseNotNeeded:
            what = "t_pose_trackers_fine";
            m_realignBuzzUntil = currentTime + 0.15;
            break;
        case wake::Event::JumpUndone:
            what = "headset_jump_undone";
            m_realignBuzzUntil = currentTime + 0.5;
            break;
        case wake::Event::WalkTurnRealigned:
            what = "walk_turn_realigned";
            m_realignBuzzUntil = currentTime + 0.5;
            break;
        case wake::Event::TouchRealigned:
            what = "touch_realigned";
            m_realignBuzzUntil = currentTime + 0.5;
            break;
        case wake::Event::TouchNotNeeded:
            what = "touch_trackers_fine";
            m_realignBuzzUntil = currentTime + 0.15;
            break;
        default:
            continue;
        }
        LOG_CALIB_INFO("Realign: {}", what);
        if (calibration.realigner.lastEvent() == wake::Event::TouchRealigned || calibration.realigner.lastEvent() == wake::Event::TouchNotNeeded) {
            const auto& touch = calibration.realigner.lastTouch();
            LOG_CALIB_INFO("Touched the {}: they were ({:.3f} {:.3f} {:.3f}) m off, the controllers {:.3f} m apart", touch.feet ? "feet" : "waist", touch.shift.x(), touch.shift.y(), touch.shift.z(), touch.apart);
        }
        if (auto* pReentryLogger = reentry::ReentryLogger::getInstance())
            pReentryLogger->noteEvent("realign", what);
        if (calibration.realigner.lastEvent() == wake::Event::RoomRealigned || calibration.realigner.lastEvent() == wake::Event::Realigned || calibration.realigner.lastEvent() == wake::Event::Refined || calibration.realigner.lastEvent() == wake::Event::WalkOutRealigned || calibration.realigner.lastEvent() == wake::Event::PoseRealigned || calibration.realigner.lastEvent() == wake::Event::JumpUndone || calibration.realigner.lastEvent() == wake::Event::WalkTurnRealigned || calibration.realigner.lastEvent() == wake::Event::TouchRealigned)
            calibration.m_realignNeedsSave = true;
    }
}

void CalibrationManager::updateStationMoveCheck(const double currentTime)
{
    auto& detector = m_stationMoveDetector;
    if (!ConfigurationManager::getInstance()->getConfiguration()->warn_station_moves || m_calibrations.empty()) {
        detector.reset();
        return;
    }
    auto& c = m_calibrations[0];
    // only for a calibration that's in use, and starting over whenever it changes
    if (!c.isActive || !c.isValidCalibration() || c.state != CalibrationState::NONE || c.stationMoved
        || !m_stationMoveRotation.isApprox(c.calibratedRotation, 1e-9) || !m_stationMoveTranslation.isApprox(c.calibratedTranslation, 1e-9)) {
        detector.reset();
        m_stationMoveRotation = c.calibratedRotation;
        m_stationMoveTranslation = c.calibratedTranslation;
        return;
    }

    std::vector<station_hold::Frame> stations;
    if (c.isStationHoldActive()) {
        for (const auto& station : c.stationReferences)
            stations.push_back(station.frame);
    }
    // the trackers, or the controllers too when there are too few to tell
    std::vector<station_bump::Device> trackers, others;
    bool allTracking = true;
    std::optional<Eigen::Vector3d> head;
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        const auto& device = VRState::getInstance()->getVrDevice(i);
        if (!device.bIsConnected)
            continue;
        vr::DriverPose_t pose = m_poses[i];
        const bool tracking = pose.poseIsValid && pose.result == vr::ETrackingResult::TrackingResult_Running_OK;
        if (i == vr::k_unTrackedDeviceIndex_Hmd) {
            if (tracking && device.szTrackingSystemId != c.targetDevice.trackingSystem)
                head = Pose_t(pose).trans;
            continue;
        }
        const bool isTracker = device.eDeviceClass == vr::TrackedDeviceClass_GenericTracker;
        if (device.szTrackingSystemId != c.targetDevice.trackingSystem || !(isTracker || device.eDeviceClass == vr::TrackedDeviceClass_Controller))
            continue;
        if (!tracking) {
            if (isTracker)
                allTracking = false;
            continue;
        }
        const Eigen::Vector3d frame(pose.vecWorldFromDriverTranslation[0], pose.vecWorldFromDriverTranslation[1], pose.vecWorldFromDriverTranslation[2]);
        if (!stations.empty())
            station_hold::holdPose(pose, stations.data(), stations.size());
        const Pose_t p(pose);
        (isTracker ? trackers : others).push_back({ device.szSerial, c.calibratedRotation * (c.calibratedScale * p.trans) + c.calibratedTranslation, frame });
    }
    if (trackers.size() < station_bump::k_MIN_DEVICES)
        trackers.insert(trackers.end(), others.begin(), others.end());

    const auto found = detector.update(currentTime, trackers, allTracking, head);
    if (!found)
        return;
    c.stationMoved = true;
    m_flashWindow = true;
    LOG_CALIB_INFO("A base station looks moved: all {} trackers moved together by {:.1f} to {:.1f} cm while the headset didn't. Recalibration recommended", trackers.size(), 100.0 * found->minShift, 100.0 * found->maxShift);
    if (auto* pReentryLogger = reentry::ReentryLogger::getInstance())
        pReentryLogger->noteEvent("station_moved", fmt::format("{} trackers moved {:.1f} to {:.1f} cm together, still since {:.1f}", trackers.size(), 100.0 * found->minShift, 100.0 * found->maxShift, found->sinceTime));
}

bool CalibrationManager::takeWindowFlash()
{
    const bool flash = m_flashWindow;
    m_flashWindow = false;
    return flash;
}

void CalibrationManager::updateStationHold()
{
    ipc::protocol::SharedData_StationHold hold = {};
    for (const auto& calibration : m_calibrations) {
        if (!calibration.isStationHoldActive())
            continue;
        for (const auto& station : calibration.stationReferences) {
            if (hold.unCount >= ipc::protocol::k_unMaxHeldStations)
                break;
            hold.stations[hold.unCount].rotation = eigenAsVrQuat(station.frame.rot);
            hold.stations[hold.unCount].translation = eigenAsVrVec3d(station.frame.pos);
            hold.unCount++;
        }
    }
    if (m_hasSentStationHold && memcmp(&hold, &m_sentStationHold, sizeof(hold)) == 0)
        return;
    if (!m_ipcClient.SetStationHold(hold))
        return; // driver was busy, try again next tick
    m_sentStationHold = hold;
    m_hasSentStationHold = true;
    LOG_CALIB_INFO("Holding {} base station(s) still", hold.unCount);
}

void CalibrationManager::apply()
{
    if (!m_ipcClient.IsConnected())
        return;

    for (auto& calibration : m_calibrations) {
        calibration.apply();
    }
}

TrackingSystemCalibration& CalibrationManager::getCalibration(const size_t index)
{
    return m_calibrations[index];
}

size_t CalibrationManager::getCalibrationCount() const
{
    return m_calibrations.size();
}

const double CalibrationManager::getWantedUpdateInterval() const
{
    double interval = m_wantedUpdateInterval;
    for (const auto& calibration : m_calibrations) {
        if (calibration.canRealign())
            interval = std::min(interval, calibration.realigner.wantedUpdateInterval());
    }
    if (const auto* pReentryLogger = reentry::ReentryLogger::getInstance()) {
        interval = std::min(interval, pReentryLogger->getWantedUpdateInterval());
    }
    if (ConfigurationManager::getInstance()->getConfiguration()->warn_station_moves && !m_calibrations.empty() && m_calibrations[0].isValidCalibration())
        interval = std::min(interval, station_bump::k_WANTED_INTERVAL);
    return interval;
}

// it's the number of samples, so anything else from an edited or damaged file could end in a calibration without any
static CalibrationSpeed toCalibrationSpeed(const uint64_t saved)
{
    for (const auto speed : { CalibrationSpeed::FAST, CalibrationSpeed::SLOW, CalibrationSpeed::VERY_SLOW }) {
        if ((uint64_t)speed == saved)
            return speed;
    }
    return CalibrationSpeed::FAST;
}

bool CalibrationManager::loadConfig()
{
    using namespace spacecal::config::versioned;
    const Configuration* pConfig = spacecal::ConfigurationManager::getInstance()->getConfiguration();

    m_stationLinks.clear();
    for (const auto& saved : pConfig->station_links) {
        const auto& to = saved.to;
        LearnedStationLink learned { saved.from, to.serial, { { Eigen::Quaterniond(to.qw, to.qx, to.qy, to.qz), Eigen::Vector3d(to.x, to.y, to.z) }, std::min(saved.seconds, station_hold::k_LINK_MAX_SECONDS) } };
        if (station_hold::isUsable(learned.link.relative) && learned.link.seconds > 0.0)
            m_stationLinks.push_back(learned);
    }

    // no calibrations found
    if (pConfig->calibrations.size() == 0) {
        return false;
    }

    // we need N calibrations
    this->m_calibrations.resize(pConfig->calibrations.size());

    // now load the calibration data
    for (size_t i = 0; i < pConfig->calibrations.size(); i++) {
        this->m_calibrations[i].isActive = pConfig->calibrations[i].is_active;
        // if a calibration was active we assume that the calibration is valid otherwise it wont apply
        this->m_calibrations[i].calibrationError = pConfig->calibrations[i].is_active ? CalibrationError::None : CalibrationError::Unknown;

        // copy device props
        this->m_calibrations[i].targetDevice.deviceModel = pConfig->calibrations[i].target_device.model;
        this->m_calibrations[i].targetDevice.deviceSerialNumber = pConfig->calibrations[i].target_device.serial;
        this->m_calibrations[i].targetDevice.trackingSystem = pConfig->calibrations[i].target_device.tracking_system;

        this->m_calibrations[i].referenceDevice.deviceModel = pConfig->calibrations[i].reference_device.model;
        this->m_calibrations[i].referenceDevice.deviceSerialNumber = pConfig->calibrations[i].reference_device.serial;
        this->m_calibrations[i].referenceDevice.trackingSystem = pConfig->calibrations[i].reference_device.tracking_system;

        this->m_calibrations[i].isRelativeCalibration = pConfig->calibrations[i].anchor_mode == Configuration_Latest::AnchorMode::HmdRelative;
        this->m_calibrations[i].calibrationSpeed = toCalibrationSpeed(pConfig->calibrations[i].calibration_speed);

        // calibrated transform mapping
        // @TODO: should we make a helper func?
        this->m_calibrations[i].calibratedTranslation.x() = pConfig->calibrations[i].calibrated_transform.x;
        this->m_calibrations[i].calibratedTranslation.y() = pConfig->calibrations[i].calibrated_transform.y;
        this->m_calibrations[i].calibratedTranslation.z() = pConfig->calibrations[i].calibrated_transform.z;

        double rollRad = pConfig->calibrations[i].calibrated_transform.roll * (EIGEN_PI / 180.0);
        double pitchRad = pConfig->calibrations[i].calibrated_transform.pitch * (EIGEN_PI / 180.0);
        double yawRad = pConfig->calibrations[i].calibrated_transform.yaw * (EIGEN_PI / 180.0);

        this->m_calibrations[i].calibratedRotation = (Eigen::AngleAxisd(yawRad, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitchRad, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(rollRad, Eigen::Vector3d::UnitX())).normalized();

        // 0 or less from an edited file would put every tracker in one spot, or mirror them
        const double savedScale = pConfig->calibrations[i].scale;
        this->m_calibrations[i].calibratedScale = savedScale > 0.0 ? savedScale : 1.0;

        // @TODO: commit relative shit
        this->m_calibrations[i].relativeTranslation.x() = pConfig->calibrations[i].relative_transform.x;
        this->m_calibrations[i].relativeTranslation.y() = pConfig->calibrations[i].relative_transform.y;
        this->m_calibrations[i].relativeTranslation.z() = pConfig->calibrations[i].relative_transform.z;

        double rel_rollRad = pConfig->calibrations[i].relative_transform.roll * (EIGEN_PI / 180.0);
        double rel_pitchRad = pConfig->calibrations[i].relative_transform.pitch * (EIGEN_PI / 180.0);
        double rel_yawRad = pConfig->calibrations[i].relative_transform.yaw * (EIGEN_PI / 180.0);

        this->m_calibrations[i].relativeRotation = (Eigen::AngleAxisd(rel_yawRad, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(rel_pitchRad, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(rel_rollRad, Eigen::Vector3d::UnitX())).normalized();

        if (pConfig->calibrations[i].continuous.is_active) {
            this->m_calibrations[i].state = CalibrationState::CONTINUOUS_IDLE;
        }
        this->m_calibrations[i].hideContinuousTracker = pConfig->calibrations[i].continuous.hide_reference_tracker;

        this->m_calibrations[i].autoFixPlayspaceJumps = pConfig->calibrations[i].attempt_auto_fix_playspace_jumps;
        this->m_calibrations[i].enforceMinimumRotationVariance = pConfig->calibrations[i].enforce_minimum_rotation_variance;

        this->m_calibrations[i].holdBaseStations = pConfig->calibrations[i].hold_base_stations;
        this->m_calibrations[i].realignAfterSleep = pConfig->calibrations[i].realign_after_sleep;
        this->m_calibrations[i].realignAfterRestart = pConfig->calibrations[i].realign_after_restart;
        this->m_calibrations[i].realignWithTPose = pConfig->calibrations[i].realign_with_t_pose;
        this->m_calibrations[i].realignAnyTimeTPose = pConfig->calibrations[i].realign_any_time_t_pose;
        this->m_calibrations[i].realignManualTPose = pConfig->calibrations[i].realign_manual_t_pose;
        this->m_calibrations[i].realignHeight = pConfig->calibrations[i].realign_height;
        this->m_calibrations[i].realignTurnFromWalk = pConfig->calibrations[i].realign_turn_from_walk;
        this->m_calibrations[i].realignWithTouch = pConfig->calibrations[i].realign_with_touch;
        this->m_calibrations[i].rememberWornTrackers = pConfig->calibrations[i].remember_worn_trackers.value_or(pConfig->calibrations[i].realign_any_time_t_pose);
        this->m_calibrations[i].undoHeadsetJumps = pConfig->calibrations[i].undo_headset_jumps;
        this->m_calibrations[i].restartStuckTrackers = pConfig->calibrations[i].restart_stuck_trackers;
        std::vector<Eigen::Vector3d> room;
        for (const auto& p : pConfig->calibrations[i].room_boundary)
            room.emplace_back(p.x, p.y, p.z);
        this->m_calibrations[i].m_savedRoom = room;
        this->m_calibrations[i].m_realignedRotation = this->m_calibrations[i].calibratedRotation;
        this->m_calibrations[i].m_realignedTranslation = this->m_calibrations[i].calibratedTranslation;
        this->m_calibrations[i].realigner.reset();
        if (this->m_calibrations[i].realignAfterRestart)
            this->m_calibrations[i].realigner.startFrom(std::move(room), pConfig->calibrations[i].room_map);
        wake::Worn worn { pConfig->calibrations[i].worn_head_height, {}, pConfig->calibrations[i].worn_from_neck };
        for (const auto& t : pConfig->calibrations[i].worn_trackers)
            worn.trackers[t.serial] = { t.x, t.y, t.z };
        if (worn.headHeight > 0.0)
            this->m_calibrations[i].realigner.startWorn(std::move(worn));
        this->m_calibrations[i].realigner.onStart();

        this->m_calibrations[i].stationReferences.clear();
        for (const auto& saved : pConfig->calibrations[i].station_references) {
            StationReference station { saved.serial, { Eigen::Quaterniond(saved.qw, saved.qx, saved.qy, saved.qz), Eigen::Vector3d(saved.x, saved.y, saved.z) } };
            if (station_hold::isUsable(station.frame))
                this->m_calibrations[i].stationReferences.push_back(station);
        }
    }

    return true;
}

void CalibrationManager::saveConfig() const
{
    using namespace spacecal::config::versioned;
    Configuration* pConfig = spacecal::ConfigurationManager::getInstance()->getConfiguration();

    // we need N calibrations
    pConfig->calibrations.resize(this->m_calibrations.size());

    for (size_t i = 0; i < pConfig->calibrations.size(); i++) {
        // also while its devices are off, or saving a setting then would throw the calibration away
        pConfig->calibrations[i].is_active = this->m_calibrations[i].isActive || (pConfig->wait_for_late_devices && this->m_calibrations[i].isValidCalibration());

        // copy device props
        pConfig->calibrations[i].target_device.model = this->m_calibrations[i].targetDevice.deviceModel;
        pConfig->calibrations[i].target_device.serial = this->m_calibrations[i].targetDevice.deviceSerialNumber;
        pConfig->calibrations[i].target_device.tracking_system = this->m_calibrations[i].targetDevice.trackingSystem;

        pConfig->calibrations[i].reference_device.model = this->m_calibrations[i].referenceDevice.deviceModel;
        pConfig->calibrations[i].reference_device.serial = this->m_calibrations[i].referenceDevice.deviceSerialNumber;
        pConfig->calibrations[i].reference_device.tracking_system = this->m_calibrations[i].referenceDevice.trackingSystem;

        pConfig->calibrations[i].calibration_speed = (uint64_t)this->m_calibrations[i].calibrationSpeed;
        // relative RELIES on continuous, so enforce it here
        pConfig->calibrations[i].anchor_mode = (this->m_calibrations[i].isRelativeCalibration && this->m_calibrations[i].isContinuousCalibration()) ? Configuration_Latest::AnchorMode::HmdRelative : Configuration_Latest::AnchorMode::FixedWorld;

        // calibrated transform mapping
        // @TODO: should we make a helper func?
        pConfig->calibrations[i].calibrated_transform.x = (float)this->m_calibrations[i].calibratedTranslation.x();
        pConfig->calibrations[i].calibrated_transform.y = (float)this->m_calibrations[i].calibratedTranslation.y();
        pConfig->calibrations[i].calibrated_transform.z = (float)this->m_calibrations[i].calibratedTranslation.z();

        Eigen::Vector3d euler = this->m_calibrations[i].calibratedRotation.toRotationMatrix().canonicalEulerAngles(2, 1, 0);
        pConfig->calibrations[i].calibrated_transform.yaw = static_cast<float>(euler[0] * 180.0 / EIGEN_PI);
        pConfig->calibrations[i].calibrated_transform.pitch = static_cast<float>(euler[1] * 180.0 / EIGEN_PI);
        pConfig->calibrations[i].calibrated_transform.roll = static_cast<float>(euler[2] * 180.0 / EIGEN_PI);

        pConfig->calibrations[i].scale = (float)this->m_calibrations[i].calibratedScale;

        pConfig->calibrations[i].relative_transform.x = (float)this->m_calibrations[i].relativeTranslation.x();
        pConfig->calibrations[i].relative_transform.y = (float)this->m_calibrations[i].relativeTranslation.y();
        pConfig->calibrations[i].relative_transform.z = (float)this->m_calibrations[i].relativeTranslation.z();

        Eigen::Vector3d rel_euler = this->m_calibrations[i].relativeRotation.toRotationMatrix().canonicalEulerAngles(2, 1, 0);
        pConfig->calibrations[i].relative_transform.yaw = static_cast<float>(rel_euler[0] * 180.0 / EIGEN_PI);
        pConfig->calibrations[i].relative_transform.pitch = static_cast<float>(rel_euler[1] * 180.0 / EIGEN_PI);
        pConfig->calibrations[i].relative_transform.roll = static_cast<float>(rel_euler[2] * 180.0 / EIGEN_PI);

        pConfig->calibrations[i].continuous.is_active = this->m_calibrations[i].isContinuousCalibration();
        pConfig->calibrations[i].continuous.hide_reference_tracker = this->m_calibrations[i].hideContinuousTracker;

        pConfig->calibrations[i].attempt_auto_fix_playspace_jumps = this->m_calibrations[i].autoFixPlayspaceJumps;
        pConfig->calibrations[i].enforce_minimum_rotation_variance = this->m_calibrations[i].enforceMinimumRotationVariance;

        pConfig->calibrations[i].hold_base_stations = this->m_calibrations[i].holdBaseStations;
        pConfig->calibrations[i].realign_after_sleep = this->m_calibrations[i].realignAfterSleep;
        pConfig->calibrations[i].realign_after_restart = this->m_calibrations[i].realignAfterRestart;
        pConfig->calibrations[i].realign_with_t_pose = this->m_calibrations[i].realignWithTPose;
        pConfig->calibrations[i].realign_any_time_t_pose = this->m_calibrations[i].realignAnyTimeTPose;
        pConfig->calibrations[i].realign_manual_t_pose = this->m_calibrations[i].realignManualTPose;
        pConfig->calibrations[i].realign_height = this->m_calibrations[i].realignHeight;
        pConfig->calibrations[i].realign_turn_from_walk = this->m_calibrations[i].realignTurnFromWalk;
        pConfig->calibrations[i].realign_with_touch = this->m_calibrations[i].realignWithTouch;
        pConfig->calibrations[i].remember_worn_trackers = this->m_calibrations[i].rememberWornTrackers;
        pConfig->calibrations[i].undo_headset_jumps = this->m_calibrations[i].undoHeadsetJumps;
        pConfig->calibrations[i].restart_stuck_trackers = this->m_calibrations[i].restartStuckTrackers;
        pConfig->calibrations[i].room_boundary.clear();
        pConfig->calibrations[i].room_map = this->m_calibrations[i].realigner.roomMap();
        for (const auto& p : this->m_calibrations[i].realigner.room())
            pConfig->calibrations[i].room_boundary.push_back({ p.x(), p.y(), p.z() });
        const auto& worn = this->m_calibrations[i].realigner.worn();
        pConfig->calibrations[i].worn_head_height = worn.headHeight;
        pConfig->calibrations[i].worn_from_neck = worn.fromNeck;
        pConfig->calibrations[i].worn_trackers.clear();
        for (const auto& [serial, p] : worn.trackers)
            pConfig->calibrations[i].worn_trackers.push_back({ serial, p.x(), p.y(), p.z() });
        pConfig->calibrations[i].station_references.clear();
        for (const auto& station : this->m_calibrations[i].stationReferences) {
            const auto& f = station.frame;
            pConfig->calibrations[i].station_references.push_back({ station.serial, f.pos.x(), f.pos.y(), f.pos.z(), f.rot.w(), f.rot.x(), f.rot.y(), f.rot.z() });
        }
    }

    ConfigurationError err = spacecal::ConfigurationManager::getInstance()->saveConfiguration();
    if (err != ConfigurationError::Ok) {
        LOG_WARNING("Failed to write calibration, got {}", (uint32_t)err);
    }
}
}
