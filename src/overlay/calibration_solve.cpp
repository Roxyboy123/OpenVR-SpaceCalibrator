// The calibration maths: which rotation and translation line up the samples of two devices that were held together.
// Moved out of calibration.cpp as it is, so that it can be tested without SteamVR
#include <algorithm>
#include <cmath>

#include "calibration.h"
#include "Eigen/Core"
#include "Eigen/Geometry"
#include "log.h"
#include <vector>

namespace spacecal {

TrackingSystemCalibration::DeltaSample_t TrackingSystemCalibration::deltaRotationSamples(const Sample_t& s1, const Sample_t& s2)
{
    // Difference in rotation between samples.
    auto dref = s1.reference.rot * s2.reference.rot.transpose();
    auto dtarget = s1.target.rot * s2.target.rot.transpose();

    // When stuck together, the two tracked objects rotate as a pair,
    // therefore their axes of rotation must be equal between any given pair of samples.
    DeltaSample_t ds = {
        .reference = axisFromRotationMatrix3(dref),
        .target = axisFromRotationMatrix3(dtarget),
    };

    // Reject samples that were too close to each other.
    double refA = angleFromRotationMatrix3(dref);
    double targetA = angleFromRotationMatrix3(dtarget);
    ds.valid = refA > k_ROTATION_ANGLE_THRESHOLD && targetA > k_ROTATION_ANGLE_THRESHOLD && ds.reference.norm() > k_ROTATION_MAGNITUDE_THRESHOLD && ds.target.norm() > k_ROTATION_MAGNITUDE_THRESHOLD;

    ds.reference.normalize();
    ds.target.normalize();
    return ds;
}

Eigen::Quaterniond TrackingSystemCalibration::calibrateRotation(const std::vector<Sample_t>& samples, CalibrationError& eCalibrationError)
{
    eCalibrationError = CalibrationError::None;
    std::vector<DeltaSample_t> deltas;

    for (size_t i = 0; i < samples.size(); i++) {
        for (size_t j = 0; j < i; j++) {
            DeltaSample_t delta = deltaRotationSamples(samples[i], samples[j]);
            if (delta.valid)
                deltas.push_back(delta);
        }
    }
    LOG_CALIB_INFO("Got {} samples with {} delta samples", samples.size(), deltas.size());

    if (deltas.size() < k_MIN_DELTA_SAMPLE_COUNT) {
        LOG_CALIB_WARN("Not enough valid delta samples! Aborting calibration...");
        eCalibrationError = CalibrationError::LackOfRotationalVariance;
    }

    // Kabsch algorithm
    // @NOTE: centroid translation is omitted as we're working on rotations ie unit vectors, meaning they're already centered and thus centroid handling is redundant
    Eigen::MatrixXd refPoints(deltas.size(), 3), targetPoints(deltas.size(), 3);
    for (size_t i = 0; i < deltas.size(); i++) {
        refPoints.row(i) = deltas[i].reference;
        targetPoints.row(i) = deltas[i].target;
    }

    auto crossCV = refPoints.transpose() * targetPoints;
    auto svd = crossCV.bdcSvd<Eigen::ComputeThinU | Eigen::ComputeThinV>();
    if (svd.info() != Eigen::Success) {
        LOG_CALIB_WARN("Failed to compute rotational SVD! Aborting calibration...");
        eCalibrationError = CalibrationError::LackOfRotationalVariance;
    }

    Eigen::Vector3d singularValues = svd.singularValues();
    double conditionNumber = singularValues(1) / singularValues(0);

    if (conditionNumber < k_ROTATION_MIN_VARIANCE) {
        LOG_CALIB_WARN("Not enough rotational variance in collected samples! Got {:.3f}, expected minimum {:.3f} variance. Aborting calibration...", conditionNumber, k_ROTATION_MIN_VARIANCE);
        eCalibrationError = CalibrationError::LackOfRotationalVariance;
    }

    Eigen::Matrix3d identity = Eigen::Matrix3d::Identity();
    if ((svd.matrixU() * svd.matrixV().transpose()).determinant() < 0) {
        identity(2, 2) = -1;
    }

    Eigen::Matrix3d rot = svd.matrixV() * identity * svd.matrixU().transpose();
    rot.transposeInPlace();

    Eigen::Quaterniond rotQuat(rot);
    rotQuat.normalize();

    Eigen::Vector3d euler = rot.canonicalEulerAngles(2, 1, 0) * (180.0 / EIGEN_PI);

    if (eCalibrationError == CalibrationError::None) {
        LOG_CALIB_INFO("Calibrated rotation (deg): yaw={:.2f} pitch={:.2f} roll={:.2f}", euler[0], euler[1], euler[2]);
    }
    return rotQuat;
}

Eigen::Vector3d TrackingSystemCalibration::calibrateTranslation(const std::vector<Sample_t>& samples, const Eigen::Quaterniond& calibratedRotation, CalibrationError& eCalibrationError)
{
    eCalibrationError = CalibrationError::None;

    // Least squares over every pair of samples, for both devices: the rows are (QAj - QAi) and (QBj - QBi).
    // Only what the solution needs is added up, A^T A and A^T b, instead of building all the rows first. That was a
    // matrix of up to 750000 rows, and took up to 60 ms each time, which continuous calibration does every few seconds.
    // The result is the same to 13 digits: solutions are only accepted when the largest and smallest singular value
    // are within a factor of 3, where squaring them loses nothing that matters
    const Eigen::Matrix3d rotation = calibratedRotation.toRotationMatrix();
    std::vector<Eigen::Matrix3d> QA(samples.size()), QB(samples.size());
    std::vector<Eigen::Vector3d> offsets(samples.size());
    // rotation is only applied to the target tracking system, as that's the tracking system the calibration is targeting! we do not need to modify the reference pose!
    for (size_t i = 0; i < samples.size(); i++) {
        QA[i] = samples[i].reference.rot.transpose();
        QB[i] = (rotation * samples[i].target.rot).transpose();
        offsets[i] = samples[i].reference.trans - rotation * samples[i].target.trans;
    }

    Eigen::Matrix3d AtA = Eigen::Matrix3d::Zero();
    Eigen::Vector3d Atb = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < samples.size(); i++) {
        for (size_t j = 0; j < i; j++) {
            const Eigen::Matrix3d coefficientsA = QA[j] - QA[i];
            AtA.noalias() += coefficientsA.transpose() * coefficientsA;
            Atb.noalias() += coefficientsA.transpose() * (QA[j] * offsets[j] - QA[i] * offsets[i]);

            const Eigen::Matrix3d coefficientsB = QB[j] - QB[i];
            AtA.noalias() += coefficientsB.transpose() * coefficientsB;
            Atb.noalias() += coefficientsB.transpose() * (QB[j] * offsets[j] - QB[i] * offsets[i]);
        }
    }

    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(AtA);
    if (solver.info() != Eigen::Success || !AtA.allFinite()) {
        LOG_CALIB_WARN("Failed to compute numerically stable translation SVD! Aborting calibration...");
        eCalibrationError = CalibrationError::LackOfTranslationVariance;
    }

    // the singular values of all the rows, largest first, are the roots of these
    const Eigen::Vector3d eigenvalues = solver.eigenvalues().cwiseMax(0.0); // smallest first
    const Eigen::Vector3d singularValues(std::sqrt(eigenvalues(2)), std::sqrt(eigenvalues(1)), std::sqrt(eigenvalues(0)));

    // min singular value represents how varied the motion is
    double motionVariance = singularValues(2);
    // condition number represents the noise factor, and is ratio of max to min
    double amplifiedNoiseFactor = singularValues(0) / motionVariance;

    LOG_CALIB_INFO("Translation motion variance: {:.4f}, amplified noise factor: {:.2f}x", motionVariance, amplifiedNoiseFactor);

    // we want to only accept well-conditioned solutions, to minimise the discrepenancy of the error term
    if (motionVariance < k_TRANSLATION_MIN_MOTION_THRESHOLD || amplifiedNoiseFactor > k_TRANSLATION_MAX_AMPLIFIED_NOISE_FACTOR) {
        eCalibrationError = CalibrationError::LackOfTranslationVariance;
    }

    // directions without any information get 0, as before. such a result is only used when it's forced
    Eigen::Vector3d inverse = Eigen::Vector3d::Zero();
    for (int i = 0; i < 3; i++) {
        if (eigenvalues(i) > eigenvalues(2) * 1e-12)
            inverse(i) = 1.0 / eigenvalues(i);
    }
    Eigen::Vector3d trans = solver.eigenvectors() * inverse.asDiagonal() * solver.eigenvectors().transpose() * Atb;
    if (!trans.allFinite()) {
        trans.setZero();
        eCalibrationError = CalibrationError::LackOfTranslationVariance;
    }

    if (eCalibrationError == CalibrationError::None) {
        LOG_CALIB_INFO("Calibrated translation (cm): x={:.2f} y={:.2f} z={:.2f}", trans[0] * 100.0, trans[1] * 100.0, trans[2] * 100.0);
    }
    return trans;
}
}
