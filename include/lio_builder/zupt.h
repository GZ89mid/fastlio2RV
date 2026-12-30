#pragma once

#include <Eigen/Dense>
#include <cmath>

namespace fastlio
{
struct ZuptParams
{
    bool enabled = false;
    double duration = 0.6;             // Required continuous stationary time [s].
    double max_speed = 0.04;           // Estimated speed gate [m/s].
    double max_gyro = 0.03;            // Bias-corrected angular-rate gate [rad/s].
    double max_acc = 0.35;             // Gravity-compensated acceleration gate [m/s^2].
    double sigma = 0.03;               // Zero-velocity measurement std. dev. [m/s].
    double max_imu_gap = 0.05;         // Break the stationary window on larger gaps [s].
    int min_samples = 20;              // Minimum IMU samples in a stationary window.
    int min_matched_points = 30;       // Minimum LiDAR constraints before applying ZUPT.
};

class StationaryDetector
{
public:
    void reset()
    {
        start_time_ = 0.0;
        last_time_ = 0.0;
        sample_count_ = 0;
        tracking_ = false;
    }

    bool update(const ZuptParams &params, double time, double speed,
                double gyro_norm, double accel_residual_norm)
    {
        if (!params.enabled || !std::isfinite(time) || !std::isfinite(speed) ||
            !std::isfinite(gyro_norm) || !std::isfinite(accel_residual_norm) ||
            !(params.duration > 0.0) || !(params.max_imu_gap > 0.0) ||
            !(params.max_speed > 0.0) || !(params.max_gyro > 0.0) ||
            !(params.max_acc > 0.0) || !(params.sigma > 0.0) ||
            params.min_samples < 1 || params.min_matched_points < 0 ||
            speed < 0.0 || gyro_norm < 0.0 || accel_residual_norm < 0.0 ||
            speed >= params.max_speed || gyro_norm >= params.max_gyro ||
            accel_residual_norm >= params.max_acc)
        {
            reset();
            return false;
        }

        if (tracking_)
        {
            const double dt = time - last_time_;
            if (!(dt > 0.0) || dt > params.max_imu_gap)
                reset();
        }

        if (!tracking_)
        {
            start_time_ = time;
            sample_count_ = 0;
            tracking_ = true;
        }
        last_time_ = time;
        ++sample_count_;

        return sample_count_ >= params.min_samples &&
               time - start_time_ >= params.duration;
    }

private:
    double start_time_ = 0.0;
    double last_time_ = 0.0;
    int sample_count_ = 0;
    bool tracking_ = false;
};

// Apply a zero-velocity observation to the complete 23-DoF ESKF tangent
// covariance. The caller applies the returned correction with state.boxplus()
// and performs the corresponding SO(3)/S2 covariance reset.
inline bool zeroVelocityUpdate(const Eigen::Vector3d &velocity,
                               Eigen::Matrix<double, 23, 1> &correction,
                               Eigen::Matrix<double, 23, 23> &covariance,
                               double sigma)
{
    if (!velocity.allFinite() || !covariance.allFinite() ||
        !std::isfinite(sigma) || !(sigma > 0.0))
        return false;

    const Eigen::Matrix<double, 23, 23> prior_covariance =
        0.5 * (covariance + covariance.transpose());
    const Eigen::Matrix3d measurement_covariance =
        Eigen::Matrix3d::Identity() * (sigma * sigma);
    const Eigen::Matrix3d innovation_covariance =
        prior_covariance.block<3, 3>(12, 12) + measurement_covariance;
    Eigen::LDLT<Eigen::Matrix3d> solver(innovation_covariance);
    if (solver.info() != Eigen::Success || !solver.isPositive())
        return false;

    // H selects velocity at tangent indices [12, 15).
    const Eigen::Matrix<double, 23, 3> gain =
        solver.solve(prior_covariance.block<3, 23>(12, 0)).transpose();
    Eigen::Matrix<double, 23, 1> candidate_correction = -gain * velocity;

    Eigen::Matrix<double, 23, 23> residual =
        Eigen::Matrix<double, 23, 23>::Identity();
    residual.block<23, 3>(0, 12) -= gain;
    Eigen::Matrix<double, 23, 23> candidate_covariance =
        residual * prior_covariance * residual.transpose() +
        gain * measurement_covariance * gain.transpose();
    candidate_covariance =
        (0.5 * (candidate_covariance + candidate_covariance.transpose())).eval();

    if (!candidate_correction.allFinite() || !candidate_covariance.allFinite())
        return false;

    correction = candidate_correction;
    covariance = candidate_covariance;
    return true;
}
} // namespace fastlio
