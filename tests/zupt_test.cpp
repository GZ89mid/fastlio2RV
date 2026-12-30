#include "lio_builder/zupt.h"

#include <cassert>
#include <cmath>
#include <limits>

int main()
{
    fastlio::StationaryDetector detector;
    fastlio::ZuptParams params;
    params.enabled = true;
    params.duration = 0.6;
    params.max_imu_gap = 0.05;
    params.min_samples = 20;

    // A continuous still window is accepted only after both time and sample
    // count requirements are met.
    bool stationary = false;
    for (int i = 0; i <= 60; ++i)
        stationary = detector.update(params, i * 0.01, 0.01, 0.001, 0.05);
    assert(stationary);

    // Motion, invalid data, duplicate/backward time, and an IMU gap each break
    // the candidate window.
    assert(!detector.update(params, 0.61, 0.1, 0.0, 0.0));
    assert(!detector.update(params, 0.62, 0.0, 0.0, 0.0));
    assert(!detector.update(params, 1.50, 0.0, 0.0, 0.0));
    assert(!detector.update(params, 1.51, 0.0, 0.1, 0.0));
    assert(!detector.update(params, 1.52, 0.0, 0.0, 1.0));
    assert(!detector.update(params, 1.53, 0.0, 0.0,
                            std::numeric_limits<double>::quiet_NaN()));

    detector.reset();
    assert(!detector.update(params, 2.0, 0.0, 0.0, 0.0));
    assert(!detector.update(params, 2.06, 0.0, 0.0, 0.0)); // > max_imu_gap
    for (int i = 1; i <= 60; ++i)
        stationary = detector.update(params, 2.06 + i * 0.01, 0.0, 0.0, 0.0);
    assert(stationary);

    // Time alone is insufficient if the IMU stream is too sparse.
    detector.reset();
    params.min_samples = 20;
    stationary = false;
    for (int i = 0; i <= 15; ++i)
        stationary = detector.update(params, 3.0 + i * 0.04, 0.0, 0.0, 0.0);
    assert(!stationary);

    // Duplicate timestamps cannot extend a stationary window.
    detector.reset();
    params.min_samples = 2;
    assert(!detector.update(params, 4.0, 0.0, 0.0, 0.0));
    assert(!detector.update(params, 4.0, 0.0, 0.0, 0.0));
    assert(!detector.update(params, 4.61, 0.0, 0.0, 0.0));

    Eigen::Vector3d velocity(0.02, 0.0, 0.0);
    Eigen::Matrix<double, 23, 23> covariance =
        Eigen::Matrix<double, 23, 23>::Identity();
    covariance(0, 12) = covariance(12, 0) = 0.5;
    covariance(5, 12) = covariance(12, 5) = 0.2;
    Eigen::Matrix<double, 23, 1> correction;
    assert(fastlio::zeroVelocityUpdate(velocity, correction, covariance, 1.0));
    assert(std::abs(correction(12) + 0.01) < 1e-10);
    assert(std::abs(correction(0) + 0.005) < 1e-10);
    assert(std::abs(correction(5) + 0.002) < 1e-10);
    assert(covariance.isApprox(covariance.transpose()));
    assert(covariance.llt().info() == Eigen::Success);
    assert(std::abs(covariance(12, 12) - 0.5) < 1e-10);

    const auto covariance_before_invalid_update = covariance;
    assert(!fastlio::zeroVelocityUpdate(velocity, correction, covariance, 0.0));
    assert(covariance.isApprox(covariance_before_invalid_update));
}
