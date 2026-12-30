#include "lio_builder/gravity_initializer.h"

#include <cassert>
#include <cmath>

int main()
{
    fastlio::GravityInitializer initializer;
    fastlio::GravityInitParams params;
    params.duration = 1.0;
    params.max_imu_gap = 0.05;
    params.min_samples = 100;
    const Eigen::Vector3d acc(0.05, -0.09, 9.81);
    const Eigen::Vector3d gyro(0.002, -0.001, 0.003);

    bool ready = false;
    // Simulate scans delivering groups of IMU samples. Include a 50.1 ms
    // boundary gap, as observed in C01 replay, which exceeds max_imu_gap and
    // must reset the candidate window rather than silently relaxing the gate.
    double time = 10.0;
    for (int i = 0; i < 120; ++i, time += 0.005)
        ready = initializer.addSample(time, acc, gyro, params);
    assert(!ready);
    time += 0.0501;
    ready = initializer.addSample(time, acc, gyro, params);
    assert(!ready);
    assert(initializer.status() == fastlio::GravityInitializer::Status::TIME_GAP);

    // A healthy stream reaches both the duration and sample-count thresholds.
    for (int i = 1; i <= 240; ++i)
    {
        time += 0.005;
        ready = initializer.addSample(time, acc, gyro, params);
        if (ready)
            break;
    }
    assert(ready);
    assert(initializer.status() == fastlio::GravityInitializer::Status::READY);
    assert(initializer.sampleCount() >= static_cast<std::size_t>(params.min_samples));
    assert(initializer.meanAcc().isApprox(acc, 1e-12));
    assert(initializer.meanGyro().isApprox(gyro, 1e-12));

    // A genuine gap and a motion sample independently restart initialization.
    initializer.reset();
    assert(!initializer.addSample(20.0, acc, gyro, params));
    assert(!initializer.addSample(20.07, acc, gyro, params));
    assert(initializer.status() == fastlio::GravityInitializer::Status::TIME_GAP);
    Eigen::Vector3d moving_acc = acc;
    Eigen::Vector3d invalid_gyro(0.1, 0.0, 0.0);
    moving_acc.x() += 0.1;
    assert(!initializer.addSample(20.075, moving_acc, invalid_gyro, params));
    assert(initializer.status() == fastlio::GravityInitializer::Status::INVALID_SAMPLE);
}
