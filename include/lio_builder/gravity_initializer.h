#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

namespace fastlio
{
struct GravityInitParams
{
    double duration = 1.0;             // Required stationary window [s].
    double max_imu_gap = 0.05;         // Continuity limit [s].
    int min_samples = 100;
    double max_gyro_norm = 0.08;       // Raw gyro includes the unknown bias [rad/s].
    double acc_norm_tolerance = 1.5;   // |norm(acc) - g| [m/s^2].
    double max_acc_stddev = 0.4;       // Robust-window RMS deviation [m/s^2].
};

// Static-window gravity/bias initialization. Unlike a short fixed sample
// average, this waits for a continuous low-motion window and uses component
// medians so isolated IMU spikes do not rotate the initial world frame.
class GravityInitializer
{
public:
    enum class Status
    {
        COLLECTING,
        READY,
        INVALID_SAMPLE,
        TIME_GAP
    };

    void reset()
    {
        samples_.clear();
        status_ = Status::COLLECTING;
        last_gap_ = 0.0;
    }

    Status status() const { return status_; }
    double lastGap() const { return last_gap_; }

    bool addSample(double time, const Eigen::Vector3d &acc,
                   const Eigen::Vector3d &gyro, const GravityInitParams &params)
    {
        if (!std::isfinite(time) || !acc.allFinite() || !gyro.allFinite() ||
            !(params.duration > 0.0) || !(params.max_imu_gap > 0.0) ||
            params.min_samples < 1 || !(params.max_gyro_norm > 0.0) ||
            !(params.acc_norm_tolerance > 0.0) || !(params.max_acc_stddev > 0.0) ||
            gyro.norm() > params.max_gyro_norm ||
            std::abs(acc.norm() - 9.81) > params.acc_norm_tolerance)
        {
            reset();
            status_ = Status::INVALID_SAMPLE;
            return false;
        }

        bool time_gap = false;
        if (!samples_.empty())
        {
            const double dt = time - samples_.back().time;
            if (!(dt > 0.0) || dt > params.max_imu_gap)
            {
                reset();
                last_gap_ = dt;
                status_ = Status::TIME_GAP;
                time_gap = true;
            }
        }

        samples_.push_back({time, acc, gyro});
        // Keep the shortest trailing window that still spans the requested
        // duration. Popping until the span is <= duration makes it strictly
        // shorter than duration for normal IMU periods, so initialization can
        // never become ready.
        while (samples_.size() > 1 &&
               samples_.back().time - samples_[1].time > params.duration + 1e-6)
            samples_.pop_front();

        if (static_cast<int>(samples_.size()) < params.min_samples ||
            samples_.back().time - samples_.front().time < params.duration)
        {
            if (!time_gap)
                status_ = Status::COLLECTING;
            return false;
        }

        const Eigen::Vector3d acc_center = componentMedian(true);
        double squared_deviation = 0.0;
        for (const auto &sample : samples_)
            squared_deviation += (sample.acc - acc_center).squaredNorm();
        const double rms_deviation = std::sqrt(squared_deviation / samples_.size());
        status_ = (std::isfinite(rms_deviation) && rms_deviation <= params.max_acc_stddev)
                      ? Status::READY : Status::COLLECTING;
        return status_ == Status::READY;
    }

    Eigen::Vector3d meanAcc() const { return componentMedian(true); }
    Eigen::Vector3d meanGyro() const { return componentMedian(false); }
    std::size_t sampleCount() const { return samples_.size(); }

private:
    struct Sample
    {
        double time;
        Eigen::Vector3d acc;
        Eigen::Vector3d gyro;
    };

    Eigen::Vector3d componentMedian(bool use_acc) const
    {
        Eigen::Vector3d result = Eigen::Vector3d::Zero();
        if (samples_.empty())
            return result;
        for (int axis = 0; axis < 3; ++axis)
        {
            std::vector<double> values;
            values.reserve(samples_.size());
            for (const auto &sample : samples_)
                values.push_back(use_acc ? sample.acc[axis] : sample.gyro[axis]);
            std::sort(values.begin(), values.end());
            const std::size_t middle = values.size() / 2;
            result[axis] = values.size() % 2 ? values[middle]
                                              : 0.5 * (values[middle - 1] + values[middle]);
        }
        return result;
    }

    std::deque<Sample> samples_;
    Status status_ = Status::COLLECTING;
    double last_gap_ = 0.0;
};
} // namespace fastlio
