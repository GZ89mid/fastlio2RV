#pragma once

#include "lio_builder/lio_builder.h"
#include <condition_variable>

namespace fastlio
{
LioParams readLioParams(rclcpp::Node &node);

// Input callbacks use a separate group so slow scans and services cannot starve
// IMU delivery. Services and scan processing always run mutually exclusively.
class RosInput
{
public:
    enum class Mode { TimerOnly, EventCapable };
    explicit RosInput(rclcpp::Node &node, Mode mode = Mode::TimerOnly);
    void spin(std::function<void(const MeasureGroup &)> on_scan);

private:
    void spinEvents(const std::function<void(const MeasureGroup &)> &on_scan);
    bool scanReady() const;
    void notifyScan();
    rclcpp::Node &node_;
    double rate_;
    bool events_ = false;
    double last_ready_ = -1;
    rclcpp::CallbackGroup::SharedPtr input_group_;
    std::mutex queue_mutex_;
    std::condition_variable scan_ready_;
    ImuData imu_;
    LivoxData lidar_;
    MeasureGroup group_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
#ifdef FASTLIO_HAS_LIVOX
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr custom_sub_;
#endif
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
};
} // namespace fastlio
