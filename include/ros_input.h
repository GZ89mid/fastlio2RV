#pragma once

#include "lio_builder/lio_builder.h"

namespace fastlio
{
LioParams readLioParams(rclcpp::Node &node);

// Input callbacks use a separate group so slow scans and services cannot starve
// IMU delivery. Services and the LIO timer remain mutually exclusive.
class RosInput
{
public:
    explicit RosInput(rclcpp::Node &node);
    void spin(std::function<void(const MeasureGroup &)> on_scan);

private:
    rclcpp::Node &node_;
    double rate_;
    rclcpp::CallbackGroup::SharedPtr input_group_;
    std::mutex queue_mutex_;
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
