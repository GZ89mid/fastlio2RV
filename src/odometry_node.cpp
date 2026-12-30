// SPDX-License-Identifier: MIT
#include "ros_input.h"
#include "lio_builder/pose_output.hpp"
#ifdef FASTLIO_K3_FRONT
#include "lio_builder/k3_stage_trace.hpp"
#include <time.h>
#endif

#include <pcl/io/pcd_io.h>
#include <tf2_ros/transform_broadcaster.h>

#include <cstdio>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>

namespace
{
#ifdef FASTLIO_K3_FRONT
long long traceTime()
{
    if (!k3trace::enabled()) return 0;
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return 1000000000LL * ts.tv_sec + ts.tv_nsec;
}
#endif

// Called only after the executor stops and only for synchronously rebuilt
// trees. This snapshot contains the active local map in odometry coordinates.
void saveLocalMap(fastlio::LIOBuilder &lio, const std::string &file)
{
    if (std::filesystem::exists(file))
        throw std::runtime_error("Refusing to overwrite local map " + file);
    const auto tree = lio.getIKDtree();
    fastlio::PointVector points;
    tree->flatten(tree->Root_Node, points, NOT_RECORD);
    if (points.empty())
        throw std::runtime_error("Cannot save an empty local map");

    // Only XYZ and intensity are defined for every point in the local tree.
    pcl::PointCloud<pcl::PointXYZI> cloud;
    cloud.reserve(points.size());
    for (const auto &p : points)
    {
        pcl::PointXYZI q;
        q.x = p.x;
        q.y = p.y;
        q.z = p.z;
        q.intensity = p.intensity;
        cloud.push_back(q);
    }
    if (pcl::io::savePCDFileBinaryCompressed(file, cloud) != 0)
        throw std::runtime_error("Failed to write local map " + file);
    std::fprintf(stderr, "Local map saved: points=%zu path=%s\n", cloud.size(), file.c_str());
}

void run(const rclcpp::Node::SharedPtr &node)
{
    fastlio::RosInput input(*node, fastlio::RosInput::Mode::EventCapable);
    auto params = fastlio::readLioParams(*node);
    const auto local = node->declare_parameter<std::string>("local_frame", "local");
    const auto body = node->declare_parameter<std::string>("body_frame", "body");
    const auto file = node->declare_parameter<std::string>("save_local_pcd", "");
    if (local.empty() || body.empty() || local == body)
        throw std::invalid_argument("Set distinct nonempty local_frame and body_frame");
    if (!file.empty() && params.async_map_rebuild)
        throw std::invalid_argument("save_local_pcd requires lio_builder.async_map_rebuild=false");
    if (!file.empty() && std::filesystem::exists(file))
        throw std::invalid_argument("Choose a new filename for save_local_pcd");

    fastlio::LIOBuilder lio(params);
    tf2_ros::TransformBroadcaster tf(node);
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    const auto odom = node->create_publisher<nav_msgs::msg::Odometry>("slam_odom", qos);
    const auto body_cloud = node->create_publisher<sensor_msgs::msg::PointCloud2>("body_cloud", qos);
    const auto local_cloud = node->create_publisher<sensor_msgs::msg::PointCloud2>("local_cloud", qos);
    std::size_t poses = 0;
    fastlio::PoseOutput output;

    input.spin([&](const MeasureGroup &meas) {
        const auto epoch = std::chrono::steady_clock::now();
#ifdef FASTLIO_K3_FRONT
        const auto begin = traceTime();
        long long mapped = 0, published = 0;
#endif
        const double stamp = meas.lidar_time_end;
        bool emitted = false;
        const auto publish = [&] {
#ifdef FASTLIO_K3_FRONT
            mapped = traceTime();
#endif
            const auto state = lio.currentState();
            const Eigen::Matrix3d rot = state.rot.toRotationMatrix();
            output.publish(meas.synced, stamp, epoch,
                [&tf, odom, transform=eigen2Transform(rot, state.pos, local, body, stamp),
                 msg=eigen2Odometry(rot, state.pos, local, body, stamp)] {
                    tf.sendTransform(transform);
                    odom->publish(msg);
                });
#ifdef FASTLIO_K3_FRONT
            published = traceTime();
#endif
            ++poses;
            emitted = true;
        };
        if (lio.earlyPoseEnabled()) lio.mapping(meas, publish);
        else
        {
            lio.mapping(meas);
            if (lio.currentStatus() != fastlio::Status::INITIALIZE) publish();
        }
        if (!emitted) return;
        if (body_cloud->get_subscription_count())
            body_cloud->publish(pcl2msg(lio.cloudUndistortedBody(), body, stamp));
        if (local_cloud->get_subscription_count())
            local_cloud->publish(pcl2msg(lio.cloudWorld(), local, stamp));
#ifdef FASTLIO_K3_FRONT
        if (k3trace::enabled())
            std::fprintf(stderr, "K3_FRAME synced=%zu begin_ns=%lld mapped_ns=%lld lock_ns=0 published_ns=%lld done_ns=%lld end_ns=%lld\n",
                         meas.synced, begin, mapped, published, traceTime(), static_cast<long long>(stamp * 1e9));
#endif
    });

    output.finish();
    RCLCPP_INFO(node->get_logger(), "ZUPT updates: %zu", lio.zuptCount());
    RCLCPP_INFO(node->get_logger(), "Odometry totals: poses=%zu", poses);
    if (!file.empty()) saveLocalMap(lio, file);
}
} // namespace

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    int result = 0;
    try
    {
        run(std::make_shared<rclcpp::Node>("odometry_node"));
    }
    catch (const std::exception &e)
    {
        std::fprintf(stderr, "odometry_node: %s\n", e.what());
        result = 1;
    }
    if (rclcpp::ok()) rclcpp::shutdown();
    return result;
}
