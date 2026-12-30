#include "ros_input.h"
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <cstdlib>
#include <exception>
#include <thread>
#ifdef FASTLIO_K3_FRONT
#include <cstdio>
#include <time.h>

namespace
{
// The caller owns queue_mutex_. Use the scan's own end time to join against
// K3_FRAME even when a dropped or invalid scan interrupts the input sequence.
void traceQueuedScan(const LivoxData &lidar)
{
    static const bool enabled = [] {
        const auto *flag = std::getenv("K3_TRACE");
        return flag && std::string(flag) == "1";
    }();
    if (!enabled || lidar.buffer.empty() || lidar.buffer.back().begin != lidar.last_timestamp)
        return;
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    std::fprintf(stderr, "K3_INPUT lidars=%llu queued_ns=%lld pending=%zu end_ns=%lld\n",
                 static_cast<unsigned long long>(lidar.received_count), ts.tv_sec * 1000000000LL + ts.tv_nsec,
                 lidar.buffer.size(), static_cast<long long>(lidar.buffer.back().end * 1e9));
}
}
#endif

namespace fastlio
{
LioParams readLioParams(rclcpp::Node &node)
{
    LioParams p;
    p.det_range = node.declare_parameter<double>("lio_builder.det_range", 100.0);
    p.cube_len = node.declare_parameter<double>("lio_builder.cube_len", 500.0);
    auto &gravity_init = p.gravity_init;
    gravity_init.duration = node.declare_parameter<double>("lio_builder.gravity_init.duration", gravity_init.duration);
    gravity_init.max_imu_gap = node.declare_parameter<double>("lio_builder.gravity_init.max_imu_gap", gravity_init.max_imu_gap);
    gravity_init.min_samples = node.declare_parameter<int>("lio_builder.gravity_init.min_samples", gravity_init.min_samples);
    gravity_init.max_gyro_norm = node.declare_parameter<double>("lio_builder.gravity_init.max_gyro_norm", gravity_init.max_gyro_norm);
    gravity_init.acc_norm_tolerance = node.declare_parameter<double>("lio_builder.gravity_init.acc_norm_tolerance", gravity_init.acc_norm_tolerance);
    gravity_init.max_acc_stddev = node.declare_parameter<double>("lio_builder.gravity_init.max_acc_stddev", gravity_init.max_acc_stddev);
    auto &z = p.zupt;
    z.enabled = node.declare_parameter<bool>("lio_builder.zupt.enabled", z.enabled);
    z.duration = node.declare_parameter<double>("lio_builder.zupt.duration", z.duration);
    z.max_speed = node.declare_parameter<double>("lio_builder.zupt.max_speed", z.max_speed);
    z.max_gyro = node.declare_parameter<double>("lio_builder.zupt.max_gyro", z.max_gyro);
    z.max_acc = node.declare_parameter<double>("lio_builder.zupt.max_acc", z.max_acc);
    z.sigma = node.declare_parameter<double>("lio_builder.zupt.sigma", z.sigma);
    z.max_imu_gap = node.declare_parameter<double>("lio_builder.zupt.max_imu_gap", z.max_imu_gap);
    z.min_samples = node.declare_parameter<int>("lio_builder.zupt.min_samples", z.min_samples);
    z.min_matched_points = node.declare_parameter<int>("lio_builder.zupt.min_matched_points", z.min_matched_points);
    p.near_range = node.declare_parameter<double>("lio_builder.near_range", 0.0);
    p.near_resolution = node.declare_parameter<double>("lio_builder.near_resolution", 0.4);
    p.resolution = node.declare_parameter<double>("lio_builder.resolution", 0.1);
    p.async_map_rebuild = node.declare_parameter<bool>("lio_builder.async_map_rebuild", false);
    p.plane_noise_variance = node.declare_parameter<double>("lio_builder.plane_noise_variance", p.plane_noise_variance);
    p.huber_delta = node.declare_parameter<double>("lio_builder.huber_delta", p.huber_delta);
    p.imu_gyro_cov = node.declare_parameter<double>("lio_builder.imu_gyro_cov", p.imu_gyro_cov);
    p.imu_acc_cov = node.declare_parameter<double>("lio_builder.imu_acc_cov", p.imu_acc_cov);
    p.move_thresh = node.declare_parameter<double>("lio_builder.move_thresh", 1.5);
    // Changing the local frame after initialization would invalidate the map.
    rcl_interfaces::msg::ParameterDescriptor alignment;
    alignment.description = "Align initial roll/pitch to gravity. Both modes estimate gravity and gyro bias.";
    alignment.read_only = true;
    p.align_gravity = node.declare_parameter<bool>("lio_builder.align_gravity", true, alignment);
    RCLCPP_INFO(node.get_logger(), "IMU startup: lio_builder.align_gravity=%s (initial roll/pitch alignment)",
                p.align_gravity ? "true" : "false");
    p.imu_ext_rot = node.declare_parameter<std::vector<double>>("lio_builder.imu_ext_rot", p.imu_ext_rot);
    p.imu_ext_pos = node.declare_parameter<std::vector<double>>("lio_builder.imu_ext_pos", p.imu_ext_pos);

    if (!(p.resolution > 0.0) || p.near_range < 0.0 || p.near_resolution < 0.0)
        throw std::invalid_argument("Invalid LiDAR voxel resolution or near range");
    if (!(p.plane_noise_variance > 0.0) || !(p.huber_delta >= 0.0) ||
        !(p.imu_gyro_cov > 0.0) || !(p.imu_acc_cov > 0.0))
        throw std::invalid_argument("Invalid laser/IMU noise or Huber threshold");
    return p;
}

RosInput::RosInput(rclcpp::Node &node, Mode mode) : node_(node)
{
    const char *rt = std::getenv("K3_RT_INPUT");
    events_ = mode == Mode::EventCapable && rt && rt[0] == '1' && rt[1] == '\0';
    rate_ = node.declare_parameter<double>("local_rate", 20.0);
    if (!(rate_ > 0 && rate_ <= 1000.0))
        throw std::invalid_argument("local_rate must be in (0, 1000] Hz");
    const auto type = node.declare_parameter<std::string>("lidar_type", "custom");
    imu_.topic = node.declare_parameter<std::string>("imu_topic", "/livox/imu");
    lidar_.topic = node.declare_parameter<std::string>("lidar_topic", "/livox/lidar");
    lidar_.blind = node.declare_parameter<double>("blind", 0.5);
    lidar_.filter_num = node.declare_parameter<int>("filter_num", 3);
    if (lidar_.blind < 0.0 || lidar_.filter_num < 1)
        throw std::invalid_argument("blind must be nonnegative and filter_num must be positive");
    const auto unit = node.declare_parameter<std::string>("imu_acc_unit", "auto");
    if (unit == "g" || (unit == "auto" && type == "custom"))
        imu_.acc_scale = 9.80665;
    else if (unit != "auto" && unit != "mps2")
        throw std::invalid_argument("imu_acc_unit must be auto, g or mps2");
    const auto time_unit = node.declare_parameter<std::string>("point_time_unit", "s");
    if (time_unit == "ns")
        lidar_.time_scale = 1e-9;
    else if (time_unit != "s")
        throw std::invalid_argument("point_time_unit must be s or ns");

    // An event-mode input group is manually attached to its own executor.
    input_group_ = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, !events_);
    rclcpp::SubscriptionOptions options;
    options.callback_group = input_group_;
    rclcpp::SensorDataQoS qos;
    if (node.declare_parameter<bool>("reliable_input", false))
        qos.reliable();  // for lossless playback from reliable publishers only
    imu_sub_ = node.create_subscription<sensor_msgs::msg::Imu>(
        imu_.topic, qos.keep_last(2000), [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            imu_.callback(std::move(msg));
            notifyScan();
        }, options);
    if (type == "custom")
    {
#ifdef FASTLIO_HAS_LIVOX
        custom_sub_ = node.create_subscription<livox_ros_driver2::msg::CustomMsg>(
            lidar_.topic, qos.keep_last(50), [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg) {
                std::lock_guard<std::mutex> lock(queue_mutex_);
                lidar_.callback(std::move(msg));
#ifdef FASTLIO_K3_FRONT
                traceQueuedScan(lidar_);
#endif
                notifyScan();
            }, options);
#else
        throw std::invalid_argument("CustomMsg requires rebuilding fastlio with livox_ros_driver2. "
                                    "Use profile:=c01 or profile:=mid360_bag for the bundled PointCloud2 bags.");
#endif
    }
    else if (type == "pointcloud2")
        cloud_sub_ = node.create_subscription<sensor_msgs::msg::PointCloud2>(
            lidar_.topic, qos.keep_last(50), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
                std::lock_guard<std::mutex> lock(queue_mutex_);
                lidar_.pointcloud2Callback(std::move(msg));
#ifdef FASTLIO_K3_FRONT
                traceQueuedScan(lidar_);
#endif
                notifyScan();
            }, options);
    else
        throw std::invalid_argument("lidar_type must be custom or pointcloud2");
}

// Both checks run under queue_mutex_. The predicate is level-triggered so an
// arrival during a service or a long map update is still seen at the next wait.
bool RosInput::scanReady() const
{
    return !lidar_.buffer.empty() && !imu_.buffer.empty() &&
           imu_.buffer.back().timestamp >= lidar_.buffer.front().end;
}

void RosInput::notifyScan()
{
    if (!events_ || !scanReady()) return;
#ifdef FASTLIO_K3_FRONT
    static const bool log = [] {
        const char *s = std::getenv("K3_TRACE");
        return s && std::string(s) == "1";
    }();
    if (log && last_ready_ != lidar_.buffer.front().end)
    {
        last_ready_ = lidar_.buffer.front().end;
        timespec ts{};
        clock_gettime(CLOCK_MONOTONIC, &ts);
        std::fprintf(stderr, "K3_READY end_ns=%lld ready_ns=%lld imu=%zu\n",
                     static_cast<long long>(last_ready_ * 1e9),
                     ts.tv_sec * 1000000000LL + ts.tv_nsec, imu_.received_count);
    }
#endif
    scan_ready_.notify_one();
}

void RosInput::spinEvents(const std::function<void(const MeasureGroup &)> &on_scan)
{
    const auto base = node_.get_node_base_interface();
    rclcpp::ExecutorOptions options;
    options.context = base->get_context();
    // ROS 2 Humble stores a shared, mutable wait-set memory strategy in
    // ExecutorOptions. Never pass the same strategy to concurrent executors.
    rclcpp::ExecutorOptions service_options;
    service_options.context = options.context;
    rclcpp::executors::SingleThreadedExecutor receiver(options), services(service_options);
    receiver.add_callback_group(input_group_, base);
    services.add_node(base);
    RCLCPP_INFO(node_.get_logger(), "K3_RT_INPUT enabled, event-driven scans, serialized services");

    bool stopped = false;
    std::exception_ptr processing_error, receiver_error;
    // This thread inherits the process's X100 affinity. Only the receiver
    // executes the IMU and LiDAR subscriptions. All other callbacks, including
    // map saving, run on the processing thread between scans.
    std::thread processing([&] {
        try
        {
            while (rclcpp::ok(options.context))
            {
                services.spin_some();
                {
                    std::unique_lock<std::mutex> lock(queue_mutex_);
                    // A quiet sensor must not block service requests forever.
                    // The timeout pumps services only. No polling of syncPackage.
                    const bool ready = scan_ready_.wait_for(lock, std::chrono::milliseconds(100),
                                                           [&] { return stopped || scanReady(); });
                    if (stopped || !rclcpp::ok(options.context)) break;
                    if (!ready || !group_.syncPackage(imu_, lidar_)) continue;
                }
                on_scan(group_);
            }
        }
        catch (...)
        {
            processing_error = std::current_exception();
            // Also wakes the receiver if the error precedes its first spin.
            options.context->shutdown("FASTLIO scan processing failed");
        }
    });
    try
    {
        receiver.spin();
    }
    catch (...)
    {
        receiver_error = std::current_exception();
    }
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        stopped = true;
    }
    scan_ready_.notify_one();
    processing.join();
    if (processing_error) std::rethrow_exception(processing_error);
    if (receiver_error) std::rethrow_exception(receiver_error);
}

void RosInput::spin(std::function<void(const MeasureGroup &)> on_scan)
{
    if (events_)
    {
        spinEvents(on_scan);
    }
    else
    {
        const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / rate_));
        auto timer = node_.create_wall_timer(period, [this, &on_scan]() {
            {
                std::lock_guard<std::mutex> lock(queue_mutex_);
                if (!group_.syncPackage(imu_, lidar_))
                    return;
            }
            on_scan(group_);
        });
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
        executor.add_node(node_.get_node_base_interface());
        executor.spin();
    }
    RCLCPP_INFO(node_.get_logger(), "Input totals: lidar=%zu imu=%zu synced=%zu pending_scans=%zu",
                lidar_.received_count, imu_.received_count, group_.synced, lidar_.buffer.size());
}
} // namespace fastlio
