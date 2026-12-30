#include "commons.h"
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <limits>
#include <pcl/common/point_tests.h>
#include <pcl_conversions/pcl_conversions.h>

namespace fastlio
{
    bool esti_plane(Eigen::Vector4d &out, const PointVector &points, const double &thresh)
    {
        Eigen::Matrix<double, NUM_MATCH_POINTS, 3> A;
        Eigen::Matrix<double, NUM_MATCH_POINTS, 1> b;
        A.setZero();
        b.setOnes();
        b *= -1.0;
        for (int i = 0; i < NUM_MATCH_POINTS; i++)
        {
            A(i, 0) = points[i].x;
            A(i, 1) = points[i].y;
            A(i, 2) = points[i].z;
        }

        Eigen::Vector3d normvec = A.colPivHouseholderQr().solve(b);

        const double norm = normvec.norm();
        if (!std::isfinite(norm) || norm < 1e-12)
            return false;
        out[0] = normvec(0) / norm;
        out[1] = normvec(1) / norm;
        out[2] = normvec(2) / norm;
        out[3] = 1.0 / norm;

        for (int j = 0; j < NUM_MATCH_POINTS; j++)
        {
            if (std::fabs(out(0) * points[j].x + out(1) * points[j].y + out(2) * points[j].z + out(3)) > thresh)
            {
                return false;
            }
        }
        return true;
    }

    float sq_dist(const PointType &p1, const PointType &p2)
    {
        return (p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y) + (p1.z - p2.z) * (p1.z - p2.z);
    }

    MTK::get_cov<process_noise_ikfom>::type process_noise_cov()
    {
        MTK::get_cov<process_noise_ikfom>::type cov = MTK::get_cov<process_noise_ikfom>::type::Zero();
        MTK::setDiagonal<process_noise_ikfom, vect3, 0>(cov, &process_noise_ikfom::ng, 0.0001);   // 0.03
        MTK::setDiagonal<process_noise_ikfom, vect3, 3>(cov, &process_noise_ikfom::na, 0.0001);   // *dt 0.01 0.01 * dt * dt 0.05
        MTK::setDiagonal<process_noise_ikfom, vect3, 6>(cov, &process_noise_ikfom::nbg, 0.00001); // *dt 0.00001 0.00001 * dt *dt 0.3 //0.001 0.0001 0.01
        MTK::setDiagonal<process_noise_ikfom, vect3, 9>(cov, &process_noise_ikfom::nba, 0.00001); // 0.001 0.05 0.0001/out 0.01
        return cov;
    }

    Eigen::Matrix<double, 24, 1> get_f(state_ikfom &s, const input_ikfom &in)
    {
        Eigen::Matrix<double, 24, 1> res = Eigen::Matrix<double, 24, 1>::Zero();
        vect3 omega;
        in.gyro.boxminus(omega, s.bg);
        vect3 a_inertial = s.rot * (in.acc - s.ba);
        for (int i = 0; i < 3; i++)
        {
            res(i) = s.vel[i];
            res(i + 3) = omega[i];
            res(i + 12) = a_inertial[i] + s.grav[i];
        }
        return res;
    }

    Eigen::Matrix<double, 24, 23> df_dx(state_ikfom &s, const input_ikfom &in)
    {
        Eigen::Matrix<double, 24, 23> cov = Eigen::Matrix<double, 24, 23>::Zero();
        cov.template block<3, 3>(0, 12) = Eigen::Matrix3d::Identity();
        vect3 acc_;
        in.acc.boxminus(acc_, s.ba);
        vect3 omega;
        in.gyro.boxminus(omega, s.bg);
        cov.template block<3, 3>(12, 3) = -s.rot.toRotationMatrix() * MTK::hat(acc_);
        cov.template block<3, 3>(12, 18) = -s.rot.toRotationMatrix();
        Eigen::Matrix<state_ikfom::scalar, 2, 1> vec = Eigen::Matrix<state_ikfom::scalar, 2, 1>::Zero();
        Eigen::Matrix<state_ikfom::scalar, 3, 2> grav_matrix;
        s.S2_Mx(grav_matrix, vec, 21);
        cov.template block<3, 2>(12, 21) = grav_matrix;
        cov.template block<3, 3>(3, 15) = -Eigen::Matrix3d::Identity();
        return cov;
    }

    Eigen::Matrix<double, 24, 12> df_dw(state_ikfom &s, const input_ikfom &)
    {
        Eigen::Matrix<double, 24, 12> cov = Eigen::Matrix<double, 24, 12>::Zero();
        cov.template block<3, 3>(12, 3) = -s.rot.toRotationMatrix();
        cov.template block<3, 3>(3, 0) = -Eigen::Matrix3d::Identity();
        cov.template block<3, 3>(15, 6) = Eigen::Matrix3d::Identity();
        cov.template block<3, 3>(18, 9) = Eigen::Matrix3d::Identity();
        return cov;
    }

} // namespace name

void ImuData::callback(sensor_msgs::msg::Imu::ConstSharedPtr msg)
{
    double timestamp = rclcpp::Time(msg->header.stamp).seconds();
    ++received_count;
    const auto &a = msg->linear_acceleration;
    const auto &w = msg->angular_velocity;
    const Eigen::Vector3d acc = acc_scale * Eigen::Vector3d(a.x, a.y, a.z);
    const Eigen::Vector3d gyro(w.x, w.y, w.z);
    if (!acc.allFinite() || !gyro.allFinite())
    {
        RCLCPP_WARN_ONCE(rclcpp::get_logger("fastlio"), "Dropping non-finite IMU sample");
        return;
    }
    if (timestamp < last_timestamp)
    {
        RCLCPP_WARN(rclcpp::get_logger("fastlio"), "IMU clock went backwards, clearing queue");
        buffer.clear();
    }
    last_timestamp = timestamp;
    if (received_count == 1)
        RCLCPP_INFO(rclcpp::get_logger("fastlio"), "Received first IMU message at %.9f", timestamp);
    if (buffer.size() >= 4000)
    {
        RCLCPP_WARN_ONCE(rclcpp::get_logger("fastlio"), "IMU queue full; check lidar topic and clock");
        buffer.pop_front();
    }
    buffer.emplace_back(timestamp, acc, gyro);
}

#ifdef FASTLIO_HAS_LIVOX
void LivoxData::callback(livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg)
{
    double timestamp = rclcpp::Time(msg->header.stamp).seconds();
    if (timestamp < last_timestamp)
    {
        RCLCPP_WARN(rclcpp::get_logger("fastlio"), "lidar loop back, clear buffer, last_timestamp: %.9f current_timestamp: %.9f", last_timestamp, timestamp);
        buffer.clear();
    }
    last_timestamp = timestamp;
    ++received_count;
    if (received_count == 1)
        RCLCPP_INFO(rclcpp::get_logger("fastlio"), "Received first Livox CustomMsg at %.9f", timestamp);
    fastlio::PointCloudXYZI::Ptr ptr(new fastlio::PointCloudXYZI());
    const double duration = livox2pcl(*msg, ptr);
    enqueue(ptr, timestamp + duration);
}
#endif

void LivoxData::enqueue(const fastlio::PointCloudXYZI::Ptr &cloud, double end)
{
    if (cloud->empty())
    {
        RCLCPP_WARN_ONCE(rclcpp::get_logger("fastlio"), "No usable points; check point_time_unit and blind");
        return;
    }
    if (buffer.size() >= 100)
    {
        RCLCPP_WARN_ONCE(rclcpp::get_logger("fastlio"), "Scan queue full; check IMU, timestamps and local_rate");
        buffer.pop_front();
    }
    buffer.push_back({last_timestamp, end, cloud});
}

#ifdef FASTLIO_HAS_LIVOX
double LivoxData::livox2pcl(const livox_ros_driver2::msg::CustomMsg &msg, fastlio::PointCloudXYZI::Ptr &out)
{
    const auto point_num = std::min<std::size_t>(msg.point_num, msg.points.size());
    std::uint32_t max_offset = 0;
    out->clear();
    out->reserve(point_num / filter_num + 1);
    uint valid_num = 0;
    for (uint i = 0; i < point_num; i++)
    {
        max_offset = std::max(max_offset, msg.points[i].offset_time);
        if ((msg.points[i].line < 4) && ((msg.points[i].tag & 0x30) == 0x10 || (msg.points[i].tag & 0x30) == 0x00))
        {
            valid_num++;
            if (valid_num % filter_num != 0)
                continue;
            fastlio::PointType p;
            p.x = msg.points[i].x;
            p.y = msg.points[i].y;
            p.z = msg.points[i].z;
            p.intensity = msg.points[i].reflectivity;
            p.curvature = msg.points[i].offset_time / float(1000000); // 纳秒->毫秒
            if (pcl::isFinite(p) && p.x * p.x + p.y * p.y + p.z * p.z > blind * blind)
            {
                out->push_back(p);
            }
        }
    }
    return max_offset * 1e-9;
}
#endif

namespace
{
template <typename T>
bool readPointField(const sensor_msgs::msg::PointCloud2 &msg,
                    const sensor_msgs::msg::PointField &field,
                    const std::size_t point_index,
                    T &value)
{
    if (field.offset + sizeof(T) > msg.point_step || field.count != 1)
        return false;
    const std::size_t row = point_index / msg.width;
    const std::size_t col = point_index % msg.width;
    const std::size_t offset = row * msg.row_step + col * msg.point_step + field.offset;
    if (offset + sizeof(T) > msg.data.size())
        return false;
    std::uint8_t bytes[sizeof(T)];
    std::memcpy(bytes, msg.data.data() + offset, sizeof(T));
    const std::uint16_t endian_probe = 1;
    const bool host_big_endian = reinterpret_cast<const std::uint8_t *>(&endian_probe)[0] == 0;
    if (host_big_endian != msg.is_bigendian)
        std::reverse(bytes, bytes + sizeof(T));
    std::memcpy(&value, bytes, sizeof(T));
    return true;
}

const sensor_msgs::msg::PointField *findField(
    const sensor_msgs::msg::PointCloud2 &msg, const std::string &name)
{
    const auto it = std::find_if(msg.fields.begin(), msg.fields.end(),
                                 [&name](const auto &f) { return f.name == name; });
    return it == msg.fields.end() ? nullptr : &*it;
}
} // namespace

void LivoxData::pointcloud2Callback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
    const double header_time = rclcpp::Time(msg->header.stamp).seconds();
    if (header_time < last_timestamp)
    {
        RCLCPP_WARN(rclcpp::get_logger("fastlio"),
                    "PointCloud2 time moved backwards; clearing lidar buffer");
        buffer.clear();
    }
    last_timestamp = header_time;
    ++received_count;
    if (received_count == 1)
        RCLCPP_INFO(rclcpp::get_logger("fastlio"), "Received first PointCloud2 at %.9f", header_time);

    const auto *x_field = findField(*msg, "x");
    const auto *y_field = findField(*msg, "y");
    const auto *z_field = findField(*msg, "z");
    const auto *intensity_field = findField(*msg, "intensity");
    const auto *time_field = findField(*msg, "timestamp");
    if (!time_field)
        time_field = findField(*msg, "time");
    if (!msg->width || !msg->height || !msg->point_step ||
        static_cast<std::size_t>(msg->width) * msg->point_step > msg->row_step ||
        static_cast<std::size_t>(msg->height) * msg->row_step > msg->data.size())
        return;
    if (!x_field || !y_field || !z_field || !intensity_field || !time_field)
    {
        RCLCPP_ERROR(rclcpp::get_logger("fastlio"),
                     "PointCloud2 requires x/y/z/intensity and an absolute timestamp/time field");
        return;
    }
    if (x_field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        y_field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        z_field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        intensity_field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        time_field->datatype != sensor_msgs::msg::PointField::FLOAT64)
    {
        RCLCPP_ERROR(rclcpp::get_logger("fastlio"),
                     "PointCloud2 adapter expects float32 XYZ/intensity and float64 absolute point time");
        return;
    }

    fastlio::PointCloudXYZI::Ptr cloud(new fastlio::PointCloudXYZI());
    cloud->reserve(static_cast<std::size_t>(msg->width) * msg->height / std::max(1, filter_num));
    double scan_end = header_time;
    std::uint32_t valid_num = 0;
    for (std::size_t i = 0; i < static_cast<std::size_t>(msg->width) * msg->height; ++i)
    {
        float x, y, z, intensity;
        double point_time;
        if (!readPointField(*msg, *x_field, i, x) ||
            !readPointField(*msg, *y_field, i, y) ||
            !readPointField(*msg, *z_field, i, z) ||
            !readPointField(*msg, *intensity_field, i, intensity) ||
            !readPointField(*msg, *time_field, i, point_time))
            continue;
        point_time *= time_scale;
        const double offset_ms = (point_time - header_time) * 1000.0;
        if (!std::isfinite(point_time) || offset_ms < -1e-3 || offset_ms > 1000.0)
            continue;
        // The scan clock must not depend on which points survive filtering.
        scan_end = std::max(scan_end, point_time);
        const double range2 = static_cast<double>(x) * x + static_cast<double>(y) * y + static_cast<double>(z) * z;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
            !std::isfinite(intensity) || range2 <= blind * blind)
            continue;
        ++valid_num;
        if (filter_num > 1 && valid_num % static_cast<std::uint32_t>(filter_num) != 0)
            continue;
        fastlio::PointType point;
        point.x = x;
        point.y = y;
        point.z = z;
        point.intensity = intensity;
        point.curvature = static_cast<float>(std::max(0.0, offset_ms));
        cloud->push_back(point);
    }
    enqueue(cloud, scan_end);
}

bool MeasureGroup::syncPackage(ImuData &imu_data, LivoxData &livox_data)
{
    // Caller holds the input queue lock until the scan and its IMUs are detached.
    while (!imu_data.buffer.empty() && !livox_data.buffer.empty())
    {
        const auto &scan = livox_data.buffer.front();
        if (imu_data.buffer.back().timestamp < scan.end)
            return false;
        if (imu_data.buffer.front().timestamp > scan.end)
        {
            // Never predict with an empty IMU interval, e.g. at startup.
            livox_data.buffer.pop_front();
            continue;
        }
        lidar = scan.cloud;
        lidar_time_begin = scan.begin;
        lidar_time_end = scan.end;
        livox_data.buffer.pop_front();
        imus.clear();
        while (!imu_data.buffer.empty() && imu_data.buffer.front().timestamp <= lidar_time_end)
        {
            imus.push_back(imu_data.buffer.front());
            imu_data.buffer.pop_front();
        }
        ++synced;
        if (synced == 1 || synced % 100 == 0)
            RCLCPP_INFO(rclcpp::get_logger("fastlio"), "Sync #%zu: imu=%zu points=%zu scan_end=%.6f",
                        synced, imus.size(), lidar->size(), lidar_time_end);
        return true;
    }
    return false;
}

sensor_msgs::msg::PointCloud2 pcl2msg(fastlio::PointCloudXYZI::Ptr inp, const std::string &frame_id, const double &timestamp)
{
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*inp, msg);
    if (timestamp < 0)
        msg.header.stamp = static_cast<builtin_interfaces::msg::Time>(rclcpp::Clock(RCL_SYSTEM_TIME).now());
    else
        msg.header.stamp = static_cast<builtin_interfaces::msg::Time>(rclcpp::Time(static_cast<int64_t>(timestamp * 1e9)));
    msg.header.frame_id = frame_id;
    return msg;
}

nav_msgs::msg::Odometry eigen2Odometry(const Eigen::Matrix3d &rot, const Eigen::Vector3d &pos, const std::string &frame_id, const std::string &child_frame_id, const double &timestamp)
{
    nav_msgs::msg::Odometry odom;
    odom.header.frame_id = frame_id;
    odom.header.stamp = static_cast<builtin_interfaces::msg::Time>(rclcpp::Time(static_cast<int64_t>(timestamp * 1e9)));
    odom.child_frame_id = child_frame_id;
    Eigen::Quaterniond q = Eigen::Quaterniond(rot);
    odom.pose.pose.position.x = pos(0);
    odom.pose.pose.position.y = pos(1);
    odom.pose.pose.position.z = pos(2);

    odom.pose.pose.orientation.w = q.w();
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    return odom;
}

geometry_msgs::msg::TransformStamped eigen2Transform(const Eigen::Matrix3d &rot, const Eigen::Vector3d &pos, const std::string &frame_id, const std::string &child_frame_id, const double &timestamp)
{
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = frame_id;
    transform.header.stamp = static_cast<builtin_interfaces::msg::Time>(rclcpp::Time(static_cast<int64_t>(timestamp * 1e9)));
    transform.child_frame_id = child_frame_id;
    transform.transform.translation.x = pos(0);
    transform.transform.translation.y = pos(1);
    transform.transform.translation.z = pos(2);
    Eigen::Quaterniond q = Eigen::Quaterniond(rot);
    // std::cout << rot << std::endl;
    // std::cout << q.w() << " " << q.x() << " " << q.y() << " " << q.z() << std::endl;
    transform.transform.rotation.w = q.w();
    transform.transform.rotation.x = q.x();
    transform.transform.rotation.y = q.y();
    transform.transform.rotation.z = q.z();
    return transform;
}

Eigen::Vector3d rotate2rpy(Eigen::Matrix3d &rot)
{
    double roll = std::atan2(rot(2, 1), rot(2, 2));
    double pitch = asin(-rot(2, 0));
    double yaw = std::atan2(rot(1, 0), rot(0, 0));
    return Eigen::Vector3d(roll, pitch, yaw);
}
