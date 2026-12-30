#include "lio_builder/lio_builder.h"
#include <cassert>
#include <limits>

using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;

template<typename T>
void put(Cloud &cloud, size_t offset, T value)
{
    std::uint16_t endian = 1;
    auto bytes = reinterpret_cast<const std::uint8_t *>(&value);
    if (cloud.is_bigendian == (*reinterpret_cast<std::uint8_t *>(&endian) == 0))
        std::copy(bytes, bytes + sizeof(T), cloud.data.begin() + offset);
    else
        std::reverse_copy(bytes, bytes + sizeof(T), cloud.data.begin() + offset);
}

// Organized with row padding, end timestamp on a point removed by the blind filter.
void testCloud(bool ns, bool big_endian)
{
    auto cloud = std::make_shared<Cloud>();
    cloud->header.stamp.sec = 42;
    cloud->width = 2;
    cloud->height = 2;
    cloud->is_bigendian = big_endian;
    cloud->point_step = ns ? 26 : 24;
    cloud->row_step = 2 * cloud->point_step + 4;
    cloud->data.resize(2 * cloud->row_step);
    const std::string names[] = {"x", "y", "z", "intensity", "timestamp"};
    for (int i = 0; i < 5; ++i)
    {
        Field field;
        field.name = names[i];
        field.count = 1;
        field.datatype = i == 4 ? Field::FLOAT64 : Field::FLOAT32;
        field.offset = i == 4 ? cloud->point_step - 8 : i * 4;
        cloud->fields.push_back(field);
    }
    for (int i = 0; i < 4; ++i)
    {
        const size_t offset = (i / 2) * cloud->row_step + (i % 2) * cloud->point_step;
        put(*cloud, offset, i == 3 ? 0.1f : float(i + 1));
        put(*cloud, offset + 12, 8.5f);
        put(*cloud, offset + cloud->point_step - 8, (42.0 + 0.03 * i) * (ns ? 1e9 : 1.0));
    }
    LivoxData lidar;
    lidar.time_scale = ns ? 1e-9 : 1.0;
    lidar.filter_num = 2;
    lidar.pointcloud2Callback(cloud);
    assert(lidar.buffer.size() == 1);
    const auto scan = lidar.buffer.front();
    assert(std::abs(scan.end - 42.09) < 1e-9);
    assert(scan.cloud->size() == 1 && scan.cloud->front().x == 2.0f);
    assert(std::abs(scan.cloud->front().curvature - 30) < 1e-5);
    assert(scan.cloud->front().intensity == 8.5f);
    cloud->data.pop_back();
    lidar.pointcloud2Callback(cloud);
    assert(lidar.buffer.size() == 1);

    ImuData imu;
    imu.acc_scale = 9.80665;
    MeasureGroup meas;
    auto m = std::make_shared<sensor_msgs::msg::Imu>();
    m->header.stamp.sec = 42;
    m->linear_acceleration.z = 1.;
    imu.callback(m);
    assert(!meas.syncPackage(imu, lidar));
    m->header.stamp.nanosec = 100000000;
    imu.callback(m);
    lidar.buffer.push_front({40., 40.1, scan.cloud}); // scan older than all IMUs
    assert(meas.syncPackage(imu, lidar));
    assert(meas.synced == 1 && meas.imus.size() == 1 && imu.buffer.size() == 1);
    assert(std::abs(meas.imus.front().acc.z() - 9.80665) < 1e-9);
    assert(lidar.buffer.empty());
    m->linear_acceleration.x = std::numeric_limits<double>::quiet_NaN();
    imu.callback(m);
    assert(imu.buffer.size() == 1);
}

#ifdef FASTLIO_HAS_LIVOX
void testLivox()
{
    LivoxData lidar;
    lidar.filter_num = 1;
    auto scan = std::make_shared<livox_ros_driver2::msg::CustomMsg>();
    scan->header.stamp.sec = 10;
    scan->point_num = 3; // malformed count must not read past points.size()
    scan->points.resize(2);
    scan->points[0].x = 1.0f;
    scan->points[0].offset_time = 15000000;
    scan->points[1].offset_time = 90000000;
    lidar.callback(scan);
    assert(lidar.buffer.size() == 1 && lidar.buffer.front().cloud->size() == 1);
    assert(std::abs(lidar.buffer.front().end - 10.09) < 1e-9);
    assert(lidar.buffer.front().cloud->front().curvature == 15.0f);
}
#endif

void testTilt(const Eigen::Vector3d &up, bool align_gravity)
{
    fastlio::LioParams params;
    params.align_gravity = align_gravity;
    fastlio::LIOBuilder lio(params);
    const Eigen::Vector3d gyro_bias(0.002, -0.001, 0.003);
    constexpr double acc_norm = 9.75;
    MeasureGroup meas;
    meas.lidar_time_end = 11.2;
    for (int i = 0; i <= 240; ++i)
        meas.imus.emplace_back(10. + i * .005, up * acc_norm, gyro_bias);
    lio.mapping(meas);
    assert(lio.getIMUProcessor()->isInitialized());
    auto state = lio.currentState();
    const auto R = state.rot.toRotationMatrix();
    if (align_gravity)
    {
        assert((R * up - Eigen::Vector3d::UnitZ()).norm() < 1e-8);
        // The shortest rotation aligns the tilt without adding a heading rotation.
        assert(std::abs(R.trace() - (1.0 + 2.0 * up.z())) < 1e-8);
        assert((state.grav.get_vect() + state.grav.length * Eigen::Vector3d::UnitZ()).norm() < 1e-8);
    }
    else
    {
        assert(R.isIdentity(1e-8));
        assert((state.grav.get_vect() + state.grav.length * up).norm() < 1e-8);
    }
    assert((state.bg - gyro_bias).norm() < 1e-12);
    assert(state.ba.isZero(1e-12));
    assert(std::abs(lio.getIMUProcessor()->accScale() * acc_norm - fastlio::G_m_s2) < 1e-10);
    lio.reset();
    assert(!lio.getIMUProcessor()->isInitialized() && lio.zuptCount() == 0);
}

int main()
{
#ifdef FASTLIO_HAS_LIVOX
    testLivox();
#endif
    testCloud(false, false);
    testCloud(true, true);
    testTilt(Eigen::Vector3d::UnitX(), true);
    testTilt(-Eigen::Vector3d::UnitZ(), true);
    // The same stationary IMU has both roll and pitch relative to gravity.
    const Eigen::Vector3d tilted_up = Eigen::Vector3d(-1, 2, 3).normalized();
    testTilt(tilted_up, true);
    testTilt(tilted_up, false);
}
