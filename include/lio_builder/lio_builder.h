#pragma once

#include "commons.h"
#include "imu_processor.h"
#include "zupt.h"
#include "ikd-Tree/ikd_Tree.h"
#include <pcl/filters/voxel_grid.h>
#include <functional>

namespace fastlio
{
    enum Status
    {
        INITIALIZE,
        RELOCALIZATION,
        LOCALIZATION,
        MAPPING
    };

    struct LocalMap
    {
        double cube_len;
        double det_range;
        double move_thresh;
        bool is_initialed = false;
        BoxPointType local_map_corner;
        std::vector<BoxPointType> cub_to_rm;
    };
    struct LioParams
    {
        ZuptParams zupt;
        GravityInitParams gravity_init;
        double near_range = 0.0;
        double near_resolution = 0.4;
        double resolution = 0.1;
        bool async_map_rebuild = false;
        double plane_noise_variance = 0.001;
        double huber_delta = 0.0; // m, zero disables robust loss
        double esikf_min_iteration = 2;
        double esikf_max_iteration = 5;
        double imu_acc_cov = 0.01;
        double imu_gyro_cov = 0.01;
        double imu_acc_bias_cov = 0.0001;
        double imu_gyro_bias_cov = 0.0001;

        std::vector<double> imu_ext_rot = {1, 0, 0, 0, 1, 0, 0, 0, 1};
        std::vector<double> imu_ext_pos = {-0.011, -0.02329, 0.04412};

        double cube_len = 1000.0;
        double det_range = 100.0;
        double move_thresh = 1.5;

        bool extrinsic_est_en = false;
        // Direct C++ callers opt in before construction. ROS presets default to true.
        // Both modes estimate gravity and gyro bias from the stationary window.
        bool align_gravity = false;
    };

    class LIOBuilder
    {
    public:
        LIOBuilder(LioParams &params);

        // The optional hook runs synchronously after the final filter state
        // is available. The next scan still waits for every ordered map write.
        void mapping(const MeasureGroup &meas, const std::function<void()> &pose_ready = {});
        static bool earlyPoseEnabled();

        void sharedUpdateFunc(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data);

        PointCloudXYZI::Ptr transformToWorld(const PointCloudXYZI::Ptr cloud);

        void trimMap();

        void increaseMap();

        void reset();

        state_ikfom currentState() const { return kf_->get_x(); }
        std::size_t zuptCount() const { return zupt_count_; }
        Status currentStatus() const { return status; }
        std::shared_ptr<KD_TREE<PointType>> getIKDtree() { return ikdtree_; }
        std::shared_ptr<esekfom::esekf<state_ikfom, 12, input_ikfom>> getKF() { return kf_; }
        std::shared_ptr<IMUProcessor> getIMUProcessor() { return imu_processor_; }
        PointCloudXYZI::Ptr cloudWorld() { return cloud_down_world_; }
        PointCloudXYZI::Ptr cloudLidar() { return cloud_down_lidar_; }
        PointCloudXYZI::Ptr cloudUndistortedLidar() { return cloud_undistorted_lidar_; }
        PointCloudXYZI::Ptr cloudUndistortedBody();
        PointCloudXYZI::Ptr cloudDownBody();

    private:
        void updateZupt(const MeasureGroup &meas);
        StationaryDetector detector_;
        int matched_points_ = 0;
        std::size_t zupt_count_ = 0;
        LioParams params_;
        Status status = Status::INITIALIZE;
        std::shared_ptr<IMUProcessor> imu_processor_;
        std::shared_ptr<esekfom::esekf<state_ikfom, 12, input_ikfom>> kf_;
        std::shared_ptr<KD_TREE<PointType>> ikdtree_;
        pcl::VoxelGrid<PointType> down_size_filter_;

        PointCloudXYZI::Ptr cloud_undistorted_lidar_;
        LocalMap local_map_;

        bool extrinsic_est_en_;
        PointCloudXYZI::Ptr cloud_down_lidar_;
        PointCloudXYZI::Ptr cloud_down_world_;
        std::vector<PointVector> nearest_points_;
        std::vector<unsigned char> point_selected_flag_;
        PointCloudXYZI::Ptr norm_vec_;

        PointCloudXYZI::Ptr effect_cloud_lidar_;
        PointCloudXYZI::Ptr effect_norm_vec_;
    };
}
