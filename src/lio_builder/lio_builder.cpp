#include "lio_builder/lio_builder.h"
#include "lio_builder/k3_stage_trace.hpp"
#include <cstdlib>
#include <cstring>

namespace fastlio
{
    namespace
    {
        bool realtime_match()
        {
            static const bool enabled = [] {
                const char *s = std::getenv("K3_RT_MATCH");
                return s && s[0] == '1' && s[1] == '\0';
            }();
            return enabled;
        }

        // esti_plane reads only these ordered XYZ values. Store the original
        // FP64 result, never the float normal/residual in the point cloud.
        struct PlaneEntry
        {
            Eigen::Vector4d plane;
            float xyz[NUM_MATCH_POINTS][3];
            bool valid = false;

            bool matches(const PointVector &neighbors) const
            {
                if (!valid || neighbors.size() != NUM_MATCH_POINTS)
                    return false;
                for (int j = 0; j < NUM_MATCH_POINTS; ++j)
                    if (std::memcmp(xyz[j], neighbors[j].data, sizeof(xyz[j])) != 0)
                        return false;
                return true;
            }

            void save(const PointVector &neighbors, const Eigen::Vector4d &fit)
            {
                for (int j = 0; j < NUM_MATCH_POINTS; ++j)
                    std::memcpy(xyz[j], neighbors[j].data, sizeof(xyz[j]));
                plane = fit;
                valid = true;
            }
        };

        // The synchronous filter callback receives this frame's entries from
        // its calling thread. Each worker owns just the indices it processes.
        struct ScanPlanes;
        thread_local ScanPlanes *active_scan = nullptr;
        struct ScanPlanes
        {
            ScanPlanes *previous = active_scan;
            const LIOBuilder *owner;
            std::vector<PlaneEntry> entries;
            ScanPlanes(const LIOBuilder *builder, std::size_t n)
                : owner(builder), entries(realtime_match() ? n : 0)
            {
                active_scan = this;
            }
            ~ScanPlanes() { active_scan = previous; }
        };

        // Keep one compact lookup per processing thread. Matching and the
        // Jacobian both join synchronously before the next update. No worker
        // looks up its own TLS; it receives the owner's stable array address.
        struct SharedRows
        {
            std::vector<int> source;
            unsigned long long calls = 0, rows = 0, gather_ns = 0;
            ~SharedRows()
            {
                if (calls)
                    std::fprintf(stderr, "K3_ROWS direct=%d calls=%llu rows=%llu point_bytes=%zu jacobian_bytes=%zu gather_ns=%llu\n",
                        int(esekfom::k3_shared_rows()), calls, rows, 2 * sizeof(PointType), 12 * sizeof(double), gather_ns);
            }
        };

        // Match the manifold covariance reset used by the ESIKF after boxplus.
        void resetCovarianceAfterBoxplus(
            state_ikfom &state_before, state_ikfom &state_after,
            const Eigen::Matrix<double, 23, 1> &correction,
            Eigen::Matrix<double, 23, 23> &covariance)
        {
            for (const auto &entry : state_after.SO3_state)
            {
                const int index = entry.first;
                MTK::vect<3, double> segment(correction.segment<3>(index));
                const Eigen::Matrix3d reset = MTK::A_matrix(segment).transpose();
                covariance.block<3, 23>(index, 0) =
                    (reset * covariance.block<3, 23>(index, 0)).eval();
                covariance.block<23, 3>(0, index) =
                    (covariance.block<23, 3>(0, index) * reset.transpose()).eval();
            }

            for (const auto &entry : state_after.S2_state)
            {
                const int index = entry.first;
                MTK::vect<2, double> segment(correction.segment<2>(index));
                Eigen::Matrix<double, 2, 3> tangent_from_vector;
                Eigen::Matrix<double, 3, 2> vector_from_tangent;
                state_after.S2_Nx_yy(tangent_from_vector, index);
                state_before.S2_Mx(vector_from_tangent, segment, index);
                const Eigen::Matrix2d reset = tangent_from_vector * vector_from_tangent;
                covariance.block<2, 23>(index, 0) =
                    (reset * covariance.block<2, 23>(index, 0)).eval();
                covariance.block<23, 2>(0, index) =
                    (covariance.block<23, 2>(0, index) * reset.transpose()).eval();
            }
            covariance = (0.5 * (covariance + covariance.transpose())).eval();
        }
    }
    /**
     * @brief
     */
    LIOBuilder::LIOBuilder(LioParams &params) : params_(params)
    { // 初始化ESIKF
        kf_ = std::make_shared<esekfom::esekf<state_ikfom, 12, input_ikfom>>();
        std::vector<double> epsi(23, 0.001);
        kf_->init_dyn_share(
            get_f, df_dx, df_dw,
            [this](state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
            { sharedUpdateFunc(s, ekfom_data); },
            params.esikf_max_iteration, epsi.data());

        // 初始化IMUProcessor
        imu_processor_ = std::make_shared<IMUProcessor>(kf_);
        imu_processor_->setCov(params.imu_gyro_cov, params.imu_acc_cov, params.imu_gyro_bias_cov, params.imu_acc_bias_cov);
        imu_processor_->setGravityInitParams(params.gravity_init);
        Eigen::Matrix3d rot_ext = Eigen::Matrix3d::Identity();
        Eigen::Vector3d pos_ext = Eigen::Vector3d::Zero();
        if (params.imu_ext_rot.size() == 9 && params.imu_ext_pos.size() == 3)
        {
            rot_ext << params.imu_ext_rot[0], params.imu_ext_rot[1], params.imu_ext_rot[2],
                params.imu_ext_rot[3], params.imu_ext_rot[4], params.imu_ext_rot[5],
                params.imu_ext_rot[6], params.imu_ext_rot[7], params.imu_ext_rot[8];
            pos_ext << params.imu_ext_pos[0], params.imu_ext_pos[1], params.imu_ext_pos[2];
        }
        else
        {
            RCLCPP_WARN(rclcpp::get_logger("fastlio"),
                        "Invalid IMU extrinsic parameter length; using identity rotation and zero translation");
        }
        imu_processor_->setExtParams(rot_ext, pos_ext);
        imu_processor_->setAlignGravity(params.align_gravity);
        // 初始化KDTree
        ikdtree_ = std::make_shared<KD_TREE<PointType>>(0.5, 0.6, params.resolution, params.async_map_rebuild);
        // 初始化点云采样器
        down_size_filter_.setLeafSize(params.resolution, params.resolution, params.resolution);

        // 初始化local_map
        local_map_.move_thresh = params.move_thresh;
        local_map_.cube_len = params.cube_len;
        local_map_.det_range = params.det_range;

        extrinsic_est_en_ = params.extrinsic_est_en;

        cloud_down_lidar_.reset(new PointCloudXYZI);

        cloud_down_world_.reset(new PointCloudXYZI);
        norm_vec_.reset(new PointCloudXYZI(NUM_MAX_POINTS, 1));

        if (!esekfom::k3_shared_rows())
        {
            effect_cloud_lidar_.reset(new PointCloudXYZI(NUM_MAX_POINTS, 1));
            effect_norm_vec_.reset(new PointCloudXYZI(NUM_MAX_POINTS, 1));
        }

        nearest_points_.resize(NUM_MAX_POINTS);
        point_selected_flag_.resize(NUM_MAX_POINTS, false);
    }

    /**
     * @brief 将点云转换到世界坐标系下
     * @param cloud: lidar系下的点云
     *
     */
    PointCloudXYZI::Ptr LIOBuilder::transformToWorld(const PointCloudXYZI::Ptr cloud)
    {
        PointCloudXYZI::Ptr cloud_world(new PointCloudXYZI);
        Eigen::Matrix3d rot = kf_->get_x().rot.toRotationMatrix();
        Eigen::Vector3d pos = kf_->get_x().pos;
        Eigen::Matrix3d rot_ext = kf_->get_x().offset_R_L_I.toRotationMatrix();
        Eigen::Vector3d pos_ext = kf_->get_x().offset_T_L_I;
        cloud_world->reserve(cloud->size());
        for (auto &p : cloud->points)
        {
            Eigen::Vector3d point(p.x, p.y, p.z);
            point = rot * (rot_ext * point + pos_ext) + pos;
            PointType p_world;
            p_world.x = point(0);
            p_world.y = point(1);
            p_world.z = point(2);
            p_world.intensity = p.intensity;
            cloud_world->push_back(p_world);
        }
        return cloud_world;
    }

    /**
     * @brief
     */
    bool LIOBuilder::earlyPoseEnabled()
    {
        static const bool enabled = [] {
            const auto *s = std::getenv("K3_RT_POSE");
            return s && std::strcmp(s, "1") == 0;
        }();
        return enabled;
    }

    void LIOBuilder::mapping(const MeasureGroup &meas, const std::function<void()> &pose_ready)
    {
        k3trace::Frame timing;
        const k3trace::Scope frame(k3trace::enabled() ? &timing : nullptr);
        const auto start = k3trace::now();
        if (!imu_processor_->operator()(meas, cloud_undistorted_lidar_))
            return;

        const auto after_imu = k3trace::now();
        // Use PCL's original grouping and centroid accumulation, including
        // the near/far concatenation order.
        if (params_.near_range > 0 && params_.near_resolution > params_.resolution)
        {
            PointCloudXYZI::Ptr near_cloud(new PointCloudXYZI), far_cloud(new PointCloudXYZI);
            const double r2 = params_.near_range * params_.near_range;
            for (const auto &p : *cloud_undistorted_lidar_)
                (p.x*p.x + p.y*p.y + p.z*p.z < r2 ? near_cloud : far_cloud)->push_back(p);
            down_size_filter_.setInputCloud(far_cloud);
            down_size_filter_.filter(*cloud_down_lidar_);
            if (!near_cloud->empty())
            {
                pcl::VoxelGrid<PointType> filter;
                const float leaf = params_.near_resolution;
                filter.setLeafSize(leaf, leaf, leaf);
                filter.setInputCloud(near_cloud);
                PointCloudXYZI reduced;
                filter.filter(reduced);
                *cloud_down_lidar_ += reduced;
            }
        }
        else
        {
            down_size_filter_.setInputCloud(cloud_undistorted_lidar_);
            down_size_filter_.filter(*cloud_down_lidar_);
        }
        const auto after_voxel = k3trace::now();
        const auto n = cloud_down_lidar_->size();
        cloud_down_world_->resize(n);
        if (n > nearest_points_.size())
        {
            nearest_points_.resize(n);
            point_selected_flag_.resize(n);
            norm_vec_->resize(n);
            if (effect_cloud_lidar_)
            {
                effect_cloud_lidar_->resize(n);
                effect_norm_vec_->resize(n);
            }
        }

        if (status == Status::INITIALIZE)
        {
            if (n == 0) return;
            // 初始化ikd_tree
            cloud_down_world_ = transformToWorld(cloud_down_lidar_);
            ikdtree_->Build(cloud_down_world_->points);
            status = Status::MAPPING;
            if (pose_ready) pose_ready();
            return;
        }

        const auto before_trim = k3trace::now();
        trimMap();
        const auto before_update = k3trace::now();
        double solve_H_time = 0;
        matched_points_ = 0;
        {
            ScanPlanes planes(this, n);
            kf_->update_iterated_dyn_share_modified(params_.plane_noise_variance, solve_H_time);
        }
        updateZupt(meas);
        const auto after_update = k3trace::now();
        if (pose_ready) pose_ready();
        const auto before_insert = k3trace::now();
        // Only count rebuilds inside increaseMap, not cube trimming.
        timing.rebuild = timing.rebuilds = timing.largest = 0;
        increaseMap();
        if (k3trace::active)
            timing.print(meas.synced, after_imu - start, after_voxel - after_imu,
                         before_update - before_trim, after_update - before_update,
                         k3trace::now() - before_insert);
    }

    /**
     * @brief 根据局部地图的范围修建ikdtree中点云
     */
    void LIOBuilder::trimMap()
    {
        local_map_.cub_to_rm.clear();
        state_ikfom state = kf_->get_x();
        Eigen::Vector3d pos_lidar = state.pos + state.rot.toRotationMatrix() * state.offset_T_L_I;
        // 根据lidar的位置进行局部地图的初始化
        if (!local_map_.is_initialed)
        {
            for (int i = 0; i < 3; i++)
            {
                local_map_.local_map_corner.vertex_min[i] = pos_lidar[i] - local_map_.cube_len / 2.0;
                local_map_.local_map_corner.vertex_max[i] = pos_lidar[i] + local_map_.cube_len / 2.0;
            }
            local_map_.is_initialed = true;
            return;
        }

        float dist_to_map_edge[3][2];
        bool need_move = false;
        double det_thresh = local_map_.move_thresh * local_map_.det_range;
        // 如果靠近地图边缘 则需要进行地图的移动
        for (int i = 0; i < 3; i++)
        {
            dist_to_map_edge[i][0] = fabs(pos_lidar(i) - local_map_.local_map_corner.vertex_min[i]);
            dist_to_map_edge[i][1] = fabs(pos_lidar(i) - local_map_.local_map_corner.vertex_max[i]);

            if (dist_to_map_edge[i][0] <= det_thresh || dist_to_map_edge[i][1] <= det_thresh)
                need_move = true;
        }
        if (!need_move)
            return;

        BoxPointType new_corner, temp_corner;
        new_corner = local_map_.local_map_corner;
        float mov_dist = std::max((local_map_.cube_len - 2.0 * local_map_.move_thresh * local_map_.det_range) * 0.5 * 0.9,
                                  double(local_map_.det_range * (local_map_.move_thresh - 1)));
        // 更新局部地图
        for (int i = 0; i < 3; i++)
        {
            temp_corner = local_map_.local_map_corner;
            if (dist_to_map_edge[i][0] <= det_thresh)
            {
                new_corner.vertex_max[i] -= mov_dist;
                new_corner.vertex_min[i] -= mov_dist;
                temp_corner.vertex_min[i] = local_map_.local_map_corner.vertex_max[i] - mov_dist;
                local_map_.cub_to_rm.push_back(temp_corner);
            }
            else if (dist_to_map_edge[i][1] <= det_thresh)
            {
                new_corner.vertex_max[i] += mov_dist;
                new_corner.vertex_min[i] += mov_dist;
                temp_corner.vertex_max[i] = local_map_.local_map_corner.vertex_min[i] + mov_dist;
                local_map_.cub_to_rm.push_back(temp_corner);
            }
        }
        local_map_.local_map_corner = new_corner;
        // 强制删除历史点云
        PointVector points_history;
        ikdtree_->acquire_removed_points(points_history);

        // 删除局部地图之外的点云
        if (local_map_.cub_to_rm.size() > 0)
            ikdtree_->Delete_Point_Boxes(local_map_.cub_to_rm);
        return;
    }

    /**
     * @brief
     */
    void LIOBuilder::increaseMap()
    {
        if (status == Status::INITIALIZE)
            return;
        if (cloud_down_lidar_->empty())
            return;

        int size = cloud_down_lidar_->size();

        PointVector point_to_add;
        PointVector point_no_need_downsample;

        point_to_add.reserve(size);
        point_no_need_downsample.reserve(size);

        state_ikfom state = kf_->get_x();
        enum Decision : unsigned char { skip, downsample, direct };
        const auto classify = [&](int i) -> Decision
        {
            const PointType &p = cloud_down_lidar_->points[i];
            Eigen::Vector3d point(p.x, p.y, p.z);
            point = state.rot.toRotationMatrix() * (state.offset_R_L_I.toRotationMatrix() * point + state.offset_T_L_I) + state.pos;
            cloud_down_world_->points[i].x = point(0);
            cloud_down_world_->points[i].y = point(1);
            cloud_down_world_->points[i].z = point(2);
            cloud_down_world_->points[i].intensity = cloud_down_lidar_->points[i].intensity;
            // 如果该点附近没有近邻点则需要添加到地图中
            if (nearest_points_[i].empty())
            {
                return downsample;
            }

            const PointVector &points_near = nearest_points_[i];
            bool need_add = true;
            PointType mid_point;
            mid_point.x = std::floor(cloud_down_world_->points[i].x / params_.resolution) * params_.resolution + 0.5 * params_.resolution;
            mid_point.y = std::floor(cloud_down_world_->points[i].y / params_.resolution) * params_.resolution + 0.5 * params_.resolution;
            mid_point.z = std::floor(cloud_down_world_->points[i].z / params_.resolution) * params_.resolution + 0.5 * params_.resolution;

            // 如果该点所在的voxel没有点，则直接加入地图，且不需要降采样
            if (fabs(points_near[0].x - mid_point.x) > 0.5 * params_.resolution && fabs(points_near[0].y - mid_point.y) > 0.5 * params_.resolution && fabs(points_near[0].z - mid_point.z) > 0.5 * params_.resolution)
            {
                return direct;
            }
            float dist = sq_dist(cloud_down_world_->points[i], mid_point);

            for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i++)
            {
                // 如果该点的近邻点较少，则需要加入到地图中
                if (points_near.size() < NUM_MATCH_POINTS)
                    break;
                // 如果该点的近邻点距离voxel中心点的距离比该点距离voxel中心点更近，则不需要加入该点
                if (sq_dist(points_near[readd_i], mid_point) < dist)
                {
                    need_add = false;
                    break;
                }
            }
            return need_add ? downsample : skip;
        };
        // Classification is point-local. Never insert in parallel or change
        // insertion order, since tree updates affect later neighbor ties.
        std::vector<Decision> decisions(size);
#ifdef FASTLIO_PARALLEL_MATCH
#pragma omp parallel for schedule(static) if(size >= 2048)
#endif
        for (int i = 0; i < size; ++i)
            decisions[i] = classify(i);

        for (int i = 0; i < size; ++i)
        {
            const auto choice = decisions[i];
            if (choice == direct)
                point_no_need_downsample.push_back(cloud_down_world_->points[i]);
            else if (choice == downsample)
                point_to_add.push_back(cloud_down_world_->points[i]);
        }
        ikdtree_->Add_Points(point_to_add, true);
        ikdtree_->Add_Points(point_no_need_downsample, false);
    }

    /**
     * @brief
     */
    void LIOBuilder::sharedUpdateFunc(state_ikfom &state, esekfom::dyn_share_datastruct<double> &share_data)
    {
        int size = cloud_down_lidar_->size();
        const auto before_match = k3trace::now();
        const bool fast = realtime_match();
        auto *const planes = fast && active_scan && active_scan->owner == this &&
                                     active_scan->entries.size() == cloud_down_lidar_->size()
                                 ? active_scan->entries.data() : nullptr;
        // The filter state is fixed for this iteration. Keep both matrix
        // products separate and in their original order.
        const Eigen::Matrix3d rotation = state.rot.toRotationMatrix();
        const Eigen::Matrix3d extrinsic = state.offset_R_L_I.toRotationMatrix();
        // Assign disjoint points to workers. Neighbor searches have variable
        // cost, but the selected rows are always gathered in index order.
#ifdef FASTLIO_PARALLEL_MATCH
#pragma omp parallel for schedule(dynamic, 64) if(size >= 128)
#endif
        for (int i = 0; i < size; ++i)
        {
            const PointType &point_body = cloud_down_lidar_->points[i];
            PointType &point_world = cloud_down_world_->points[i];
            Eigen::Vector3d point_body_vec(point_body.x, point_body.y, point_body.z);
            const Eigen::Vector3d point_world_vec =
                rotation * (extrinsic * point_body_vec + state.offset_T_L_I) + state.pos;
            point_world.x = point_world_vec(0);
            point_world.y = point_world_vec(1);
            point_world.z = point_world_vec(2);
            point_world.intensity = point_body.intensity;

            PlaneEntry *const entry = planes ? &planes[i] : nullptr;
            auto &points_near = nearest_points_[i];
            if (share_data.converge)
            {
                if (entry)
                    entry->valid = false;
                // Nearest_Search resizes and overwrites every returned slot.
                // No scratch buffer is shared by two simultaneous searches.
                static thread_local std::vector<float> scratch;
                std::vector<float> local;
                auto &point_sq_dist = fast ? scratch : local;
                ikdtree_->Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, point_sq_dist);
                if (points_near.size() >= NUM_MATCH_POINTS && point_sq_dist[NUM_MATCH_POINTS - 1] <= 5)
                    point_selected_flag_[i] = true;
                else
                    point_selected_flag_[i] = false;
            }
            if (!point_selected_flag_[i])
                continue;

            Eigen::Vector4d pabcd;
            point_selected_flag_[i] = false;

            // 估计平面法向量，同时计算点面距离，计算的值存入intensity
            const bool reuse = entry && !share_data.converge && entry->matches(points_near);
            if (reuse)
                pabcd = entry->plane;
            if (reuse || esti_plane(pabcd, points_near, 0.1))
            {
                double pd2 = pabcd(0) * point_world_vec(0) + pabcd(1) * point_world_vec(1) + pabcd(2) * point_world_vec(2) + pabcd(3);
                // 和点面距离正相关，和点的远近距离负相关
                double s = 1 - 0.9 * std::fabs(pd2) / std::sqrt(point_body_vec.norm());
                if (s > 0.9)
                {
                    if (entry && !reuse)
                        entry->save(points_near, pabcd);
                    point_selected_flag_[i] = true;
                    norm_vec_->points[i].x = pabcd(0);
                    norm_vec_->points[i].y = pabcd(1);
                    norm_vec_->points[i].z = pabcd(2);
                    norm_vec_->points[i].intensity = pd2;
                }
            }
        }
        if (k3trace::active)
            k3trace::active->match += k3trace::now() - before_match;
        int effect_feat_num = 0;
        static thread_local SharedRows workspace;
        const auto gather_start = k3trace::now();
        const bool direct = esekfom::k3_shared_rows();
        if (direct && workspace.source.size() < std::size_t(size))
            workspace.source.resize(size);
        int *const indices = direct ? workspace.source.data() : nullptr;
        for (int i = 0; i < size; i++)
        {
            if (!point_selected_flag_[i])
                continue;
            if (direct)
                indices[effect_feat_num] = i;
            else
            {
                effect_cloud_lidar_->points[effect_feat_num] = cloud_down_lidar_->points[i];
                effect_norm_vec_->points[effect_feat_num] = norm_vec_->points[i];
            }
            effect_feat_num++;
        }
        matched_points_ = effect_feat_num;
        if (effect_feat_num < 1)
        {
            share_data.valid = false;
            RCLCPP_WARN(rclcpp::get_logger("fastlio"), "No effective LiDAR points in this scan");
            return;
        }

        if (direct)
        {
            // Each row writer sets all six active coefficients. Zero only
            // disabled columns, before any Huber row scaling can read them.
            share_data.h_x.resize(effect_feat_num, 12);
            if (!extrinsic_est_en_) share_data.h_x.rightCols<6>().setZero();
        }
        else
            share_data.h_x = Eigen::MatrixXd::Zero(effect_feat_num, 12);
        share_data.h.resize(effect_feat_num);

        const auto before_jacobian = k3trace::now();
        if (k3trace::active)
        {
            ++workspace.calls;
            workspace.rows += effect_feat_num;
            workspace.gather_ns += before_jacobian - gather_start;
        }
        // Independent rows have no cross-row reduction. All workers finish
        // before the filter reads the matrix in its original order.
#ifdef FASTLIO_PARALLEL_MATCH
#pragma omp parallel for schedule(static) if(effect_feat_num >= 1024)
#endif
        for (int i = 0; i < effect_feat_num; ++i)
        {
            const int j = indices ? indices[i] : i;
            const PointType &laser_p = (indices ? cloud_down_lidar_ : effect_cloud_lidar_)->points[j];
            const PointType &norm_p = (indices ? norm_vec_ : effect_norm_vec_)->points[j];
            Eigen::Vector3d laser_p_vec(laser_p.x, laser_p.y, laser_p.z);
            Eigen::Vector3d norm_vec(norm_p.x, norm_p.y, norm_p.z);
            Eigen::Vector3d temp_vec = state.offset_R_L_I.toRotationMatrix() * laser_p_vec + state.offset_T_L_I;
            Eigen::Matrix3d temp_mat;
            temp_mat << SKEW_SYM_MATRX(temp_vec);
            Eigen::Matrix<double, 1, 3> B = -norm_vec.transpose() * state.rot.toRotationMatrix() * temp_mat;
            share_data.h_x.block<1, 3>(i, 0) = norm_vec.transpose();
            share_data.h_x.block<1, 3>(i, 3) = B;
            if (extrinsic_est_en_)
            {
                temp_mat << SKEW_SYM_MATRX(laser_p_vec);
                Eigen::Matrix<double, 1, 3> C = -norm_vec.transpose() * state.rot.toRotationMatrix() * state.offset_R_L_I.toRotationMatrix() * temp_mat;
                Eigen::Matrix<double, 1, 3> D = norm_vec.transpose() * state.rot.toRotationMatrix();
                share_data.h_x.block<1, 3>(i, 6) = C;
                share_data.h_x.block<1, 3>(i, 9) = D;
            }
            share_data.h(i) = -norm_p.intensity;
            // Iteratively reweighted point-to-plane residuals. Whiten both the
            // Jacobian and innovation so a large residual has bounded influence.
            const double residual = std::abs(share_data.h(i));
            if (params_.huber_delta > 0.0 && residual > params_.huber_delta)
            {
                const double weight = std::sqrt(params_.huber_delta / residual);
                share_data.h_x.row(i) *= weight;
                share_data.h(i) *= weight;
            }
        }
        if (k3trace::active)
            k3trace::active->jacobian += k3trace::now() - before_jacobian;
    }

    PointCloudXYZI::Ptr LIOBuilder::cloudUndistortedBody()
    {
        PointCloudXYZI::Ptr cloud_undistorted_body(new PointCloudXYZI);
        Eigen::Matrix3d rot = kf_->get_x().offset_R_L_I.toRotationMatrix();
        Eigen::Vector3d pos = kf_->get_x().offset_T_L_I;
        cloud_undistorted_body->reserve(cloud_undistorted_lidar_->size());
        for (auto &p : cloud_undistorted_lidar_->points)
        {
            Eigen::Vector3d point(p.x, p.y, p.z);
            point = rot * point + pos;
            PointType p_body;
            p_body.x = point(0);
            p_body.y = point(1);
            p_body.z = point(2);
            p_body.intensity = p.intensity;
            cloud_undistorted_body->push_back(p_body);
        }
        return cloud_undistorted_body;
    }

    PointCloudXYZI::Ptr LIOBuilder::cloudDownBody()
    {
        PointCloudXYZI::Ptr cloud_down_body(new PointCloudXYZI);
        Eigen::Matrix3d rot = kf_->get_x().offset_R_L_I.toRotationMatrix();
        Eigen::Vector3d pos = kf_->get_x().offset_T_L_I;
        cloud_down_body->reserve(cloud_down_lidar_->size());
        for (auto &p : cloud_down_lidar_->points)
        {
            Eigen::Vector3d point(p.x, p.y, p.z);
            point = rot * point + pos;
            PointType p_body;
            p_body.x = point(0);
            p_body.y = point(1);
            p_body.z = point(2);
            p_body.intensity = p.intensity;
            cloud_down_body->push_back(p_body);
        }
        return cloud_down_body;
    }
    
    void LIOBuilder::updateZupt(const MeasureGroup &meas)
    {
        const auto &p = params_.zupt;
        if (!p.enabled || matched_points_ < p.min_matched_points || meas.imus.empty() ||
            !std::isfinite(meas.lidar_time_end) ||
            std::fabs(meas.lidar_time_end - meas.imus.back().timestamp) > p.max_imu_gap)
        {
            detector_.reset();
            return;
        }

        state_ikfom state = kf_->get_x();
        const Eigen::Matrix3d rotation = state.rot.toRotationMatrix();
        const double acc_scale = imu_processor_->accScale();
        if (!std::isfinite(acc_scale) || !(acc_scale > 0.0))
        {
            detector_.reset();
            return;
        }

        bool stationary = false;
        for (const auto &imu : meas.imus)
        {
            // Specific force is converted to the world frame and gravity is
            // removed. A stationary IMU should leave a near-zero residual.
            const Eigen::Vector3d accel_residual =
                rotation * (imu.acc * acc_scale - state.ba) + state.grav.get_vect();
            stationary = detector_.update(p, imu.timestamp, state.vel.norm(),
                                          (imu.gyro - state.bg).norm(),
                                          accel_residual.norm());
        }
        if (!stationary)
            return;

        Eigen::Matrix<double, 23, 23> covariance = kf_->get_P();
        Eigen::Matrix<double, 23, 1> correction;
        if (!zeroVelocityUpdate(state.vel, correction, covariance, p.sigma))
            return;

        state_ikfom state_before = state;
        state.boxplus(MTK::vectview<const double, 23>(correction));
        resetCovarianceAfterBoxplus(state_before, state, correction, covariance);
        if (!covariance.allFinite() || !state.pos.allFinite() || !state.vel.allFinite())
            return;

        kf_->change_x(state);
        kf_->change_P(covariance);
        ++zupt_count_;
        RCLCPP_DEBUG(rclcpp::get_logger("fastlio"), "ZUPT accepted #%zu at %.6f matched=%d speed=%.5f -> %.5f",
                     zupt_count_, meas.lidar_time_end, matched_points_, state_before.vel.norm(), state.vel.norm());
    }

    void LIOBuilder::reset()
    {

        status = Status::INITIALIZE;
        zupt_count_ = 0;
        detector_.reset();
        local_map_.is_initialed = false;
        imu_processor_->reset();
        state_ikfom state = kf_->get_x();
        state.rot.setIdentity();
        state.pos.setZero();
        state.vel.setZero();
        state.offset_R_L_I.setIdentity();
        state.offset_T_L_I.setZero();
        state.ba.setZero();
        state.bg.setZero();
        kf_->change_x(state);
        ikdtree_ = std::make_shared<KD_TREE<PointType>>(0.5, 0.6, params_.resolution, params_.async_map_rebuild);
    }
}
