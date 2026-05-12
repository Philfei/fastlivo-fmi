#ifndef LIO_H_
#define LIO_H_

#include "ekf.h"
#include "imu.h"
#include "voxel_map.h"
#include "common/voxel_key.h"

#include <fstream>
#include <deque>
#include <memory>
#include <string>
#include <unordered_map>

namespace Feyman_lio {

class Odom {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    struct ProcessingTimeStats {
        double total = 0.0;
        double icp = 0.0;
        double map_update = 0.0;
        double clear_mem = 0.0;
    };

    Odom() = default;
    Odom(const LioConfig& config);
    ~Odom();

    void update(SyncLidarImuData& data);

    void voxelgridDownsample(const PointCloudPtr& input_cloud, PointCloudPtr &trans_cloud, double filter_size);

    void voxelgridDownsampleSingle(const PointCloudPtr& input_cloud, PointCloudPtr &trans_cloud, 
                                    double filter_size);

    void voxelgridDownsampleAdaptive(const PointCloudPtr& input_cloud,
                                     PointCloudPtr& state_cloud,
                                     PointCloudPtr& merge_cloud);

    const LioState& getState() const { return state_; }
    const M3D& getExtrinR() const { return extR_; }
    const V3D& getExtrinT() const { return extT_; }
    const PointCloudPtr& getFeatsDownWorld() const { return feats_down_world_; }
    const PointCloudPtr& getUndistorted() const { return feats_undistort_; }
    const PointCloudPtr& getStateUpdateFeats() const { return state_update_feats_; }
    const PointCloudPtr& getMapUpdateFeats() const { return map_update_feats_; }
    const PointCloudPtr& getFeatsDownBody() const { return state_update_feats_; }
    ProcessingTimeStats getProcessingTimeStats() const { return processing_time_stats_; }
    double getAdaptiveVoxelSize() const { return adaptive_voxel_state_.current_voxel_size; }

    void saveFullPointCloud();

private:
    void processImu(const SyncLidarImuData& data);

    void stateEstimationAndMapping();

    void handleLIO();

    void gravityAlignment();

    inline void saveTrajectory();

    inline void saveState();

    // inline void saveCov();

    inline void saveConditionNum();

    void clearVoxelMap();

    void initVoxelConfig(const LioConfig& config);

    void mergePointCloud(PointCloudPtr& full_cloud, const PointCloudPtr& merge_cloud, double ts);

    void transformPointCloud(const PointCloudPtr& input_cloud, PointCloudPtr& output_cloud,
                            const M3D& R, const V3D& T);

    struct AdaptiveVoxelConfig {
        size_t window_size = 5;
        int downsample_point_min = 2000;
        int downsample_point_max = 6000;
        double scene_scale_thresh = 20.0;
        double lambda_p = 0.1;
        double lambda_d = 0.2;
        double setpoint_exp = 2.5;
        double kp_min = 1e-6;
        double kp_max = 1e-4;
        double kd_min = 1e-9;
        double kd_max = 1e-7;
        double voxel_size_min = 0.02;
        double voxel_size_max = 1.0;
        double initial_voxel_size = 0.0;
        double default_scan_dt = 0.1;
    };

    struct AdaptiveVoxelState {
        bool initialized = false;
        double current_voxel_size = 0.0;
        double prev_error = 0.0;
        std::deque<double> median_range_window;
    };

private:
    LioConfig config_;
    VoxelMapConfig voxel_config_;
    std::unordered_map<VOXEL_LOC, VoxelOctoTree*> voxel_map_;

    ImuProcess imu_proc_;
    VoxelMapManagerPtr voxelmap_manager_;
    EKF ekf_;

    LioState state_;
    LioState state_propagat_;

    // expressed in lidar frame
    PointCloudPtr feats_undistort_;
    PointCloudPtr state_update_feats_;
    PointCloudPtr map_update_feats_;
    // expressed in world frame
    PointCloudPtr feats_down_world_;
    PointCloudPtr feats_full_;
    ProcessingTimeStats processing_time_stats_;

    bool imu_need_init_{true};
    bool lidar_map_inited_{false};
    bool gravity_align_en_{true};
    bool gravity_align_finished_{false};
    bool is_first_frame_{false};
    int frame_num_{0};

    double last_lio_update_time_{0.0};
    double first_lidar_time_{0.0};
    double filter_size_surf_min_{0.0};
    AdaptiveVoxelConfig adaptive_voxel_config_;
    AdaptiveVoxelState adaptive_voxel_state_;

    M3D extR_{M3D::Identity()};
    V3D extT_{V3D::Zero()};

    double frame_end_ts_{0.0};
    std::string traj_save_path_;
    std::ofstream traj_ofs_;
    std::ofstream state_ofs_;
    // // for temp debug
    // std::ofstream cov_ofs_;
    std::ofstream cond_ofs_;
    V3D kappa_r_;
    V3D kappa_t_;
};


}

#endif
