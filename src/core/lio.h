#ifndef LIO_H_
#define LIO_H_

#include "imu.h"
#include "voxel_map.h"
#include "common/voxel_key.h"

#include <fstream>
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
    };

    Odom() = default;
    Odom(const LioConfig& config);
    ~Odom();

    void update(SyncLidarImuData& data);

    void voxelgridDownsample(const PointCloudPtr& input_cloud, PointCloudPtr &trans_cloud, double filter_size);

    void voxelgridDownsampleSingle(const PointCloudPtr& input_cloud, PointCloudPtr &trans_cloud, 
                                    double filter_size);

    const LioState& getState() const { return state_; }
    const M3D& getExtrinR() const { return extR_; }
    const V3D& getExtrinT() const { return extT_; }
    const PointCloudPtr& getFeatsDownWorld() const { return feats_down_world_; }
    const PointCloudPtr& getUndistorted() const { return feats_undistort_; }
    const PointCloudPtr& getFeatsDownBody() const { return feats_down_body_; }
    ProcessingTimeStats getProcessingTimeStats() const { return processing_time_stats_; }

private:
    void processImu(const SyncLidarImuData& data);

    void stateEstimationAndMapping();

    void handleLIO();

    void gravityAlignment();

    void transformLidar(const M3D rot, const V3D t, const PointCloudPtr &input_cloud, PointCloudPtr &trans_cloud);

    void saveTrajectory();

    void clearVoxelMap();

    void initVoxelConfig(const LioConfig& config);

private:
    LioConfig config_;
    VoxelMapConfig voxel_config_;
    std::unordered_map<VOXEL_LOC, VoxelOctoTree*> voxel_map_;

    ImuProcess imu_proc_;
    VoxelMapManagerPtr voxelmap_manager_;

    LioState state_;
    LioState state_propagat_;

    // expressed in lidar frame
    PointCloudPtr feats_undistort_;
    PointCloudPtr feats_down_body_;
    // expressed in world frame
    PointCloudPtr feats_down_world_;
    ProcessingTimeStats processing_time_stats_;

    bool lidar_map_inited_{false};
    bool gravity_align_en_{true};
    bool gravity_align_finished_{false};
    bool is_first_frame_{false};
    int frame_num_{0};

    double last_lio_update_time_{0.0};
    double first_lidar_time_{0.0};
    double filter_size_surf_min_{0.0};

    M3D extR_{M3D::Identity()};
    V3D extT_{V3D::Zero()};

    double frame_end_ts_{0.0};
    std::string traj_save_path_;
    std::ofstream traj_ofs_;
};


}

#endif
