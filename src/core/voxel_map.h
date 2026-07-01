#ifndef VOXEL_MAP_H_
#define VOXEL_MAP_H_

#include "common/lio_config.h"
#include "common/lio_state.h"
#include "common/lio_types.h"
#include "common/voxel_key.h"
#include "voxel_octotree.h"

#include <unordered_map>
#include <vector>

namespace Feyman_lio {

class EKF;

void calcLidarCov(V3D& point_lidar, float range_inc, float degree_inc, M3D& cov);

class VoxelMapManager
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    VoxelMapManager() = default;
    VoxelMapManager(const VoxelMapConfig& config_setting, std::unordered_map<VOXEL_LOC, VoxelOctoTree*>& voxel_map);
    virtual ~VoxelMapManager() = default;

    void setEKF(EKF* ekf) { ekf_ = ekf; }
    void StateEstimation(LioState& state_propagat, V3D& kappa_r, V3D& kappa_t);
    void TransformLidar(const M3D rot, const V3D t, const PointCloudPtr& input_cloud, PointCloudPtr& trans_cloud);

    void BuildVoxelMap();
    void BuildVoxelMap(const pointWithVarList& input_points);

    void UpdateVoxelMap(const pointWithVarList& input_points);

    struct ResidualSearchCache
    {
        const VoxelOctoTree* octo{nullptr};
        VOXEL_LOC root_position{};
        bool valid{false};
    };

    struct ResidualCacheStats
    {
        int hit{0};
        int miss{0};
        int outside{0};
        int match_failed{0};
        int refreshed{0};
        int invalidated{0};
    };

    void BuildResidualList(pointWithVarList& pv_list, PointToPlaneList& ptpl_list, bool use_cache = false,
                           ResidualCacheStats* cache_stats = nullptr);

    void build_single_residual(pointWithVar& pv, const VoxelOctoTree* current_octo, const int current_layer, bool& is_success, double& prob,
                               PointToPlane& single_ptpl);

    void ensureResidualSearchCache(size_t size);
    void clearResidualSearchCache();
    bool isPointInsideOcto(const VoxelOctoTree* octo, const V3D& point_world) const;
    bool buildResidualFromSearchEntry(pointWithVar& pv, const VoxelOctoTree* start_octo, PointToPlane& single_ptpl);

    void DgenerateAnalysis(const M6D& HTH, V3D& kappa_r, V3D& kappa_t);

    void mapSliding();
    void clearMemOutOfMap(const int& x_max, const int& x_min, const int& y_max, const int& y_min, const int& z_max, const int& z_min);

    int getVoxelNum() { return static_cast<int>(voxel_map_.size()); }
    int getPlaneNum() { return plane_num_; }

public:
    VoxelMapConfig config_setting_{};
    int current_frame_id_{0};
    std::unordered_map<VOXEL_LOC, VoxelOctoTree*> voxel_map_;

    PointCloudPtr feats_undistort_;
    PointCloudPtr feats_down_lidar_;
    PointCloudPtr feats_down_world_;

    M3D extR_{M3D::Identity()};
    V3D extT_{V3D::Zero()};
    float build_residual_time{0.0f}, ekf_time{0.0f};
    int scan_count{0};
    LioState state_;
    V3D position_last_{V3D::Zero()};

    V3D last_slide_position{V3D::Zero()};

    int feats_down_size_{0};
    int effct_feat_num_{0};
    std::vector<M3D, Eigen::aligned_allocator<M3D>> cross_mat_list_;
    std::vector<M3D, Eigen::aligned_allocator<M3D>> lidar_cov_list_;
    std::vector<M3D, Eigen::aligned_allocator<M3D>> imu_cov_list_;
    pointWithVarList pv_list_;
    PointToPlaneList ptpl_list_;
    std::vector<ResidualSearchCache> residual_search_cache_;
    EKF* ekf_{nullptr};

    static int plane_num_;
};
using VoxelMapManagerPtr = std::shared_ptr<VoxelMapManager>;

} // namespace Feyman_lio

#endif // VOXEL_MAP_H_
