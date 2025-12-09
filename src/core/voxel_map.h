// Ported from FAST-LIVO2 voxel map implementation.
// Adapted to use data types defined under src/core/common.

#ifndef VOXEL_MAP_H_
#define VOXEL_MAP_H_

#include "common/data_types.h"
#include "common/lio_config.h"
#include "common/lio_state.h"
#include "common/lio_types.h"
#include "core/math.hpp"

#include <mutex>
#include <unordered_map>
#include <vector>

namespace Feyman_lio {

void calcBodyCov(V3D& pb, float range_inc, float degree_inc, M3D& cov);

class VoxelOctoTree
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    VoxelOctoTree() = default;
    VoxelOctoTree(int max_layer, int layer, int points_size_threshold, int max_points_num, float planer_threshold);
    ~VoxelOctoTree();

    void init_plane(const pointWithVarList& points, VoxelPlane* plane);
    void init_octo_tree();
    void cut_octo_tree();
    void UpdateOctoTree(const pointWithVar& pv);

    VoxelOctoTree* find_correspond(V3D pw);
    VoxelOctoTree* Insert(const pointWithVar& pv);

public:
    pointWithVarList temp_points_;
    VoxelPlane* plane_ptr_{nullptr};
    int layer_{0};
    int octo_state_{0}; // 0 is end of tree, 1 is not
    VoxelOctoTree* leaves_[8]{};
    double voxel_center_[3]{0.0, 0.0, 0.0}; // x, y, z
    std::vector<int> layer_init_num_;
    float quater_length_{0.0f};
    float planer_threshold_{0.0f};
    int points_size_threshold_{0};
    int update_size_threshold_{5};
    int max_points_num_{0};
    int max_layer_{0};
    int new_points_{0};
    bool init_octo_{false};
    bool update_enable_{true};
};

class VoxelMapManager
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    VoxelMapManager() = default;
    VoxelMapManager(const VoxelMapConfig& config_setting, std::unordered_map<VOXEL_LOC, VoxelOctoTree*>& voxel_map);
    virtual ~VoxelMapManager() = default;

    void StateEstimation(LioState& state_propagat);
    void TransformLidar(const M3D rot, const V3D t, const PointCloudPtr& input_cloud, PointCloudPtr& trans_cloud);

    void BuildVoxelMap();

    void UpdateVoxelMap(const pointWithVarList& input_points);

    void BuildResidualListOMP(pointWithVarList& pv_list, PointToPlaneList& ptpl_list);

    void build_single_residual(pointWithVar& pv, const VoxelOctoTree* current_octo, const int current_layer, bool& is_success, double& prob,
                               PointToPlane& single_ptpl);

    void mapSliding();
    void clearMemOutOfMap(const int& x_max, const int& x_min, const int& y_max, const int& y_min, const int& z_max, const int& z_min);

    int getVoxelNum() { return static_cast<int>(voxel_map_.size()); }
    int getPlaneNum() { return plane_num_; }

public:
    VoxelMapConfig config_setting_{};
    int current_frame_id_{0};
    std::unordered_map<VOXEL_LOC, VoxelOctoTree*> voxel_map_;

    PointCloudPtr feats_undistort_;
    PointCloudPtr feats_down_body_;
    PointCloudPtr feats_down_world_;

    M3D extR_{M3D::Identity()};
    V3D extT_{V3D::Zero()};
    float build_residual_time{0.0f}, ekf_time{0.0f};
    float ave_build_residual_time{0.0f};
    float ave_ekf_time{0.0f};
    int scan_count{0};
    LioState state_;
    V3D position_last_{V3D::Zero()};

    V3D last_slide_position{V3D::Zero()};

    int feats_down_size_{0};
    int effct_feat_num_{0};
    std::vector<M3D, Eigen::aligned_allocator<M3D>> cross_mat_list_;
    std::vector<M3D, Eigen::aligned_allocator<M3D>> body_cov_list_;
    pointWithVarList pv_list_;
    PointToPlaneList ptpl_list_;

    static int plane_num_;

private:
};
using VoxelMapManagerPtr = std::shared_ptr<VoxelMapManager>;

} // namespace Feyman_lio

#endif // VOXEL_MAP_H_
