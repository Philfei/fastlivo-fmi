#ifndef VOXEL_OCTOTREE_H_
#define VOXEL_OCTOTREE_H_

#include "common/lio_types.h"

#include <vector>

namespace Feyman_lio {

class VoxelOctoTree
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    VoxelOctoTree() = default;
    VoxelOctoTree(int max_layer, int layer, int points_size_threshold, int max_points_num, float planer_threshold);
    ~VoxelOctoTree();

    void init_plane(const pointWithVarList& points, VoxelPlane* plane);
    bool updatePlaneFromStats(VoxelPlane* plane);
    void calculatePlaneVar(VoxelPlane* plane, const M3D& eigen_vectors, const Eigen::Vector3d& evals_real, int evals_min) const;
    void resetPlaneStats();
    void accumulatePointToPlaneStats(const pointWithVar& pv);
    void accumulatePointsToPlaneStats(const pointWithVarList& points);
    void init_octo_tree();
    void cut_octo_tree();
    void UpdateOctoTree(const pointWithVar& pv);

    const VoxelOctoTree* find_correspond(V3D pw) const;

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
    PointClusterStats point_cluster_stats_{};
};

} // namespace Feyman_lio

#endif // VOXEL_OCTOTREE_H_
