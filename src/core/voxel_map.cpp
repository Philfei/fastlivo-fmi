#include "voxel_map.h"
#include "ekf.h"
#include "tools/logger.h"
#include "math.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <chrono>
#include <cmath>

namespace Feyman_lio {

namespace {
double WallTime()
{
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}

} // namespace

int VoxelMapManager::plane_num_ = 0;

void calcLidarCov(V3D& point_lidar, const float range_inc, const float degree_inc, M3D& cov)
{
    if (point_lidar[2] == 0) { point_lidar[2] = 0.0001; }
    const double range = std::sqrt(point_lidar[0] * point_lidar[0] + point_lidar[1] * point_lidar[1] + point_lidar[2] * point_lidar[2]);
    const double range_var = static_cast<double>(range_inc) * static_cast<double>(range_inc);
    Eigen::Matrix2d direction_var;
    const double sin_inc = std::sin(DEG2RAD(degree_inc));
    direction_var << sin_inc * sin_inc, 0.0, 0.0, sin_inc * sin_inc;
    V3D direction(point_lidar);
    direction.normalize();
    M3D direction_hat;
    direction_hat << 0.0, -direction(2), direction(1),
        direction(2), 0.0, -direction(0),
        -direction(1), direction(0), 0.0;
    V3D base_vector1(1.0, 1.0, -(direction(0) + direction(1)) / direction(2));
    base_vector1.normalize();
    V3D base_vector2 = base_vector1.cross(direction);
    base_vector2.normalize();
    Eigen::Matrix<double, 3, 2> N;
    N << base_vector1(0), base_vector2(0),
        base_vector1(1), base_vector2(1),
        base_vector1(2), base_vector2(2);
    Eigen::Matrix<double, 3, 2> A = range * direction_hat * N;
    cov = direction * range_var * direction.transpose() + A * direction_var * A.transpose();
}

VoxelMapManager::VoxelMapManager(const VoxelMapConfig& config_setting, std::unordered_map<VOXEL_LOC, VoxelOctoTree*>& voxel_map)
    : config_setting_(config_setting), voxel_map_(voxel_map)
{
    feats_undistort_ = std::make_shared<PointCloud>();
    feats_down_lidar_ = std::make_shared<PointCloud>();
    feats_down_world_ = std::make_shared<PointCloud>();
}

void VoxelMapManager::StateEstimation(LioState& state_propagat, V3D& kappa_r, V3D& kappa_t)
{
    if (ekf_ == nullptr)
    {
        loge("[ LIO ] EKF not configured, skip state estimation.");
        return;
    }

    build_residual_time = 0.0;
    ekf_time = 0.0;
    ekf_->setCov(state_.cov);

    const double t_state_esti_start = WallTime();
    cross_mat_list_.clear();
    cross_mat_list_.reserve(feats_down_size_);
    lidar_cov_list_.clear();
    lidar_cov_list_.reserve(feats_down_size_);
    imu_cov_list_.clear();
    imu_cov_list_.reserve(feats_down_size_);

    for (size_t i = 0; i < feats_down_lidar_->size(); i++)
    {
        V3D point_lidar((*feats_down_lidar_)[i].x, (*feats_down_lidar_)[i].y, (*feats_down_lidar_)[i].z);
        if (point_lidar[2] == 0) { point_lidar[2] = 0.001; }
        M3D var;
        calcLidarCov(point_lidar, static_cast<float>(config_setting_.dept_err_), static_cast<float>(config_setting_.beam_err_), var);
        lidar_cov_list_.push_back(var);
        const V3D point_imu = extR_ * point_lidar + extT_;
        M3D point_crossmat;
        point_crossmat << SKEW_SYM_MATRX(point_lidar);
        var = extR_ * var * extR_.transpose() + extR_ * point_crossmat * state_.cov_extR * point_crossmat.transpose() 
            * extR_.transpose() + state_.cov_extT;
        imu_cov_list_.push_back(var);
        point_crossmat << SKEW_SYM_MATRX(point_imu);
        cross_mat_list_.push_back(point_crossmat);
    }

    pv_list_.assign(feats_down_size_, pointWithVar());
    ensureResidualSearchCache(static_cast<size_t>(feats_down_size_));
    clearResidualSearchCache();

    int rematch_num = 0;
    M6D H_T_H = M6D::Zero();

    bool EKF_stop_flg = false;
    int iterCount = 0;
    ResidualCacheStats residual_cache_stats_total;
    for (iterCount = 0; iterCount < config_setting_.max_iterations_; iterCount++)
    {
        double total_residual = 0.0;
        PointCloudPtr world_lidar = std::make_shared<PointCloud>();
        TransformLidar(state_.rot, state_.pos, feats_down_lidar_, world_lidar);
        const MD(DIM_STATE, DIM_STATE)& cov = ekf_->getCov();
        M3D rot_var = cov.block<3, 3>(0, 0);
        M3D t_var = cov.block<3, 3>(3, 3);
        for (size_t i = 0; i < feats_down_lidar_->size(); i++)
        {
            pointWithVar& pv = pv_list_[i];
            pv.point_lidar << (*feats_down_lidar_)[i].x, (*feats_down_lidar_)[i].y, (*feats_down_lidar_)[i].z;
            pv.point_world << (*world_lidar)[i].x, (*world_lidar)[i].y, (*world_lidar)[i].z;

            M3D cov = imu_cov_list_[i];
            M3D point_crossmat = cross_mat_list_[i];
            cov = state_.rot * cov * state_.rot.transpose() + state_.rot * (-point_crossmat) * rot_var 
                * (-point_crossmat.transpose()) * state_.rot.transpose() + t_var;
            pv.var = cov;
            pv.lidar_var = lidar_cov_list_[i];
        }
        ptpl_list_.clear();

        const double t_build_start = WallTime();
        ResidualCacheStats cache_stats;
        BuildResidualList(pv_list_, ptpl_list_, iterCount > 0, &cache_stats);
        const double t_build_end = WallTime();
        build_residual_time += (t_build_end - t_build_start) * 1000.0;
        residual_cache_stats_total.hit += cache_stats.hit;
        residual_cache_stats_total.miss += cache_stats.miss;
        residual_cache_stats_total.outside += cache_stats.outside;
        residual_cache_stats_total.match_failed += cache_stats.match_failed;
        residual_cache_stats_total.refreshed += cache_stats.refreshed;
        residual_cache_stats_total.invalidated += cache_stats.invalidated;

        for (const auto& ptpl : ptpl_list_) { total_residual += std::fabs(ptpl.dis_to_plane_); }
        effct_feat_num_ = static_cast<int>(ptpl_list_.size());
        const double avg_residual = effct_feat_num_ > 0 ? total_residual / static_cast<double>(effct_feat_num_) : 0.0;
        logd("[ LIO ] Raw feature num: {}, downsampled feature num: {}, effective feature num: {}, average residual: {:.4f}",
             feats_undistort_ ? feats_undistort_->size() : 0, feats_down_size_, effct_feat_num_, avg_residual);

        if (effct_feat_num_ == 0) { break; }

        Eigen::MatrixXd Hsub(effct_feat_num_, 6);
        Eigen::MatrixXd Hsub_T_R_inv(6, effct_feat_num_);
        Eigen::VectorXd R_inv(effct_feat_num_);
        Eigen::VectorXd meas_vec(effct_feat_num_);
        meas_vec.setZero();

        M3D R_w_l = state_propagat.rot * extR_;
        for (int i = 0; i < effct_feat_num_; i++)
        {
            const auto& ptpl = ptpl_list_[i];
            const pointWithVar& pv = *ptpl.point_;
            const VoxelPlane& plane = *ptpl.plane_;
            const V3D point_imu = extR_ * pv.point_lidar + extT_;
            M3D point_crossmat;

            V3D point_world = state_propagat.rot * point_imu + state_propagat.pos;
            Eigen::Matrix<double, 1, 6> J_nq;
            J_nq.block<1, 3>(0, 0) = point_world - plane.center_;
            J_nq.block<1, 3>(0, 3) = -plane.normal_;

            point_crossmat << SKEW_SYM_MATRX(pv.point_lidar);
            M3D var = R_w_l * pv.lidar_var * R_w_l.transpose()
                    + R_w_l * point_crossmat * state_.cov_extR * point_crossmat.transpose() * R_w_l.transpose() 
                    + state_.cov_extT;
            point_crossmat << SKEW_SYM_MATRX(point_imu);

            double sigma_l = J_nq * plane.plane_var_ * J_nq.transpose();

            R_inv(i) = 1.0 / (0.001 + sigma_l + plane.normal_.transpose() * var * plane.normal_);

            V3D A(point_crossmat * state_.rot.transpose() * plane.normal_);
            Hsub.row(i) << VEC_FROM_ARRAY(A), plane.normal_[0], plane.normal_[1], plane.normal_[2];
            Hsub_T_R_inv.col(i) << A[0] * R_inv(i), A[1] * R_inv(i), A[2] * R_inv(i), plane.normal_[0] * R_inv(i),
                plane.normal_[1] * R_inv(i), plane.normal_[2] * R_inv(i);
            meas_vec(i) = -ptpl.dis_to_plane_;
        }
        EKF_stop_flg = false;
        const VD(6) HTz = Hsub_T_R_inv * meas_vec;
        H_T_H = Hsub_T_R_inv * Hsub;
        auto vec = state_propagat - state_;
        const EKF::UpdateResult update_result = ekf_->solveUpdate(H_T_H, HTz, vec);
        const VD(DIM_STATE) solution = update_result.solution;
        state_ += solution;
        auto rot_add = solution.block<3, 1>(0, 0);
        auto t_add = solution.block<3, 1>(3, 0);
        auto vel_add = solution.block<3, 1>(6, 0);
        if ((rot_add.norm() * 57.3 < 0.01) && (t_add.norm() * 100 < 0.015)) { rematch_num++; }

        logd("[ LIO ]: EKF update, rot_add: {:.4f}, t_add: {:.4f}, vel_add: {:.4f}",
            rot_add.norm() * 57.3, t_add.norm(), vel_add.norm());

        if (!EKF_stop_flg && (rematch_num >= 2 || (iterCount == config_setting_.max_iterations_ - 1)))
        {
            ekf_->commitPosterior(update_result.posterior_cov);
            state_.cov = ekf_->getCov();
            position_last_ = state_.pos;
            EKF_stop_flg = true;
        }
        if (EKF_stop_flg) { break; }
    }

    // DgenerateAnalysis(H_T_H, kappa_r, kappa_t);

    const double t_state_esti_end = WallTime();
    ekf_time = (t_state_esti_end - t_state_esti_start) * 1000.0 - build_residual_time;
    const int residual_cache_total = residual_cache_stats_total.hit + residual_cache_stats_total.miss;
    if (residual_cache_total > 0)
    {
        const double hit_rate = 100.0 * static_cast<double>(residual_cache_stats_total.hit) / static_cast<double>(residual_cache_total);
        logd("[ LIO ] residual search cache total: hit {}, miss {}, outside {}, match_failed {}, refreshed {}, invalidated {}, hit_rate {:.1f}%",
             residual_cache_stats_total.hit, residual_cache_stats_total.miss, residual_cache_stats_total.outside,
             residual_cache_stats_total.match_failed, residual_cache_stats_total.refreshed, residual_cache_stats_total.invalidated, hit_rate);
    }
    logi("[ StateEstimation ] iter count {}, build residual time {:.4f} ms, ekf time {:.4f} ms",
        iterCount + 1, build_residual_time, ekf_time);
}

void VoxelMapManager::TransformLidar(const M3D rot, const V3D t, const PointCloudPtr& input_cloud, PointCloudPtr& trans_cloud)
{
    if (!input_cloud) { return; }
    if (!trans_cloud) { trans_cloud = std::make_shared<PointCloud>(); }
    trans_cloud->clear();
    trans_cloud->reserve(input_cloud->size());
    for (const auto& p_c : *input_cloud)
    {
        V3D p(p_c.x, p_c.y, p_c.z);
        p = (rot * (extR_ * p + extT_) + t);
        Point pi;
        pi.x = static_cast<float>(p(0));
        pi.y = static_cast<float>(p(1));
        pi.z = static_cast<float>(p(2));
        pi.intensity = p_c.intensity;
        trans_cloud->push_back(pi);
    }
}

void VoxelMapManager::BuildVoxelMap()
{
    pointWithVarList input_points;
    input_points.reserve(feats_down_world_ ? feats_down_world_->size() : 0);
    for (size_t i = 0; i < feats_down_world_->size(); i++)
    {
        pointWithVar pv;
        pv.point_world << (*feats_down_world_)[i].x, (*feats_down_world_)[i].y, (*feats_down_world_)[i].z;
        V3D point_lidar((*feats_down_lidar_)[i].x, (*feats_down_lidar_)[i].y, (*feats_down_lidar_)[i].z);
        M3D var;
        calcLidarCov(point_lidar, static_cast<float>(config_setting_.dept_err_), static_cast<float>(config_setting_.beam_err_), var);
        const V3D point_imu = extR_ * point_lidar + extT_;
        M3D point_crossmat;
        // point_crossmat << SKEW_SYM_MATRX(point_imu);
        // var = (state_.rot * extR_) * var * (state_.rot * extR_).transpose() 
        //     + (-point_crossmat) * state_.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose() 
        //     + state_.cov.block<3, 3>(3, 3);
        // pv.var = var;

        point_crossmat << SKEW_SYM_MATRX(point_lidar);
        M3D imu_var = extR_ * var * extR_.transpose() + extR_ * point_crossmat * state_.cov_extR
                    * point_crossmat.transpose() * extR_.transpose() + state_.cov_extT;
        point_crossmat << SKEW_SYM_MATRX(point_imu);
        pv.var = state_.rot * imu_var * state_.rot.transpose() + state_.rot * point_crossmat * state_.cov.block<3, 3>(0, 0)
                    * point_crossmat.transpose() * state_.rot.transpose() + state_.cov.block<3, 3>(3, 3);
        input_points.push_back(pv);
    }
    BuildVoxelMap(input_points);
}

void VoxelMapManager::BuildVoxelMap(const pointWithVarList& input_points)
{
    const float voxel_size = static_cast<float>(config_setting_.max_voxel_size_);
    const float planer_threshold = static_cast<float>(config_setting_.planner_threshold_);
    const int max_layer = config_setting_.max_layer_;
    const int max_points_num = config_setting_.max_points_num_;
    const std::vector<int> layer_init_num = config_setting_.layer_init_num_;

    logi("[ voxel map setting ] Voxel size: {}", voxel_size);
    logi("[ voxel map setting ] Planer threshold: {}", planer_threshold);
    logi("[ voxel map setting ] Max layer: {}", max_layer);
    logi("[ voxel map setting ] Max points num: {}", max_points_num);
    const double inv_voxel_size = 1.0 / voxel_size;

    for (const auto& p_v : input_points)
    {
        int64_t loc_xyz[3];
        for (int j = 0; j < 3; j++)
        {
            loc_xyz[j] = static_cast<int64_t>(std::floor(p_v.point_world[j] * inv_voxel_size));
        }
        VOXEL_LOC position(loc_xyz[0], loc_xyz[1], loc_xyz[2]);
        auto iter = voxel_map_.find(position);
        if (iter != voxel_map_.end())
        {
            VoxelOctoTree* octo_tree = iter->second;
            octo_tree->temp_points_.push_back(p_v);
            octo_tree->new_points_++;
        }
        else
        {
            VoxelOctoTree* octo_tree = new VoxelOctoTree(max_layer, 0, layer_init_num[0], max_points_num, planer_threshold);
            voxel_map_.emplace(position, octo_tree);
            octo_tree->quater_length_ = voxel_size / 4;
            octo_tree->voxel_center_[0] = (0.5 + position.x) * voxel_size;
            octo_tree->voxel_center_[1] = (0.5 + position.y) * voxel_size;
            octo_tree->voxel_center_[2] = (0.5 + position.z) * voxel_size;
            octo_tree->temp_points_.push_back(p_v);
            octo_tree->new_points_++;
            octo_tree->layer_init_num_ = layer_init_num;
        }
    }
    for (auto& iter : voxel_map_) { iter.second->init_octo_tree(); }
}

void VoxelMapManager::UpdateVoxelMap(const pointWithVarList& input_points)
{
    const float voxel_size = static_cast<float>(config_setting_.max_voxel_size_);
    const float planer_threshold = static_cast<float>(config_setting_.planner_threshold_);
    const int max_layer = config_setting_.max_layer_;
    const int max_points_num = config_setting_.max_points_num_;
    const std::vector<int> layer_init_num = config_setting_.layer_init_num_;
    const double inv_voxel_size = 1.0 / voxel_size;

    for (const auto& p_v : input_points)
    {
        int64_t loc_xyz[3];
        for (int j = 0; j < 3; j++)
        {
            loc_xyz[j] = static_cast<int64_t>(std::floor(p_v.point_world[j] * inv_voxel_size));
        }
        VOXEL_LOC position(loc_xyz[0], loc_xyz[1], loc_xyz[2]);
        auto iter = voxel_map_.find(position);
        if (iter != voxel_map_.end())
        {
            iter->second->UpdateOctoTree(p_v);
        }
        else
        {
            VoxelOctoTree* octo_tree = new VoxelOctoTree(max_layer, 0, layer_init_num[0], max_points_num, planer_threshold);
            voxel_map_.emplace(position, octo_tree);
            octo_tree->layer_init_num_ = layer_init_num;
            octo_tree->quater_length_ = voxel_size / 4;
            octo_tree->voxel_center_[0] = (0.5 + position.x) * voxel_size;
            octo_tree->voxel_center_[1] = (0.5 + position.y) * voxel_size;
            octo_tree->voxel_center_[2] = (0.5 + position.z) * voxel_size;
            octo_tree->UpdateOctoTree(p_v);
        }
    }
}

void VoxelMapManager::ensureResidualSearchCache(size_t size)
{
    if (residual_search_cache_.size() != size)
    {
        residual_search_cache_.assign(size, ResidualSearchCache());
    }
}

void VoxelMapManager::clearResidualSearchCache()
{
    for (auto& cache : residual_search_cache_)
    {
        cache = ResidualSearchCache();
    }
}

bool VoxelMapManager::isPointInsideOcto(const VoxelOctoTree* octo, const V3D& point_world) const
{
    if (octo == nullptr) { return false; }

    const double half_length = 2.0 * static_cast<double>(octo->quater_length_);
    const double eps = std::max(1e-6, half_length * 1e-6);
    return point_world[0] >= octo->voxel_center_[0] - half_length - eps
        && point_world[0] <= octo->voxel_center_[0] + half_length + eps
        && point_world[1] >= octo->voxel_center_[1] - half_length - eps
        && point_world[1] <= octo->voxel_center_[1] + half_length + eps
        && point_world[2] >= octo->voxel_center_[2] - half_length - eps
        && point_world[2] <= octo->voxel_center_[2] + half_length + eps;
}

bool VoxelMapManager::buildResidualFromSearchEntry(pointWithVar& pv, const VoxelOctoTree* start_octo, PointToPlane& single_ptpl)
{
    if (start_octo == nullptr) { return false; }

    const VoxelOctoTree* matched_octo = start_octo->find_correspond(pv.point_world);
    if (matched_octo == nullptr) { return false; }

    bool is_sucess = false;
    double prob = 0.0;
    build_single_residual(pv, matched_octo, matched_octo->layer_, is_sucess, prob, single_ptpl);
    return is_sucess;
}

void VoxelMapManager::BuildResidualList(pointWithVarList& pv_list, PointToPlaneList& ptpl_list, bool use_cache,
                                        ResidualCacheStats* cache_stats)
{
    const double voxel_size = config_setting_.max_voxel_size_;
    const double inv_voxel_size = 1.0 / voxel_size;
    ptpl_list.clear();
    ptpl_list.reserve(pv_list.size());
    if (residual_search_cache_.size() != pv_list.size())
    {
        ensureResidualSearchCache(pv_list.size());
    }

    for (size_t i = 0; i < pv_list.size(); i++)
    {
        pointWithVar& pv = pv_list[i];
        PointToPlane single_ptpl;
        if (use_cache)
        {
            ResidualSearchCache& cache = residual_search_cache_[i];
            if (cache.valid && cache.octo != nullptr)
            {
                if (isPointInsideOcto(cache.octo, pv.point_world))
                {
                    if (buildResidualFromSearchEntry(pv, cache.octo, single_ptpl))
                    {
                        if (cache_stats) { cache_stats->hit++; }
                        ptpl_list.push_back(single_ptpl);
                        continue;
                    }
                    if (cache_stats) { cache_stats->match_failed++; }
                }
                else
                {
                    if (cache_stats) { cache_stats->outside++; }
                }
            }
            if (cache_stats) { cache_stats->miss++; }
        }

        int64_t loc_xyz[3];
        for (int j = 0; j < 3; j++)
        {
            loc_xyz[j] = static_cast<int64_t>(std::floor(pv.point_world[j] * inv_voxel_size));
        }
        VOXEL_LOC position(loc_xyz[0], loc_xyz[1], loc_xyz[2]);
        auto iter = voxel_map_.find(position);
        if (iter != voxel_map_.end())
        {
            VoxelOctoTree* current_octo = iter->second;
            bool is_sucess = false;
            double prob = 0;
            VOXEL_LOC matched_position = position;
            const VoxelOctoTree* matched_octo = current_octo;
            build_single_residual(pv, current_octo, 0, is_sucess, prob, single_ptpl);
            if (!is_sucess)
            {
                VOXEL_LOC near_position = position;
                if (pv.point_world[0] > (current_octo->voxel_center_[0] + current_octo->quater_length_)) { near_position.x = near_position.x + 1; }
                else if (pv.point_world[0] < (current_octo->voxel_center_[0] - current_octo->quater_length_)) { near_position.x = near_position.x - 1; }
                if (pv.point_world[1] > (current_octo->voxel_center_[1] + current_octo->quater_length_)) { near_position.y = near_position.y + 1; }
                else if (pv.point_world[1] < (current_octo->voxel_center_[1] - current_octo->quater_length_)) { near_position.y = near_position.y - 1; }
                if (pv.point_world[2] > (current_octo->voxel_center_[2] + current_octo->quater_length_)) { near_position.z = near_position.z + 1; }
                else if (pv.point_world[2] < (current_octo->voxel_center_[2] - current_octo->quater_length_)) { near_position.z = near_position.z - 1; }
                auto iter_near = voxel_map_.find(near_position);
                if (iter_near != voxel_map_.end())
                {
                    matched_position = near_position;
                    matched_octo = iter_near->second;
                    build_single_residual(pv, iter_near->second, 0, is_sucess, prob, single_ptpl);
                }
            }
            if (is_sucess)
            {
                ResidualSearchCache& cache = residual_search_cache_[i];
                cache.octo = matched_octo;
                cache.root_position = matched_position;
                cache.valid = matched_octo != nullptr;
                if (cache_stats) { cache_stats->refreshed++; }
                ptpl_list.push_back(single_ptpl);
            }
            else
            {
                ResidualSearchCache& cache = residual_search_cache_[i];
                if (cache.valid && cache_stats) { cache_stats->invalidated++; }
                cache = ResidualSearchCache();
            }
        }
        else
        {
            ResidualSearchCache& cache = residual_search_cache_[i];
            if (cache.valid && cache_stats) { cache_stats->invalidated++; }
            cache = ResidualSearchCache();
        }
    }
}

void VoxelMapManager::build_single_residual(pointWithVar& pv, const VoxelOctoTree* current_octo, const int current_layer, bool& is_sucess,
                                            double& prob, PointToPlane& single_ptpl)
{
    const int max_layer = config_setting_.max_layer_;
    const double sigma_num = config_setting_.sigma_num_;

    const double radius_k = 3.0;
    V3D point_world = pv.point_world;
    if (current_octo->plane_ptr_->is_plane_)
    {
        VoxelPlane& plane = *current_octo->plane_ptr_;
        float dis_to_plane = std::fabs(plane.normal_(0) * point_world(0) + plane.normal_(1) * point_world(1) + plane.normal_(2) * point_world(2) + plane.d_);
        float dis_to_center = (plane.center_(0) - point_world(0)) * (plane.center_(0) - point_world(0)) +
                            (plane.center_(1) - point_world(1)) * (plane.center_(1) - point_world(1)) +
                            (plane.center_(2) - point_world(2)) * (plane.center_(2) - point_world(2));
        float range_dis = std::sqrt(dis_to_center - dis_to_plane * dis_to_plane);

        if (range_dis <= radius_k * plane.radius_)
        {
            Eigen::Matrix<double, 1, 6> J_nq;
            J_nq.block<1, 3>(0, 0) = point_world - plane.center_;
            J_nq.block<1, 3>(0, 3) = -plane.normal_;
            double sigma_l = J_nq * plane.plane_var_ * J_nq.transpose();
            sigma_l += plane.normal_.transpose() * pv.var * plane.normal_;
            if (dis_to_plane < sigma_num * std::sqrt(sigma_l))
            {
                is_sucess = true;
                double this_prob = 1.0 / (std::sqrt(sigma_l)) * std::exp(-0.5 * dis_to_plane * dis_to_plane / sigma_l);
                if (this_prob > prob)
                {
                    prob = this_prob;
                    single_ptpl.point_ = &pv;
                    single_ptpl.plane_ = &plane;
                    single_ptpl.dis_to_plane_ = plane.normal_(0) * point_world(0) + plane.normal_(1) * point_world(1) + plane.normal_(2) * point_world(2) + plane.d_;
                }
                return;
            }
            else
            {
                return;
            }
        }
        else
        {
            return;
        }
    }
    else
    {
        if (current_layer < max_layer)
        {
            for (size_t leafnum = 0; leafnum < 8; leafnum++)
            {
                if (current_octo->leaves_[leafnum] != nullptr)
                {
                    VoxelOctoTree* leaf_octo = current_octo->leaves_[leafnum];
                    build_single_residual(pv, leaf_octo, current_layer + 1, is_sucess, prob, single_ptpl);
                }
            }
            return;
        }
        else
        {
            return;
        }
    }
}

void VoxelMapManager::mapSliding()
{
    if ((position_last_ - last_slide_position).norm() < config_setting_.sliding_thresh)
    {
        logd("[ LIO ] Last sliding length: {:.2f} m", (position_last_ - last_slide_position).norm());
        return;
    }

    last_slide_position = position_last_;
    const double t_sliding_start = WallTime();
    float loc_xyz[3];
    for (int j = 0; j < 3; j++)
    {
        loc_xyz[j] = static_cast<float>(position_last_[j]) / static_cast<float>(config_setting_.max_voxel_size_);
        if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0f; }
    }
    clearMemOutOfMap(static_cast<int64_t>(loc_xyz[0]) + config_setting_.half_map_size, static_cast<int64_t>(loc_xyz[0]) - config_setting_.half_map_size,
                     static_cast<int64_t>(loc_xyz[1]) + config_setting_.half_map_size, static_cast<int64_t>(loc_xyz[1]) - config_setting_.half_map_size,
                     static_cast<int64_t>(loc_xyz[2]) + config_setting_.half_map_size, static_cast<int64_t>(loc_xyz[2]) - config_setting_.half_map_size);
    const double t_sliding_end = WallTime();
    logi("[ LIO ] Map sliding using {:.2f} s", t_sliding_end - t_sliding_start);
}

void VoxelMapManager::clearMemOutOfMap(const int& x_max, const int& x_min, const int& y_max, const int& y_min, const int& z_max, const int& z_min)
{
    int delete_voxel_cout = 0;
    for (auto it = voxel_map_.begin(); it != voxel_map_.end();)
    {
        const VOXEL_LOC& loc = it->first;
        const bool should_remove = loc.x > x_max || loc.x < x_min || loc.y > y_max || loc.y < y_min || loc.z > z_max || loc.z < z_min;
        if (should_remove)
        {
            delete it->second;
            it = voxel_map_.erase(it);
            delete_voxel_cout++;
        }
        else
        {
            ++it;
        }
    }
    logi("[ LIO ] Delete {} root voxels", delete_voxel_cout);
}

void VoxelMapManager::DgenerateAnalysis(const M6D& HTH, V3D& kappa_r, V3D& kappa_t)
{
    const int R_idx = 0;
    const int t_idx = 3;

    const M3D& Hrr = HTH.block<3, 3>(R_idx, R_idx);
    const M3D& Hrt = HTH.block<3, 3>(R_idx, t_idx);
    const M3D& Htt = HTH.block<3, 3>(t_idx, t_idx);

    // shur complement
    M3D sr = Hrr - Hrt * Htt.inverse() * Hrt.transpose();
    M3D st = Htt - Hrt.transpose() * Hrr.inverse() * Hrt;

    // compute the eigenvalues of sr
    Eigen::SelfAdjointEigenSolver<M3D> es(sr, Eigen::ComputeEigenvectors);
    V3D eigenvalues = es.eigenvalues();
    for (int i = 0; i < 3; i++) {
        kappa_r[i] = eigenvalues[2] / eigenvalues[i];
    }
    // r_V = es.eigenvectors();

    Eigen::SelfAdjointEigenSolver<M3D> es2(st, Eigen::ComputeEigenvectors);
    V3D eigenvalues2 = es2.eigenvalues();
    for (int i = 0; i < 3; i++) {
        kappa_t[i] = eigenvalues2[2] / eigenvalues2[i];
    }
    // t_V = es2.eigenvectors();
}

} // namespace Feyman_lio
