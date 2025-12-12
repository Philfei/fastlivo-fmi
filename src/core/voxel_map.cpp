// Ported from FAST-LIVO2 voxel map implementation.
// Adapted to rely on types defined in src/core/common and to avoid ROS/PCL dependencies.

#include "voxel_map.h"

#include "tools/logger.h"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <chrono>
#include <cmath>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace Feyman_lio {

namespace {
double WallTime()
{
#ifdef _OPENMP
    return omp_get_wtime();
#else
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
#endif
}
} // namespace

static int voxel_plane_id = 0;
int VoxelMapManager::plane_num_ = 0;

void calcBodyCov(V3D& pb, const float range_inc, const float degree_inc, M3D& cov)
{
    if (pb[2] == 0) { pb[2] = 0.0001; }
    const double range = std::sqrt(pb[0] * pb[0] + pb[1] * pb[1] + pb[2] * pb[2]);
    const double range_var = static_cast<double>(range_inc) * static_cast<double>(range_inc);
    Eigen::Matrix2d direction_var;
    const double sin_inc = std::sin(DEG2RAD(degree_inc));
    direction_var << sin_inc * sin_inc, 0.0, 0.0, sin_inc * sin_inc;
    V3D direction(pb);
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

VoxelOctoTree::VoxelOctoTree(int max_layer, int layer, int points_size_threshold, int max_points_num, float planer_threshold)
    : plane_ptr_(new VoxelPlane()),
      layer_(layer),
      octo_state_(0),
      quater_length_(0.0f),
      planer_threshold_(planer_threshold),
      points_size_threshold_(points_size_threshold),
      update_size_threshold_(5),
      max_points_num_(max_points_num),
      max_layer_(max_layer),
      new_points_(0),
      init_octo_(false),
      update_enable_(true)
{
    for (auto& leaf : leaves_) { leaf = nullptr; }
}

VoxelOctoTree::~VoxelOctoTree()
{
    for (auto& leaf : leaves_) { delete leaf; }
    delete plane_ptr_;
}

void VoxelOctoTree::init_plane(const pointWithVarList& points, VoxelPlane* plane)
{
    plane->plane_var_ = M6D::Zero();
    plane->covariance_ = M3D::Zero();
    plane->center_ = V3D::Zero();
    plane->normal_ = V3D::Zero();
    plane->points_size_ = static_cast<int>(points.size());
    plane->radius_ = 0;
    for (const auto& pv : points)
    {
        plane->covariance_ += pv.point_w * pv.point_w.transpose();
        plane->center_ += pv.point_w;
    }
    plane->center_ = plane->center_ / plane->points_size_;
    plane->covariance_ = plane->covariance_ / plane->points_size_ - plane->center_ * plane->center_.transpose();
    Eigen::EigenSolver<M3D> es(plane->covariance_);
    Eigen::Matrix3cd evecs = es.eigenvectors();
    Eigen::Vector3cd evals = es.eigenvalues();
    Eigen::Vector3d evalsReal = evals.real();
    Eigen::Matrix3f::Index evalsMin, evalsMax;
    evalsReal.rowwise().sum().minCoeff(&evalsMin);
    evalsReal.rowwise().sum().maxCoeff(&evalsMax);
    const int evalsMid = 3 - evalsMin - evalsMax;
    Eigen::Vector3d evecMin = evecs.real().col(evalsMin);
    Eigen::Vector3d evecMid = evecs.real().col(evalsMid);
    Eigen::Vector3d evecMax = evecs.real().col(evalsMax);
    M3D J_Q;
    J_Q << 1.0 / plane->points_size_, 0, 0, 0, 1.0 / plane->points_size_, 0, 0, 0, 1.0 / plane->points_size_;
    if (evalsReal(evalsMin) < planer_threshold_)
    {
        for (size_t i = 0; i < points.size(); i++)
        {
            Eigen::Matrix<double, 6, 3> J;
            M3D F;
            for (int m = 0; m < 3; m++)
            {
                if (m != static_cast<int>(evalsMin))
                {
                    Eigen::Matrix<double, 1, 3> F_m =
                        (points[i].point_w - plane->center_).transpose() / ((plane->points_size_) * (evalsReal[evalsMin] - evalsReal[m])) *
                        (evecs.real().col(m) * evecs.real().col(evalsMin).transpose() + evecs.real().col(evalsMin) * evecs.real().col(m).transpose());
                    F.row(m) = F_m;
                }
                else
                {
                    Eigen::Matrix<double, 1, 3> F_m;
                    F_m << 0, 0, 0;
                    F.row(m) = F_m;
                }
            }
            J.block<3, 3>(0, 0) = evecs.real() * F;
            J.block<3, 3>(3, 0) = J_Q;
            plane->plane_var_ += J * points[i].var * J.transpose();
        }

        plane->normal_ << evecs.real()(0, evalsMin), evecs.real()(1, evalsMin), evecs.real()(2, evalsMin);
        plane->y_normal_ << evecs.real()(0, evalsMid), evecs.real()(1, evalsMid), evecs.real()(2, evalsMid);
        plane->x_normal_ << evecs.real()(0, evalsMax), evecs.real()(1, evalsMax), evecs.real()(2, evalsMax);
        plane->min_eigen_value_ = evalsReal(evalsMin);
        plane->mid_eigen_value_ = evalsReal(evalsMid);
        plane->max_eigen_value_ = evalsReal(evalsMax);
        plane->radius_ = std::sqrt(evalsReal(evalsMax));
        plane->d_ = -(plane->normal_(0) * plane->center_(0) + plane->normal_(1) * plane->center_(1) + plane->normal_(2) * plane->center_(2));
        plane->is_plane_ = true;
        plane->is_update_ = true;
        if (!plane->is_init_)
        {
            plane->id_ = voxel_plane_id;
            voxel_plane_id++;
            plane->is_init_ = true;
        }

        VoxelMapManager::plane_num_++;
    }
    else
    {
        plane->is_update_ = true;
        plane->is_plane_ = false;
    }
}

void VoxelOctoTree::init_octo_tree()
{
    if (temp_points_.size() > static_cast<size_t>(points_size_threshold_))
    {
        init_plane(temp_points_, plane_ptr_);
        if (plane_ptr_->is_plane_)
        {
            octo_state_ = 0;
            if (temp_points_.size() > static_cast<size_t>(max_points_num_))
            {
                update_enable_ = false;
                pointWithVarList().swap(temp_points_);
                new_points_ = 0;
            }
        }
        else
        {
            octo_state_ = 1;
            cut_octo_tree();
        }
        init_octo_ = true;
        new_points_ = 0;
    }
}

void VoxelOctoTree::cut_octo_tree()
{
    if (layer_ >= max_layer_)
    {
        octo_state_ = 0;
        return;
    }
    for (size_t i = 0; i < temp_points_.size(); i++)
    {
        int xyz[3] = {0, 0, 0};
        if (temp_points_[i].point_w[0] > voxel_center_[0]) { xyz[0] = 1; }
        if (temp_points_[i].point_w[1] > voxel_center_[1]) { xyz[1] = 1; }
        if (temp_points_[i].point_w[2] > voxel_center_[2]) { xyz[2] = 1; }
        int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
        if (leaves_[leafnum] == nullptr)
        {
            const int next_layer_init = (layer_ + 1 < static_cast<int>(layer_init_num_.size())) ? layer_init_num_[layer_ + 1] : 5;
            leaves_[leafnum] = new VoxelOctoTree(max_layer_, layer_ + 1, next_layer_init, max_points_num_, planer_threshold_);
            leaves_[leafnum]->layer_init_num_ = layer_init_num_;
            leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
            leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
            leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
            leaves_[leafnum]->quater_length_ = quater_length_ / 2;
        }
        leaves_[leafnum]->temp_points_.push_back(temp_points_[i]);
        leaves_[leafnum]->new_points_++;
    }
    for (size_t i = 0; i < 8; i++)
    {
        if (leaves_[i] != nullptr)
        {
            if (leaves_[i]->temp_points_.size() > static_cast<size_t>(leaves_[i]->points_size_threshold_))
            {
                init_plane(leaves_[i]->temp_points_, leaves_[i]->plane_ptr_);
                if (leaves_[i]->plane_ptr_->is_plane_)
                {
                    leaves_[i]->octo_state_ = 0;
                    if (leaves_[i]->temp_points_.size() > static_cast<size_t>(leaves_[i]->max_points_num_))
                    {
                        leaves_[i]->update_enable_ = false;
                        pointWithVarList().swap(leaves_[i]->temp_points_);
                        new_points_ = 0;
                    }
                }
                else
                {
                    leaves_[i]->octo_state_ = 1;
                    leaves_[i]->cut_octo_tree();
                }
                leaves_[i]->init_octo_ = true;
                leaves_[i]->new_points_ = 0;
            }
        }
    }
}

void VoxelOctoTree::UpdateOctoTree(const pointWithVar& pv)
{
    if (!init_octo_)
    {
        new_points_++;
        temp_points_.push_back(pv);
        if (temp_points_.size() > static_cast<size_t>(points_size_threshold_)) { init_octo_tree(); }
    }
    else
    {
        if (plane_ptr_->is_plane_)
        {
            if (update_enable_)
            {
                new_points_++;
                temp_points_.push_back(pv);
                if (new_points_ > update_size_threshold_)
                {
                    init_plane(temp_points_, plane_ptr_);
                    new_points_ = 0;
                }
                if (temp_points_.size() >= static_cast<size_t>(max_points_num_))
                {
                    update_enable_ = false;
                    pointWithVarList().swap(temp_points_);
                    new_points_ = 0;
                }
            }
        }
        else
        {
            if (layer_ < max_layer_)
            {
                int xyz[3] = {0, 0, 0};
                if (pv.point_w[0] > voxel_center_[0]) { xyz[0] = 1; }
                if (pv.point_w[1] > voxel_center_[1]) { xyz[1] = 1; }
                if (pv.point_w[2] > voxel_center_[2]) { xyz[2] = 1; }
                const int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
                if (leaves_[leafnum] != nullptr)
                {
                    leaves_[leafnum]->UpdateOctoTree(pv);
                }
                else
                {
                    const int next_layer_init = (layer_ + 1 < static_cast<int>(layer_init_num_.size())) ? layer_init_num_[layer_ + 1] : 5;
                    leaves_[leafnum] = new VoxelOctoTree(max_layer_, layer_ + 1, next_layer_init, max_points_num_, planer_threshold_);
                    leaves_[leafnum]->layer_init_num_ = layer_init_num_;
                    leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
                    leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
                    leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
                    leaves_[leafnum]->quater_length_ = quater_length_ / 2;
                    leaves_[leafnum]->UpdateOctoTree(pv);
                }
            }
            else
            {
                if (update_enable_)
                {
                    new_points_++;
                    temp_points_.push_back(pv);
                    if (new_points_ > update_size_threshold_)
                    {
                        init_plane(temp_points_, plane_ptr_);
                        new_points_ = 0;
                    }
                    if (temp_points_.size() > static_cast<size_t>(max_points_num_))
                    {
                        update_enable_ = false;
                        pointWithVarList().swap(temp_points_);
                        new_points_ = 0;
                    }
                }
            }
        }
    }
}

VoxelOctoTree* VoxelOctoTree::find_correspond(V3D pw)
{
    if (!init_octo_ || plane_ptr_->is_plane_ || (layer_ >= max_layer_)) { return this; }

    int xyz[3] = {0, 0, 0};
    xyz[0] = pw[0] > voxel_center_[0] ? 1 : 0;
    xyz[1] = pw[1] > voxel_center_[1] ? 1 : 0;
    xyz[2] = pw[2] > voxel_center_[2] ? 1 : 0;
    const int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];

    return (leaves_[leafnum] != nullptr) ? leaves_[leafnum]->find_correspond(pw) : this;
}

VoxelOctoTree* VoxelOctoTree::Insert(const pointWithVar& pv)
{
    if ((!init_octo_) || (init_octo_ && plane_ptr_->is_plane_) || (init_octo_ && (!plane_ptr_->is_plane_) && (layer_ >= max_layer_)))
    {
        new_points_++;
        temp_points_.push_back(pv);
        return this;
    }

    if (init_octo_ && (!plane_ptr_->is_plane_) && (layer_ < max_layer_))
    {
        int xyz[3] = {0, 0, 0};
        xyz[0] = pv.point_w[0] > voxel_center_[0] ? 1 : 0;
        xyz[1] = pv.point_w[1] > voxel_center_[1] ? 1 : 0;
        xyz[2] = pv.point_w[2] > voxel_center_[2] ? 1 : 0;
        const int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
        if (leaves_[leafnum] != nullptr) { return leaves_[leafnum]->Insert(pv); }
        leaves_[leafnum] = new VoxelOctoTree(max_layer_, layer_ + 1, layer_init_num_[layer_ + 1], max_points_num_, planer_threshold_);
        leaves_[leafnum]->layer_init_num_ = layer_init_num_;
        leaves_[leafnum]->voxel_center_[0] = voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
        leaves_[leafnum]->voxel_center_[1] = voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
        leaves_[leafnum]->voxel_center_[2] = voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
        leaves_[leafnum]->quater_length_ = quater_length_ / 2;
        return leaves_[leafnum]->Insert(pv);
    }
    return nullptr;
}

VoxelMapManager::VoxelMapManager(const VoxelMapConfig& config_setting, std::unordered_map<VOXEL_LOC, VoxelOctoTree*>& voxel_map)
    : config_setting_(config_setting), voxel_map_(voxel_map)
{
    feats_undistort_ = std::make_shared<PointCloud>();
    feats_down_body_ = std::make_shared<PointCloud>();
    feats_down_world_ = std::make_shared<PointCloud>();
}

void VoxelMapManager::StateEstimation(LioState& state_propagat)
{
    build_residual_time = 0.0;
    ekf_time = 0.0;
    // state_ = state_propagat;

    feats_down_size_ = feats_down_body_ ? static_cast<int>(feats_down_body_->size()) : 0;
    if (feats_down_size_ == 0 || !feats_down_world_ || feats_down_world_->empty())
    {
        logw("[StateEstimation] Empty downsampled feature set, skip.");
        return;
    }

    const double t_state_esti_start = WallTime();
    cross_mat_list_.clear();
    cross_mat_list_.reserve(feats_down_size_);
    body_cov_list_.clear();
    body_cov_list_.reserve(feats_down_size_);

    for (size_t i = 0; i < feats_down_body_->size(); i++)
    {
        V3D point_this((*feats_down_body_)[i].pos[0], (*feats_down_body_)[i].pos[1], (*feats_down_body_)[i].pos[2]);
        if (point_this[2] == 0) { point_this[2] = 0.001; }
        M3D var;
        calcBodyCov(point_this, static_cast<float>(config_setting_.dept_err_), static_cast<float>(config_setting_.beam_err_), var);
        body_cov_list_.push_back(var);
        point_this = extR_ * point_this + extT_;
        M3D point_crossmat;
        point_crossmat << SKEW_SYM_MATRX(point_this);
        cross_mat_list_.push_back(point_crossmat);
    }

    pv_list_.assign(feats_down_size_, pointWithVar());

    int rematch_num = 0;
    MD(DIM_STATE, DIM_STATE) G, H_T_H, I_STATE;
    G.setZero();
    H_T_H.setZero();
    I_STATE.setIdentity();

    bool EKF_stop_flg = false;
    int iterCount = 0;
    for (iterCount = 0; iterCount < config_setting_.max_iterations_; iterCount++)
    {
        double total_residual = 0.0;
        PointCloudPtr world_lidar = std::make_shared<PointCloud>();
        TransformLidar(state_.rot, state_.pos, feats_down_body_, world_lidar);
        M3D rot_var = state_.cov.block<3, 3>(0, 0);
        M3D t_var = state_.cov.block<3, 3>(3, 3);
        for (size_t i = 0; i < feats_down_body_->size(); i++)
        {
            pointWithVar& pv = pv_list_[i];
            pv.point_b << (*feats_down_body_)[i].pos[0], (*feats_down_body_)[i].pos[1], (*feats_down_body_)[i].pos[2];
            pv.point_w << (*world_lidar)[i].pos[0], (*world_lidar)[i].pos[1], (*world_lidar)[i].pos[2];

            M3D cov = body_cov_list_[i];
            M3D point_crossmat = cross_mat_list_[i];
            cov = state_.rot * cov * state_.rot.transpose() + (-point_crossmat) * rot_var * (-point_crossmat.transpose()) + t_var;
            pv.var = cov;
            pv.body_var = body_cov_list_[i];
        }
        ptpl_list_.clear();

        const double t_build_start = WallTime();
        BuildResidualListOMP(pv_list_, ptpl_list_);
        const double t_build_end = WallTime();
        build_residual_time = (t_build_end - t_build_start) * 1000.0;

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

        for (int i = 0; i < effct_feat_num_; i++)
        {
            auto& ptpl = ptpl_list_[i];
            V3D point_this = extR_ * ptpl.point_b_ + extT_;
            M3D point_crossmat;
            point_crossmat << SKEW_SYM_MATRX(point_this);

            V3D point_world = state_propagat.rot * point_this + state_propagat.pos;
            Eigen::Matrix<double, 1, 6> J_nq;
            J_nq.block<1, 3>(0, 0) = point_world - ptpl_list_[i].center_;
            J_nq.block<1, 3>(0, 3) = -ptpl_list_[i].normal_;

            M3D var = state_propagat.rot * extR_ * ptpl_list_[i].body_cov_ * (state_propagat.rot * extR_).transpose();

            double sigma_l = J_nq * ptpl_list_[i].plane_var_ * J_nq.transpose();

            R_inv(i) = 1.0 / (0.001 + sigma_l + ptpl_list_[i].normal_.transpose() * var * ptpl_list_[i].normal_);

            V3D A(point_crossmat * state_.rot.transpose() * ptpl_list_[i].normal_);
            Hsub.row(i) << VEC_FROM_ARRAY(A), ptpl_list_[i].normal_[0], ptpl_list_[i].normal_[1], ptpl_list_[i].normal_[2];
            Hsub_T_R_inv.col(i) << A[0] * R_inv(i), A[1] * R_inv(i), A[2] * R_inv(i), ptpl_list_[i].normal_[0] * R_inv(i),
                ptpl_list_[i].normal_[1] * R_inv(i), ptpl_list_[i].normal_[2] * R_inv(i);
            meas_vec(i) = -ptpl_list_[i].dis_to_plane_;
        }
        EKF_stop_flg = false;
        MD(DIM_STATE, DIM_STATE) K_1;
        auto&& HTz = Hsub_T_R_inv * meas_vec;
        H_T_H.block<6, 6>(0, 0) = Hsub_T_R_inv * Hsub;
        K_1 = (H_T_H + state_.cov.inverse()).inverse();
        G.block<DIM_STATE, 6>(0, 0) = K_1.block<DIM_STATE, 6>(0, 0) * H_T_H.block<6, 6>(0, 0);
        auto vec = state_propagat - state_;
        VD(DIM_STATE) solution =
            K_1.block<DIM_STATE, 6>(0, 0) * HTz + vec.block<DIM_STATE, 1>(0, 0) - G.block<DIM_STATE, 6>(0, 0) * vec.block<6, 1>(0, 0);
        state_ += solution;
        auto rot_add = solution.block<3, 1>(0, 0);
        auto t_add = solution.block<3, 1>(3, 0);
        auto vel_add = solution.block<3, 1>(6, 0);
        if ((rot_add.norm() * 57.3 < 0.01) && (t_add.norm() * 100 < 0.015)) { rematch_num++; }

        logd("[ LIO ]: EKF update, rot_add: {:.4f}, t_add: {:.4f}, vel_add: {:.4f}", 
            rot_add.norm()*57.3, t_add.norm(), vel_add.norm());

        if (!EKF_stop_flg && (rematch_num >= 2 || (iterCount == config_setting_.max_iterations_ - 1)))
        {
            state_.cov = (I_STATE - G) * state_.cov;
            position_last_ = state_.pos;
            EKF_stop_flg = true;
        }
        if (EKF_stop_flg) { break; }
    }

    state_propagat = state_;

    const double t_state_esti_end = WallTime();
    ekf_time = (t_state_esti_end - t_state_esti_start) * 1000.0 - build_residual_time;
    logi("[ StateEstimation ] iter count {}, build residual time {:.4f} ms, ekf time {:.4f} ms", 
        iterCount, build_residual_time, ekf_time);
}

void VoxelMapManager::TransformLidar(const M3D rot, const V3D t, const PointCloudPtr& input_cloud, PointCloudPtr& trans_cloud)
{
    if (!trans_cloud) { trans_cloud = std::make_shared<PointCloud>(); }
    trans_cloud->clear();
    if (!input_cloud) { return; }
    trans_cloud->reserve(input_cloud->size());
    for (const auto& p_c : *input_cloud)
    {
        V3D p(p_c.pos[0], p_c.pos[1], p_c.pos[2]);
        p = (rot * (extR_ * p + extT_) + t);
        Point pi;
        pi.pos[0] = static_cast<float>(p(0));
        pi.pos[1] = static_cast<float>(p(1));
        pi.pos[2] = static_cast<float>(p(2));
        pi.intensity = p_c.intensity;
        trans_cloud->push_back(pi);
    }
}

void VoxelMapManager::BuildVoxelMap()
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

    pointWithVarList input_points;
    input_points.reserve(feats_down_world_ ? feats_down_world_->size() : 0);

    for (size_t i = 0; i < feats_down_world_->size(); i++)
    {
        pointWithVar pv;
        pv.point_w << (*feats_down_world_)[i].pos[0], (*feats_down_world_)[i].pos[1], (*feats_down_world_)[i].pos[2];
        V3D point_this((*feats_down_body_)[i].pos[0], (*feats_down_body_)[i].pos[1], (*feats_down_body_)[i].pos[2]);
        M3D var;
        calcBodyCov(point_this, static_cast<float>(config_setting_.dept_err_), static_cast<float>(config_setting_.beam_err_), var);
        M3D point_crossmat;
        point_crossmat << SKEW_SYM_MATRX(point_this);
        var = (state_.rot * extR_) * var * (state_.rot * extR_).transpose() +
              (-point_crossmat) * state_.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose() + state_.cov.block<3, 3>(3, 3);
        pv.var = var;
        input_points.push_back(pv);
    }

    for (const auto& p_v : input_points)
    {
        float loc_xyz[3];
        for (int j = 0; j < 3; j++)
        {
            loc_xyz[j] = p_v.point_w[j] / voxel_size;
            if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0f; }
        }
        VOXEL_LOC position(static_cast<int64_t>(loc_xyz[0]), static_cast<int64_t>(loc_xyz[1]), static_cast<int64_t>(loc_xyz[2]));
        auto iter = voxel_map_.find(position);
        if (iter != voxel_map_.end())
        {
            voxel_map_[position]->temp_points_.push_back(p_v);
            voxel_map_[position]->new_points_++;
        }
        else
        {
            VoxelOctoTree* octo_tree = new VoxelOctoTree(max_layer, 0, layer_init_num[0], max_points_num, planer_threshold);
            voxel_map_[position] = octo_tree;
            voxel_map_[position]->quater_length_ = voxel_size / 4;
            voxel_map_[position]->voxel_center_[0] = (0.5 + position.x) * voxel_size;
            voxel_map_[position]->voxel_center_[1] = (0.5 + position.y) * voxel_size;
            voxel_map_[position]->voxel_center_[2] = (0.5 + position.z) * voxel_size;
            voxel_map_[position]->temp_points_.push_back(p_v);
            voxel_map_[position]->new_points_++;
            voxel_map_[position]->layer_init_num_ = layer_init_num;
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
    for (const auto& p_v : input_points)
    {
        float loc_xyz[3];
        for (int j = 0; j < 3; j++)
        {
            loc_xyz[j] = static_cast<float>(p_v.point_w[j]) / voxel_size;
            if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0f; }
        }
        VOXEL_LOC position(static_cast<int64_t>(loc_xyz[0]), static_cast<int64_t>(loc_xyz[1]), static_cast<int64_t>(loc_xyz[2]));
        auto iter = voxel_map_.find(position);
        if (iter != voxel_map_.end())
        {
            voxel_map_[position]->UpdateOctoTree(p_v);
        }
        else
        {
            VoxelOctoTree* octo_tree = new VoxelOctoTree(max_layer, 0, layer_init_num[0], max_points_num, planer_threshold);
            voxel_map_[position] = octo_tree;
            voxel_map_[position]->layer_init_num_ = layer_init_num;
            voxel_map_[position]->quater_length_ = voxel_size / 4;
            voxel_map_[position]->voxel_center_[0] = (0.5 + position.x) * voxel_size;
            voxel_map_[position]->voxel_center_[1] = (0.5 + position.y) * voxel_size;
            voxel_map_[position]->voxel_center_[2] = (0.5 + position.z) * voxel_size;
            voxel_map_[position]->UpdateOctoTree(p_v);
        }
    }
}

void VoxelMapManager::BuildResidualListOMP(pointWithVarList& pv_list, PointToPlaneList& ptpl_list)
{
    const double voxel_size = config_setting_.max_voxel_size_;
    ptpl_list.clear();
    PointToPlaneList all_ptpl_list(pv_list.size());
    std::vector<bool> useful_ptpl(pv_list.size(), false);

    for (size_t i = 0; i < pv_list.size(); i++)
    {
        pointWithVar& pv = pv_list[i];
        float loc_xyz[3];
        for (int j = 0; j < 3; j++)
        {
            loc_xyz[j] = static_cast<float>(pv.point_w[j]) / static_cast<float>(voxel_size);
            if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0f; }
        }
        VOXEL_LOC position(static_cast<int64_t>(loc_xyz[0]), static_cast<int64_t>(loc_xyz[1]), static_cast<int64_t>(loc_xyz[2]));
        auto iter = voxel_map_.find(position);
        if (iter != voxel_map_.end())
        {
            VoxelOctoTree* current_octo = iter->second;
            PointToPlane single_ptpl;
            bool is_sucess = false;
            double prob = 0;
            build_single_residual(pv, current_octo, 0, is_sucess, prob, single_ptpl);
            if (!is_sucess)
            {
                VOXEL_LOC near_position = position;
                if (loc_xyz[0] > (current_octo->voxel_center_[0] + current_octo->quater_length_)) { near_position.x = near_position.x + 1; }
                else if (loc_xyz[0] < (current_octo->voxel_center_[0] - current_octo->quater_length_)) { near_position.x = near_position.x - 1; }
                if (loc_xyz[1] > (current_octo->voxel_center_[1] + current_octo->quater_length_)) { near_position.y = near_position.y + 1; }
                else if (loc_xyz[1] < (current_octo->voxel_center_[1] - current_octo->quater_length_)) { near_position.y = near_position.y - 1; }
                if (loc_xyz[2] > (current_octo->voxel_center_[2] + current_octo->quater_length_)) { near_position.z = near_position.z + 1; }
                else if (loc_xyz[2] < (current_octo->voxel_center_[2] - current_octo->quater_length_)) { near_position.z = near_position.z - 1; }
                auto iter_near = voxel_map_.find(near_position);
                if (iter_near != voxel_map_.end()) { build_single_residual(pv, iter_near->second, 0, is_sucess, prob, single_ptpl); }
            }
            if (is_sucess)
            {
                useful_ptpl[i] = true;
                all_ptpl_list[i] = single_ptpl;
            }
            else
            {
                useful_ptpl[i] = false;
            }
        }
    }
    for (size_t i = 0; i < useful_ptpl.size(); i++)
    {
        if (useful_ptpl[i]) { ptpl_list.push_back(all_ptpl_list[i]); }
    }
}

void VoxelMapManager::build_single_residual(pointWithVar& pv, const VoxelOctoTree* current_octo, const int current_layer, bool& is_sucess,
                                            double& prob, PointToPlane& single_ptpl)
{
    const int max_layer = config_setting_.max_layer_;
    const double sigma_num = config_setting_.sigma_num_;

    const double radius_k = 3.0;
    V3D p_w = pv.point_w;
    if (current_octo->plane_ptr_->is_plane_)
    {
        VoxelPlane& plane = *current_octo->plane_ptr_;
        float dis_to_plane = static_cast<float>(std::fabs(plane.normal_(0) * p_w(0) + plane.normal_(1) * p_w(1) + plane.normal_(2) * p_w(2) + plane.d_));
        float dis_to_center = static_cast<float>((plane.center_(0) - p_w(0)) * (plane.center_(0) - p_w(0)) +
                                                 (plane.center_(1) - p_w(1)) * (plane.center_(1) - p_w(1)) +
                                                 (plane.center_(2) - p_w(2)) * (plane.center_(2) - p_w(2)));
        float range_dis = std::sqrt(std::max(0.0f, dis_to_center - dis_to_plane * dis_to_plane));

        if (range_dis <= radius_k * plane.radius_)
        {
            Eigen::Matrix<double, 1, 6> J_nq;
            J_nq.block<1, 3>(0, 0) = p_w - plane.center_;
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
                    pv.normal = plane.normal_;
                    single_ptpl.body_cov_ = pv.body_var;
                    single_ptpl.point_b_ = pv.point_b;
                    single_ptpl.point_w_ = pv.point_w;
                    single_ptpl.plane_var_ = plane.plane_var_;
                    single_ptpl.normal_ = plane.normal_;
                    single_ptpl.center_ = plane.center_;
                    single_ptpl.d_ = plane.d_;
                    single_ptpl.layer_ = current_layer;
                    single_ptpl.dis_to_plane_ = plane.normal_(0) * p_w(0) + plane.normal_(1) * p_w(1) + plane.normal_(2) * p_w(2) + plane.d_;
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

} // namespace Feyman_lio
