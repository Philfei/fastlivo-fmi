#include "voxel_octotree.h"

#include "voxel_map.h"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>

namespace Feyman_lio {

namespace {
int voxel_plane_id = 0;
} // namespace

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

void VoxelOctoTree::resetPlaneStats()
{
    point_cluster_stats_.reset();
}

void VoxelOctoTree::accumulatePointToPlaneStats(const pointWithVar& pv)
{
    const V3D& point = pv.point_w;
    const M3D& cov = pv.var;
    const M3D point_outer = point * point.transpose();

    point_cluster_stats_.point_count_++;
    point_cluster_stats_.sigma_p_ += point;
    point_cluster_stats_.sigma_p_pt_ += point_outer;
    // X
    point_cluster_stats_.sigma_cov11_ppt_ += cov(0, 0) * point_outer;
    point_cluster_stats_.sigma_cov12_ppt_ += cov(0, 1) * point_outer;
    point_cluster_stats_.sigma_cov13_ppt_ += cov(0, 2) * point_outer;
    point_cluster_stats_.sigma_cov22_ppt_ += cov(1, 1) * point_outer;
    point_cluster_stats_.sigma_cov23_ppt_ += cov(1, 2) * point_outer;
    point_cluster_stats_.sigma_cov33_ppt_ += cov(2, 2) * point_outer;
    // Y
    point_cluster_stats_.sigma_cov_e1_pt_ += cov.col(0) * point.transpose();
    point_cluster_stats_.sigma_cov_e2_pt_ += cov.col(1) * point.transpose();
    point_cluster_stats_.sigma_cov_e3_pt_ += cov.col(2) * point.transpose();
    // Z
    point_cluster_stats_.sigma_cov_ += cov;
}

void VoxelOctoTree::accumulatePointsToPlaneStats(const pointWithVarList& points)
{
    for (const auto& pv : points) { accumulatePointToPlaneStats(pv); }
}

void VoxelOctoTree::calculatePlaneVar(VoxelPlane* plane, const M3D& eigen_vectors, const Eigen::Vector3d& evals_real, int evals_min) const
{
    plane->plane_var_.setZero();
    if (point_cluster_stats_.point_count_ == 0) { return; }

    std::array<M3D, 3> F;
    for (auto& item : F) { item.setZero(); }

    for (int m = 0; m < 3; m++)
    {
        if (m == evals_min) { continue; }
        const double denom = static_cast<double>(plane->points_size_) * (evals_real[evals_min] - evals_real[m]);
        F[m] = (eigen_vectors.col(m) * eigen_vectors.col(evals_min).transpose()
              + eigen_vectors.col(evals_min) * eigen_vectors.col(m).transpose()) / denom;
    }

    const V3D e1(1.0, 0.0, 0.0);
    const V3D e2(0.0, 1.0, 0.0);
    const V3D e3(0.0, 0.0, 1.0);
    const V3D center = plane->center_;

    for (int m = 0; m < 3; m++)
    {
        if (m == evals_min) { continue; }
        for (int n = m; n < 3; n++)
        {
            if (n == evals_min) { continue; }
            const M3D& Fm = F[m];
            const M3D& Fn = F[n];
            const M3D FmT = Fm.transpose();
            const M3D FnT = Fn.transpose();
            const double sigma_pt_Fm_cov_Fnt_p =
                (point_cluster_stats_.sigma_cov11_ppt_ * Fm * e1 * e1.transpose() * FnT).trace()
                + (point_cluster_stats_.sigma_cov12_ppt_ * Fm * e1 * e2.transpose() * FnT).trace()
                + (point_cluster_stats_.sigma_cov13_ppt_ * Fm * e1 * e3.transpose() * FnT).trace()
                + (point_cluster_stats_.sigma_cov12_ppt_ * Fm * e2 * e1.transpose() * FnT).trace()
                + (point_cluster_stats_.sigma_cov22_ppt_ * Fm * e2 * e2.transpose() * FnT).trace()
                + (point_cluster_stats_.sigma_cov23_ppt_ * Fm * e2 * e3.transpose() * FnT).trace()
                + (point_cluster_stats_.sigma_cov13_ppt_ * Fm * e3 * e1.transpose() * FnT).trace()
                + (point_cluster_stats_.sigma_cov23_ppt_ * Fm * e3 * e2.transpose() * FnT).trace()
                + (point_cluster_stats_.sigma_cov33_ppt_ * Fm * e3 * e3.transpose() * FnT).trace();

            const double e1t_Fnt_q = e1.transpose() * FnT * center;
            const double e2t_Fnt_q = e2.transpose() * FnT * center;
            const double e3t_Fnt_q = e3.transpose() * FnT * center;
            const double e1t_Fmt_q = e1.transpose() * FmT * center;
            const double e2t_Fmt_q = e2.transpose() * FmT * center;
            const double e3t_Fmt_q = e3.transpose() * FmT * center;

            const double sigma_pt_Fm_cov_Fnt_q =
                e1t_Fnt_q * (point_cluster_stats_.sigma_cov_e1_pt_ * Fm).trace()
                + e2t_Fnt_q * (point_cluster_stats_.sigma_cov_e2_pt_ * Fm).trace()
                + e3t_Fnt_q * (point_cluster_stats_.sigma_cov_e3_pt_ * Fm).trace();

            const double sigma_qt_Fm_cov_Fnt_p =
                e1t_Fmt_q * (point_cluster_stats_.sigma_cov_e1_pt_ * Fn).trace()
                + e2t_Fmt_q * (point_cluster_stats_.sigma_cov_e2_pt_ * Fn).trace()
                + e3t_Fmt_q * (point_cluster_stats_.sigma_cov_e3_pt_ * Fn).trace();

            const double sigma_qt_Fm_cov_Fnt_q = center.transpose() * Fm * point_cluster_stats_.sigma_cov_ * Fn * center;

            plane->plane_var_(m, n) = sigma_pt_Fm_cov_Fnt_p - sigma_pt_Fm_cov_Fnt_q - sigma_qt_Fm_cov_Fnt_p + sigma_qt_Fm_cov_Fnt_q;
        }
    }

    for (int m = 0; m < 3; m++)
    {
        for (int n = m + 1; n < 3; n++) { plane->plane_var_(n, m) = plane->plane_var_(m, n); }
    }

    plane->plane_var_.block<3, 3>(0, 0) = eigen_vectors * plane->plane_var_.block<3, 3>(0, 0).eval() * eigen_vectors.transpose();

    for (int i = 0; i < 3; i++)
    {
        if (i == evals_min) { continue; }
        const M3D& Fk = F[i];
        V3D pt_Fk_cov;
        pt_Fk_cov(0) = (point_cluster_stats_.sigma_cov_e1_pt_ * Fk).trace();
        pt_Fk_cov(1) = (point_cluster_stats_.sigma_cov_e2_pt_ * Fk).trace();
        pt_Fk_cov(2) = (point_cluster_stats_.sigma_cov_e3_pt_ * Fk).trace();
        const V3D qt_Fk_cov = (center.transpose() * Fk * point_cluster_stats_.sigma_cov_).transpose();
        plane->plane_var_.block<1, 3>(i, 3) = (pt_Fk_cov - qt_Fk_cov).transpose();
    }

    plane->plane_var_.block<3, 3>(0, 3) = eigen_vectors * plane->plane_var_.block<3, 3>(0, 3).eval()
        / static_cast<double>(point_cluster_stats_.point_count_);
    plane->plane_var_.block<3, 3>(3, 0) = plane->plane_var_.block<3, 3>(0, 3).transpose();
    plane->plane_var_.block<3, 3>(3, 3) = point_cluster_stats_.sigma_cov_
        / (static_cast<double>(point_cluster_stats_.point_count_) * static_cast<double>(point_cluster_stats_.point_count_));
}

bool VoxelOctoTree::updatePlaneFromStats(VoxelPlane* plane)
{
    plane->plane_var_.setZero();
    plane->covariance_.setZero();
    plane->center_.setZero();
    plane->normal_.setZero();
    plane->x_normal_.setZero();
    plane->y_normal_.setZero();
    plane->radius_ = 0.0f;
    plane->points_size_ = static_cast<int>(point_cluster_stats_.point_count_);

    if (plane->points_size_ == 0)
    {
        plane->is_plane_ = false;
        plane->is_update_ = true;
        return false;
    }

    plane->center_ = point_cluster_stats_.sigma_p_ / static_cast<double>(plane->points_size_);
    plane->covariance_ = point_cluster_stats_.sigma_p_pt_ / static_cast<double>(plane->points_size_)
                        - plane->center_ * plane->center_.transpose();

    Eigen::EigenSolver<M3D> es(plane->covariance_);
    Eigen::Matrix3cd evecs = es.eigenvectors();
    Eigen::Vector3cd evals = es.eigenvalues();
    const Eigen::Vector3d evals_real = evals.real();
    Eigen::Matrix3d::Index evals_min, evals_max;
    evals_real.rowwise().sum().minCoeff(&evals_min);
    evals_real.rowwise().sum().maxCoeff(&evals_max);
    const int evals_mid = 3 - static_cast<int>(evals_min) - static_cast<int>(evals_max);
    const M3D eigen_vectors = evecs.real();

    plane->normal_ << eigen_vectors(0, evals_min), eigen_vectors(1, evals_min), eigen_vectors(2, evals_min);
    plane->y_normal_ << eigen_vectors(0, evals_mid), eigen_vectors(1, evals_mid), eigen_vectors(2, evals_mid);
    plane->x_normal_ << eigen_vectors(0, evals_max), eigen_vectors(1, evals_max), eigen_vectors(2, evals_max);
    plane->min_eigen_value_ = static_cast<float>(evals_real(evals_min));
    plane->mid_eigen_value_ = static_cast<float>(evals_real(evals_mid));
    plane->max_eigen_value_ = static_cast<float>(evals_real(evals_max));
    plane->radius_ = static_cast<float>(std::sqrt(std::max(0.0, evals_real(evals_max))));
    plane->d_ = static_cast<float>(-(plane->normal_(0) * plane->center_(0) + plane->normal_(1) * plane->center_(1) + plane->normal_(2) * plane->center_(2)));

    if (evals_real(evals_min) < planer_threshold_)
    {
        calculatePlaneVar(plane, eigen_vectors, evals_real, static_cast<int>(evals_min));
        plane->is_plane_ = true;
        plane->is_update_ = true;
        if (!plane->is_init_)
        {
            plane->id_ = voxel_plane_id;
            voxel_plane_id++;
            plane->is_init_ = true;
        }
        VoxelMapManager::plane_num_++;
        return true;
    }

    plane->is_plane_ = false;
    plane->is_update_ = true;
    if (!plane->is_init_)
    {
        plane->id_ = voxel_plane_id;
        voxel_plane_id++;
        plane->is_init_ = true;
    }
    return false;
}

void VoxelOctoTree::init_plane(const pointWithVarList& points, VoxelPlane* plane)
{
    resetPlaneStats();
    accumulatePointsToPlaneStats(points);
    updatePlaneFromStats(plane);
}

void VoxelOctoTree::init_octo_tree()
{
    if (temp_points_.size() > static_cast<size_t>(points_size_threshold_))
    {
        init_plane(temp_points_, plane_ptr_);
        if (plane_ptr_->is_plane_)
        {
            octo_state_ = 0;
        }
        else
        {
            octo_state_ = 1;
            cut_octo_tree();
        }
        init_octo_ = true;
        new_points_ = 0;
        pointWithVarList().swap(temp_points_);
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
                leaves_[i]->init_octo_tree();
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
                accumulatePointToPlaneStats(pv);
                if (new_points_ > update_size_threshold_)
                {
                    updatePlaneFromStats(plane_ptr_);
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
                new_points_++;
                accumulatePointToPlaneStats(pv);
                if (new_points_ > update_size_threshold_)
                {
                    updatePlaneFromStats(plane_ptr_);
                    new_points_ = 0;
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


} // namespace Feyman_lio
