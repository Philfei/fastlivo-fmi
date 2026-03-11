#include "voxel_octotree.h"

#include "voxel_map.h"

#include <Eigen/Eigenvalues>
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

} // namespace Feyman_lio
