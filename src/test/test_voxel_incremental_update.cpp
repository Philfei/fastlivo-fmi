#include "core/voxel_octotree.h"

#include <Eigen/Eigenvalues>
#include <cmath>
#include <iostream>
#include <vector>

using namespace Feyman_lio;

namespace {

pointWithVar makePoint(double x, double y, double z)
{
    pointWithVar pv;
    pv.point_world << x, y, z;
    pv.var = M3D::Identity() * 1e-4;
    return pv;
}

double normalAlignment(const V3D& a, const V3D& b)
{
    if (a.norm() == 0.0 || b.norm() == 0.0) { return 0.0; }
    return std::abs(a.normalized().dot(b.normalized()));
}

bool approxEqual(double lhs, double rhs, double tol)
{
    return std::abs(lhs - rhs) <= tol;
}

VoxelPlane buildBatchPlane(const pointWithVarList& points, float planer_threshold)
{
    VoxelPlane plane;
    plane.points_size_ = static_cast<int>(points.size());
    plane.radius_ = 0.0f;

    for (const auto& pv : points)
    {
        plane.covariance_ += pv.point_world * pv.point_world.transpose();
        plane.center_ += pv.point_world;
    }

    plane.center_ /= static_cast<double>(plane.points_size_);
    plane.covariance_ = plane.covariance_ / static_cast<double>(plane.points_size_)
        - plane.center_ * plane.center_.transpose();

    Eigen::EigenSolver<M3D> es(plane.covariance_);
    Eigen::Matrix3cd evecs = es.eigenvectors();
    Eigen::Vector3cd evals = es.eigenvalues();
    const Eigen::Vector3d evals_real = evals.real();
    Eigen::Matrix3d::Index evals_min, evals_max;
    evals_real.rowwise().sum().minCoeff(&evals_min);
    evals_real.rowwise().sum().maxCoeff(&evals_max);
    const int evals_mid = 3 - static_cast<int>(evals_min) - static_cast<int>(evals_max);

    plane.normal_ << evecs.real()(0, evals_min), evecs.real()(1, evals_min), evecs.real()(2, evals_min);
    plane.y_normal_ << evecs.real()(0, evals_mid), evecs.real()(1, evals_mid), evecs.real()(2, evals_mid);
    plane.x_normal_ << evecs.real()(0, evals_max), evecs.real()(1, evals_max), evecs.real()(2, evals_max);
    plane.min_eigen_value_ = static_cast<float>(evals_real(evals_min));
    plane.mid_eigen_value_ = static_cast<float>(evals_real(evals_mid));
    plane.max_eigen_value_ = static_cast<float>(evals_real(evals_max));
    plane.radius_ = static_cast<float>(std::sqrt(std::max(0.0, evals_real(evals_max))));
    plane.d_ = static_cast<float>(-(plane.normal_(0) * plane.center_(0) + plane.normal_(1) * plane.center_(1) + plane.normal_(2) * plane.center_(2)));

    if (evals_real(evals_min) >= planer_threshold) { return plane; }

    plane.is_plane_ = true;
    M3D J_Q;
    J_Q << 1.0 / plane.points_size_, 0, 0,
        0, 1.0 / plane.points_size_, 0,
        0, 0, 1.0 / plane.points_size_;

    for (const auto& pv : points)
    {
        Eigen::Matrix<double, 6, 3> J;
        M3D F;
        for (int m = 0; m < 3; m++)
        {
            if (m == static_cast<int>(evals_min))
            {
                F.row(m).setZero();
                continue;
            }

            const double denom = static_cast<double>(plane.points_size_) * (evals_real[evals_min] - evals_real[m]);
            Eigen::Matrix<double, 1, 3> F_m = (pv.point_world - plane.center_).transpose() / denom
                * (evecs.real().col(m) * evecs.real().col(evals_min).transpose()
                 + evecs.real().col(evals_min) * evecs.real().col(m).transpose());
            F.row(m) = F_m;
        }
        J.block<3, 3>(0, 0) = evecs.real() * F;
        J.block<3, 3>(3, 0) = J_Q;
        plane.plane_var_ += J * pv.var * J.transpose();
    }

    return plane;
}

void alignPlaneSign(const VoxelPlane& reference, VoxelPlane& candidate)
{
    if (reference.normal_.dot(candidate.normal_) >= 0.0) { return; }

    candidate.normal_ *= -1.0;
    candidate.y_normal_ *= -1.0;
    candidate.x_normal_ *= -1.0;
    candidate.d_ *= -1.0f;

    M6D sign_matrix = M6D::Identity();
    sign_matrix.block<3, 3>(0, 0) = -M3D::Identity();
    candidate.plane_var_ = sign_matrix * candidate.plane_var_ * sign_matrix;
}

void printPlane(const char* label, const VoxelPlane& plane)
{
    std::cout << label
              << " is_plane=" << plane.is_plane_
              << " points_size=" << plane.points_size_
              << " center=" << plane.center_.transpose()
              << " normal=" << plane.normal_.transpose()
              << " min_eval=" << plane.min_eigen_value_
              << std::endl;
}

} // namespace

int main()
{
    const std::vector<pointWithVar> seed_points = {
        makePoint(0.0, 0.0, 0.0),
        makePoint(1.0, 0.0, 0.0),
        makePoint(0.0, 1.0, 0.0),
        makePoint(1.0, 1.0, 0.0),
        makePoint(0.25, 0.75, 0.0),
    };
    const std::vector<pointWithVar> repeated_points = {
        makePoint(2.0, 2.0, 0.0),
        makePoint(2.0, 2.0, 0.0),
        makePoint(2.0, 2.0, 0.0),
        makePoint(2.0, 2.0, 0.0),
        makePoint(2.0, 2.0, 0.0),
        makePoint(2.0, 2.0, 0.0),
    };

    pointWithVarList all_points;
    all_points.reserve(seed_points.size() + repeated_points.size());
    all_points.insert(all_points.end(), seed_points.begin(), seed_points.end());
    all_points.insert(all_points.end(), repeated_points.begin(), repeated_points.end());
    VoxelPlane expected_plane = buildBatchPlane(all_points, 1e-3f);
    if (!expected_plane.is_plane_)
    {
        std::cerr << "Batch PCA baseline did not initialize as a plane." << std::endl;
        return 1;
    }

    VoxelOctoTree incremental_tree(0, 0, 4, 100, 1e-3f);
    for (const auto& pv : seed_points) { incremental_tree.UpdateOctoTree(pv); }

    if (!incremental_tree.plane_ptr_->is_plane_)
    {
        std::cerr << "Incremental tree did not initialize as a plane." << std::endl;
        return 1;
    }

    pointWithVarList().swap(incremental_tree.temp_points_);

    for (const auto& pv : repeated_points) { incremental_tree.UpdateOctoTree(pv); }

    VoxelPlane incremental_plane = *incremental_tree.plane_ptr_;
    alignPlaneSign(expected_plane, incremental_plane);

    printPlane("batch", expected_plane);
    printPlane("incremental", incremental_plane);

    const double center_diff = (expected_plane.center_ - incremental_plane.center_).norm();
    const double normal_align = normalAlignment(expected_plane.normal_, incremental_plane.normal_);
    const double plane_var_diff = (expected_plane.plane_var_ - incremental_plane.plane_var_).norm();

    if (!incremental_plane.is_plane_)
    {
        std::cerr << "Incremental tree did not remain a plane." << std::endl;
        return 1;
    }
    if (incremental_plane.points_size_ != expected_plane.points_size_)
    {
        std::cerr << "Point count mismatch after incremental update: expected "
                  << expected_plane.points_size_ << " got "
                  << incremental_plane.points_size_ << std::endl;
        return 1;
    }
    if (center_diff > 1e-9)
    {
        std::cerr << "Center mismatch after incremental update: " << center_diff << std::endl;
        return 1;
    }
    else {
        std::cout << "Center diff: " << center_diff << std::endl;
    }
    if (normal_align < 0.9999999)
    {
        std::cerr << "Normal mismatch after incremental update: alignment=" << normal_align << std::endl;
        return 1;
    }
    else {
        std::cout << "Normal alignment: " << normal_align << std::endl;
    }
    if (!approxEqual(expected_plane.min_eigen_value_, incremental_plane.min_eigen_value_, 1e-12))
    {
        std::cerr << "Min eigenvalue mismatch after incremental update." << std::endl;
        return 1;
    }
    if (plane_var_diff > 1e-9)
    {
        std::cerr << "Plane covariance mismatch after incremental update: " << plane_var_diff << std::endl;
        return 1;
    }
    else {
        std::cout << "Plane covariance diff: " << plane_var_diff << std::endl;
    }

    return 0;
}
