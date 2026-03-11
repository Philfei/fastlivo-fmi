#ifndef LIO_TYPES_H_
#define LIO_TYPES_H_

#include "data_types.h"

#include <unordered_map>

namespace Feyman_lio {

// for voxelgrid downsample
struct Accum {
    float sx, sy, sz;
    uint32_t n;
};

// store imu state, for pointcloud undistortion
struct Pose6D {
    /*** the preintegrated Lidar states at the time of IMU measurements in a frame ***/
    double offset_time; // the offset time of IMU measurement w.r.t the first lidar point
    double acc[3];      // the preintegrated total acceleration (global frame) at the Lidar origin
    double gyr[3];      // the unbiased angular velocity (body frame) at the Lidar origin
    double vel[3];      // the preintegrated velocity (global frame) at the Lidar origin
    double pos[3];      // the preintegrated position (global frame) at the Lidar origin
    double rot[9];      // the preintegrated rotation (global frame) at the Lidar origin

    template <typename T>
    static Pose6D set_pose6d(const double t, const Eigen::Matrix<T, 3, 1> &a, 
                             const Eigen::Matrix<T, 3, 1> &g, const Eigen::Matrix<T, 3, 1> &v, 
                             const Eigen::Matrix<T, 3, 1> &p, const Eigen::Matrix<T, 3, 3> &R)    
    {
        Pose6D rot_kp;
        rot_kp.offset_time = t;
        for (int i = 0; i < 3; i++)
        {
            rot_kp.acc[i] = a(i);
            rot_kp.gyr[i] = g(i);
            rot_kp.vel[i] = v(i);
            rot_kp.pos[i] = p(i);
            for (int j = 0; j < 3; j++)
            rot_kp.rot[i * 3 + j] = R(i, j);
        }
        return std::move(rot_kp);
    }
};

// store imu state, for pointcloud undistortion
struct Pose6DWithIntegral {
    /*** the preintegrated Lidar states at the time of IMU measurements in a frame ***/
    double offset_time; // the offset time of IMU measurement w.r.t the first lidar point
    double acc[3];      // the preintegrated total acceleration (global frame) at the Lidar origin
    double gyr[3];      // the unbiased angular velocity (body frame) at the Lidar origin
    double vel[3];      // the preintegrated velocity (global frame) at the Lidar origin
    double pos[3];      // the preintegrated position (global frame) at the Lidar origin
    double rot[9];      // the preintegrated rotation (global frame) at the Lidar origin
    double dtheta0[3];
    double dvel0[3];

    template <typename T>
    static Pose6DWithIntegral set_pose6d(const double t, const Eigen::Matrix<T, 3, 1> &a, 
                             const Eigen::Matrix<T, 3, 1> &g, const Eigen::Matrix<T, 3, 1> &drot,
                             const Eigen::Matrix<T, 3, 1> &dvel, const Eigen::Matrix<T, 3, 1> &v,
                             const Eigen::Matrix<T, 3, 1> &p, const Eigen::Matrix<T, 3, 3> &R)    
    {
        Pose6DWithIntegral rot_kp;
        rot_kp.offset_time = t;
        for (int i = 0; i < 3; i++)
        {
            rot_kp.acc[i] = a(i);
            rot_kp.gyr[i] = g(i);
            rot_kp.dtheta0[i] = drot(i);
            rot_kp.dvel0[i] = dvel(i);
            rot_kp.vel[i] = v(i);
            rot_kp.pos[i] = p(i);
            for (int j = 0; j < 3; j++)
            rot_kp.rot[i * 3 + j] = R(i, j);
        }
        return std::move(rot_kp);
    }
};


struct pointWithVar
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    V3D point_b;     // point in the lidar body frame
    V3D point_i;     // point in the imu body frame
    V3D point_w;     // point in the world frame
    M3D var_nostate; // the var removed the state covarience
    M3D body_var;
    M3D var;
    M3D point_crossmat;
    V3D normal;

    pointWithVar() = default;
};

struct PointToPlane
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    V3D point_b_;
    V3D point_w_;
    V3D normal_;
    V3D center_;
    M6D plane_var_;
    M3D body_cov_;
    int layer_;
    double d_;
    double eigen_value_;
    bool is_valid_;
    float dis_to_plane_;
};

struct VoxelPlane
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    V3D center_;
    V3D normal_;
    V3D y_normal_;
    V3D x_normal_;
    M3D covariance_;
    M6D plane_var_;
    float radius_ = 0;
    float min_eigen_value_ = 1;
    float mid_eigen_value_ = 1;
    float max_eigen_value_ = 1;
    float d_ = 0;
    int points_size_ = 0;
    bool is_plane_ = false;
    bool is_init_ = false;
    int id_ = 0;
    bool is_update_ = false;
    VoxelPlane()
    {
        plane_var_ = M6D::Zero();
        covariance_ = M3D::Zero();
        center_ = V3D::Zero();
        normal_ = V3D::Zero();
    }
};

struct PointClusterStats
{
    // 平面内点云统计信息
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    size_t point_count_{0};
    // 点云世界坐标和
    V3D sigma_p_{V3D::Zero()};
    // 点云世界坐标点积和，A = sum(p_i * p_i^T)
    M3D sigma_p_pt_{M3D::Zero()};
    // 以下 X、Y、Z 用来计算平面参数（法向量、中心）的协方差，是累积计算量
    // 论文 C3p-voxelmap 公式（17）X_jk，共 9 个 X，为对称矩阵, X_jk = X_kj，因此只需保存 6 个
    M3D sigma_cov11_ppt_{M3D::Zero()};
    M3D sigma_cov12_ppt_{M3D::Zero()};
    M3D sigma_cov13_ppt_{M3D::Zero()};
    M3D sigma_cov22_ppt_{M3D::Zero()};
    M3D sigma_cov23_ppt_{M3D::Zero()};
    M3D sigma_cov33_ppt_{M3D::Zero()};
    // 论文 C3p-voxelmap 公式（18）Y_j，共 3 个 Y
    M3D sigma_cov_e1_pt_{M3D::Zero()};
    M3D sigma_cov_e2_pt_{M3D::Zero()};
    M3D sigma_cov_e3_pt_{M3D::Zero()};
    // 论文 C3p-voxelmap 公式（19）Z, Z = sum(cov)
    M3D sigma_cov_{M3D::Zero()};

    void reset()
    {
        point_count_ = 0;
        sigma_p_.setZero();
        sigma_p_pt_.setZero();
        sigma_cov11_ppt_.setZero();
        sigma_cov12_ppt_.setZero();
        sigma_cov13_ppt_.setZero();
        sigma_cov22_ppt_.setZero();
        sigma_cov23_ppt_.setZero();
        sigma_cov33_ppt_.setZero();
        sigma_cov_e1_pt_.setZero();
        sigma_cov_e2_pt_.setZero();
        sigma_cov_e3_pt_.setZero();
        sigma_cov_.setZero();
    }
};

typedef std::vector<pointWithVar, Eigen::aligned_allocator<pointWithVar>> pointWithVarList;
typedef std::vector<PointToPlane, Eigen::aligned_allocator<PointToPlane>> PointToPlaneList;
typedef std::vector<VoxelPlane, Eigen::aligned_allocator<VoxelPlane>> VoxelPlaneList;


} // namespace Feyman_lio


#endif
