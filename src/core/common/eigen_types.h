#ifndef EIGEN_TYPES_H_
#define EIGEN_TYPES_H_

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace Feyman_lio {

#define VEC_FROM_ARRAY(v) v[0], v[1], v[2]
#define MAT_FROM_ARRAY(v) v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]

#define MD(a, b) Eigen::Matrix<double, (a), (b)>
#define VD(a) Eigen::Matrix<double, (a), 1>
#define MF(a, b) Eigen::Matrix<float, (a), (b)>
#define VF(a) Eigen::Matrix<float, (a), 1>

using V2D = Eigen::Vector2d;
using V2F = Eigen::Vector2f;
using V3D = Eigen::Vector3d;
using V3F = Eigen::Vector3f;
using V6D = Eigen::Vector<double, 6>;
using V6F = Eigen::Vector<float, 6>;
using M2D = Eigen::Matrix2d;
using M2F = Eigen::Matrix2f;
using M3D = Eigen::Matrix3d;
using M3F = Eigen::Matrix3f;
using M6D = Eigen::Matrix<double, 6, 6>;
using M6F = Eigen::Matrix<float, 6, 6>;
using Quaterniond = Eigen::Quaterniond;
using Quaternionf = Eigen::Quaternionf;
using V3FMap = Eigen::Map<V3F>;
using V3FMapConst = const Eigen::Map<const V3F>;
}



#endif