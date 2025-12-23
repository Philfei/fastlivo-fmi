#ifndef DATA_TYPES_H_
#define DATA_TYPES_H_

#include "eigen_types.h"

#include <iostream>
#include <vector>
#include <deque>
#include <memory>

namespace Feyman_lio {

#define FEYMAN_LIO_MAKE_ALIGNED_OPERATOR_NEW \
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW \
        using _custom_allocator_type_trait = void;

struct Point;
using PointCloud = std::vector<Point, Eigen::aligned_allocator<Point>>;
using PointCloudPtr = std::shared_ptr<PointCloud>;

struct ImuData {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    V3D acc;
    V3D gyr;
    double ts;
    ImuData() {
        acc = V3D::Zero();
        gyr = V3D::Zero();
        ts = 0.0;
    }

    void reset() {
        acc = V3D::Zero();
        gyr = V3D::Zero();
        ts = 0.0;
    }
};

struct EIGEN_ALIGN16 Point {
    FEYMAN_LIO_MAKE_ALIGNED_OPERATOR_NEW

    union EIGEN_ALIGN16 {
        float data[4];
        struct {
            float x, y, z;
        };
    };
    union {
        float data_c[4];
        struct
        {
            float intensity;
            float time_offset;
        };
    };
};

struct SyncLidarImuData {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    PointCloudPtr pointcloud;
    std::deque<ImuData, Eigen::aligned_allocator<ImuData>> imu;
    double start_ts;
    double end_ts;

    void clear() {
        pointcloud.reset();
        imu.clear();
        start_ts = 0.0;
        end_ts = 0.0;
    }
};


}


#endif
