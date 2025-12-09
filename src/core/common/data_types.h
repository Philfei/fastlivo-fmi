#ifndef DATA_TYPES_H_
#define DATA_TYPES_H_

#include "eigen_types.h"

#include <iostream>
#include <vector>
#include <deque>
#include <memory>

namespace Feyman_lio {

struct Point;
using PointCloud = std::vector<Point>;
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

struct Point {
    float pos[3] = {0.f, 0.f, 0.f};
    float intensity = 0.f;
    uint8_t ring = 0;
    float time_offset = 0.f;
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
