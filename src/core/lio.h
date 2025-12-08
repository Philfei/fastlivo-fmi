#ifndef LIO_H_
#define LIO_H_

#include "imu.h"
#include "voxel_map.h"

#include <fstream>

namespace Feyman_lio {

class Odom {
public:
    Odom() {};
    Odom(const LioConfig& config);
    ~Odom();

    void update(SyncLidarImuData& data);

    void voxelgridDownsample(const PointCloudPtr& input_cloud, PointCloudPtr &trans_cloud, double filter_size);

private:
    void processImu();

    void stateEstimationAndMapping();

    void handleLIO();

    void gravityAlignment();

    void transformLidar(const M3D rot, const V3D t, const PointCloudPtr &input_cloud, PointCloudPtr &trans_cloud);
   
};


}

#endif
