#ifndef BASE_DATA_H_
#define BASE_DATA_H_

#include "core/common/data_types.h"

#include <mutex>
#include <deque>

namespace Feyman_lio {

class LidarImuData {
public:
    LidarImuData() = default;
    virtual ~LidarImuData() = default;

    virtual void start() = 0;
    virtual void stop() = 0;

    void addPointCloudData(const PointCloud& points, double ts);
    void addPointCloudData(const PointCloudPtr& points, double ts);
    void addImuData(const ImuData& imu);
    bool getSyncLidarImuData(SyncLidarImuData& sync_data);
    bool getSyncLidarImuData2(SyncLidarImuData& sync_data);

private:
    std::mutex data_mutex;
    std::deque<ImuData> imu_data;
    std::deque<double> pointcloud_ts;
    std::deque<PointCloudPtr> pointcloud_data;

    double last_imu_ts = -1;
    double last_lidar_ts = -1;
};
}


#endif
