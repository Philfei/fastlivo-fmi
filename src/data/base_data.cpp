#include "data/base_data.h"

#include "tools/logger.h"

namespace Feyman_lio {

void LidarImuData::addPointCloudData(const PointCloud& points, double ts) {
    addPointCloudData(std::make_shared<PointCloud>(points), ts);
}

void LidarImuData::addPointCloudData(const PointCloudPtr& points, double ts) {
    if (!points || points->empty()) {
        return;
    }
    std::lock_guard<std::mutex> lock(data_mutex);
    pointcloud_data.emplace_back(points);
    pointcloud_ts.emplace_back(ts);

    if (ts <= last_lidar_ts) {
        logw("Lidar timestamp is not increasing: {} <= {}", ts, last_lidar_ts);
    }
    last_lidar_ts = ts;
}

void LidarImuData::addImuData(const ImuData& imu) {
    std::lock_guard<std::mutex> lock(data_mutex);
    imu_data.emplace_back(imu);

    if (imu.ts <= last_imu_ts) {
        logw("IMU timestamp is not increasing: {} <= {}", imu.ts, last_imu_ts);
    }
    last_imu_ts = imu.ts;
}

bool LidarImuData::getSyncLidarImuData(SyncLidarImuData& sync_data) {
    std::lock_guard<std::mutex> lock(data_mutex);
    if (imu_data.empty() || pointcloud_data.empty()) {
        return false;
    }
    sync_data.imu.clear();
    PointCloudPtr cloud = pointcloud_data.front();
    if (!cloud || cloud->empty()) {
        pointcloud_data.pop_front();
        pointcloud_ts.pop_front();
        return false;
    }

    double start_ts = pointcloud_ts.front();
    double end_ts = start_ts + cloud->back().time_offset / 1000.0;
    if (imu_data.back().ts < end_ts) {
        return false;
    }

    sync_data.pointcloud = pointcloud_data.front();
    sync_data.start_ts = start_ts;
    sync_data.end_ts = end_ts;
    auto imu_iter = imu_data.begin();
    while (imu_iter != imu_data.end() && imu_iter->ts <= end_ts) {
        sync_data.imu.emplace_back(*imu_iter);
        ++imu_iter;
    }
    imu_data.erase(imu_data.begin(), imu_iter);
    
    pointcloud_data.pop_front();
    pointcloud_ts.pop_front();

    if (sync_data.imu.empty()) {
        return false;
    }

    return true;
}

bool LidarImuData::getSyncLidarImuData2(SyncLidarImuData& sync_data) {
    std::lock_guard<std::mutex> lock(data_mutex);
    if (imu_data.empty() || pointcloud_data.empty()) {
        return false;
    }
    sync_data.imu.clear();
    PointCloudPtr cloud = pointcloud_data.front();
    if (!cloud || cloud->empty()) {
        pointcloud_data.pop_front();
        pointcloud_ts.pop_front();
        return false;
    }

    double start_ts = pointcloud_ts.front();
    double end_ts = start_ts + cloud->back().time_offset / 1000.0;
    if (imu_data.back().ts <= end_ts) {
        return false;
    }

    sync_data.pointcloud = pointcloud_data.front();
    sync_data.start_ts = start_ts;
    sync_data.end_ts = end_ts;
    auto imu_iter = imu_data.begin();
    while (imu_iter != imu_data.end() && imu_iter->ts <= end_ts) {
        sync_data.imu.emplace_back(*imu_iter);
        ++imu_iter;
    }
    sync_data.imu.emplace_back(*imu_iter);
    ++imu_iter;
    imu_data.erase(imu_data.begin(), imu_iter);
    
    pointcloud_data.pop_front();
    pointcloud_ts.pop_front();

    if (sync_data.imu.empty()) {
        return false;
    }

    return true;
}

}
