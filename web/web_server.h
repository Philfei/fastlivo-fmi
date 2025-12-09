#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "core/common/data_types.h"
#include "core/common/eigen_types.h"

namespace Feyman_lio {

class WebServer {
public:
    WebServer(int port = 8080, const std::string& static_dir = "../web");
    ~WebServer();

    void start();
    void stop();
    
    // Update raw point cloud data for visualization
    void updatePointCloud(const PointCloudPtr& pointcloud, 
                          const std::vector<ImuData, Eigen::aligned_allocator<ImuData>>& imu_data,
                          double start_ts, double end_ts);
                         
    // Update processed point cloud and trajectory for visualization
    void updateProcessedData(const PointCloudPtr& feats_down_world,
                             const V3D& current_position,
                             const std::vector<ImuData, Eigen::aligned_allocator<ImuData>>& imu_data,
                             double start_ts, double end_ts);
    
    // Control LIO process
    void setLioProcessState(bool should_run);
    bool getLioProcessState() const;
    void clearTrajectory();
    
    bool isRunning() const { return running_; }

private:
    void serverLoop();
    void handleRequest(int client_sock);
    std::string readFile(const std::string& filepath);
    std::string generatePointCloudJson();
    std::string generateProcessedDataJson();
    std::string generateStatusJson();
    std::string getContentType(const std::string& filepath);
    
    int port_;
    std::string static_dir_;
    std::atomic<bool> running_;
    std::thread server_thread_;
    int server_sock_;
    
    // Thread-safe data storage
    std::mutex data_mutex_;
    PointCloudPtr current_pointcloud_;
    std::vector<ImuData, Eigen::aligned_allocator<ImuData>> current_imu_data_;
    double current_start_ts_;
    double current_end_ts_;
    uint64_t frame_counter_;
    
    // Processed data storage
    PointCloudPtr current_feats_down_world_;
    std::vector<V3D, Eigen::aligned_allocator<V3D>> trajectory_points_;
    V3D current_position_;
    static constexpr size_t MAX_TRAJECTORY_POINTS = 1000;
    
    // LIO process control
    std::atomic<bool> lio_process_enabled_;
    double last_update_time_;
};

} // namespace Feyman_lio

#endif // WEB_SERVER_H
