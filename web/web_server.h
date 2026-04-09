#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>

#include "core/common/data_types.h"

class WebServer {
public:
    WebServer(int port = 8080, const std::string& static_dir = "./web");
    ~WebServer();

    void start();
    void stop();

    void updateProcessedData(const Feyman_lio::PointCloudPtr& feats_down_world,
                             const Feyman_lio::PointCloudPtr& feats_down_world_downsampled,
                             const Feyman_lio::V3D& current_position,
                             const Feyman_lio::M3D& current_orientation,
                             const Feyman_lio::M3D& extR, const Feyman_lio::V3D& extT,
                             double start_ts, double end_ts);
    void updateProcessingTime(double cur_time_consu, double cur_time_icp, double cur_time_map_inre);
    void updateSystemResources(double cpu_usage_percent, size_t memory_used_bytes, size_t memory_total_bytes,
                               double max_cpu_usage_percent, size_t max_memory_used_bytes);

    void setLioProcessState(bool should_run);
    bool getLioProcessState() const;
    void setPlaybackControlEnabled(bool enabled);
    bool isPlaybackControlEnabled() const;
    void setPlaybackPaused(bool paused);
    bool isPlaybackPaused() const;
    bool togglePlaybackPaused();
    bool requestPlaybackStep();
    bool hasPlaybackStepRequest() const;
    bool consumePlaybackStepRequest();
    void clearTrajectory();

    void updateGnssStatus(double timestamp, int satellites, float hrms, float vrms, float hdop, float vdop,
                          int pos_type, int pos_sol_status, bool is_valid, bool is_fixed);

    bool isRunning() const { return running_; }

private:
    void serverLoop();
    void handleClientConnection(int client_sock);
    bool handleRequest(int client_sock);
    std::string readFile(const std::string& filepath);
    std::string generateProcessedDataJson();
    std::string generateStatusJson();
    std::string generateSystemResourcesJson();
    std::string getContentType(const std::string& filepath);

    int port_;
    std::string static_dir_;
    std::atomic<bool> running_;
    std::thread server_thread_;
    int server_sock_;

    std::mutex processed_data_mutex_;
    double current_start_ts_;
    double current_end_ts_;
    uint64_t frame_counter_;

    Feyman_lio::PointCloudPtr current_feats_down_world_;
    Feyman_lio::PointCloudPtr current_feats_down_world_downsampled_;
    std::vector<Feyman_lio::V3D> trajectory_points_;
    Feyman_lio::V3D current_position_;
    Feyman_lio::M3D current_orientation_;

    std::atomic<bool> lio_process_enabled_;
    std::atomic<bool> playback_control_enabled_{false};
    std::atomic<bool> playback_paused_{false};
    std::atomic<bool> playback_step_requested_{false};
    double last_update_time_;
    std::mutex system_resource_mutex_;
    double cpu_usage_percent_ = -1.0;
    size_t memory_used_bytes_ = 0;
    size_t memory_total_bytes_ = 0;
    double max_cpu_usage_percent_ = -1.0;
    size_t max_memory_used_bytes_ = 0;

    double session_start_time_;
    double cumulative_trajectory_distance_;

    double cur_time_consu_ = 0.0;
    double cur_time_icp_ = 0.0;
    double cur_time_map_inre_ = 0.0;

    double last_gnss_timestamp_ = 0.0;
    int gnss_satellites_ = 0;
    float gnss_hrms_ = 0.0f;
    float gnss_vrms_ = 0.0f;
    float gnss_hdop_ = 0.0f;
    float gnss_vdop_ = 0.0f;
    int gnss_pos_type_ = 0;
    int gnss_pos_sol_status_ = 0;
    bool gnss_is_valid_ = false;
    bool gnss_is_fixed_ = false;
    double gnss_last_update_time_ = 0.0;

};

#endif  // WEB_SERVER_H
