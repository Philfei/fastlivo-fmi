#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <atomic>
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

    void setLioProcessState(bool should_run);
    bool getLioProcessState() const;
    void clearTrajectory();

    void updateBackendGraphData(const std::vector<Eigen::Isometry3d>& vertices,
                                const std::vector<std::pair<int, int>>& odometry_edges,
                                const std::vector<std::pair<int, Feyman_lio::V3D>>& gnss_edges,
                                const std::vector<std::pair<int, int>>& loop_closure_edges);
    void updateBackendGraphStats(int num_vertices, int num_odometry_edges, int num_gnss_edges,
                                 int num_loop_closure_edges, double last_chi2, int last_iterations);

    void updateGnssStatus(double timestamp, int satellites, float hrms, float vrms, float hdop, float vdop,
                          int pos_type, int pos_sol_status, bool is_valid, bool is_fixed);

    void updateLatestKeyframeUtm(const Feyman_lio::V3D& pos, const Feyman_lio::V3D& utm, const Feyman_lio::V3D& blh,
                                 int zone, bool northp, double timestamp);

    bool isRunning() const { return running_; }

private:
    void serverLoop();
    void handleClientConnection(int client_sock);
    bool handleRequest(int client_sock);
    std::string readFile(const std::string& filepath);
    std::string generateProcessedDataJson();
    std::string generateStatusJson();
    std::string generateSystemResourcesJson();
    std::string generateGraphDataJson();
    std::string generateKeyframeUtmJson();
    std::string generateStoredKeyframesJson();
    std::string generateStoredKeyframesCsv();
    std::string getContentType(const std::string& filepath);

    double getCpuUsage();
    void getMemoryUsage(size_t& used_bytes, size_t& total_bytes);
    bool getIoThroughput(double& read_bps, double& write_bps);
    bool updateIoSample(uint64_t read_total_bytes, uint64_t write_total_bytes, double now_seconds,
                        double& read_bps, double& write_bps);
    bool shouldSkipDiskstatsDevice(const std::string& name) const;
    bool getMemoryInteractionRate(double& rate_bps);
    bool updateMemoryInteractionSample(uint64_t total_bytes, double now_seconds, double& rate_bps);
    void resetMemoryInteractionTracking();

    enum class MemoryRateSource { None, ProcessFaults, SystemFaults };
    enum class MemoryRateCollectionStatus { Unsupported, NoDataYet, Success };
    MemoryRateCollectionStatus collectProcessMemoryInteraction(double& rate_bps);
    MemoryRateCollectionStatus collectSystemMemoryInteraction(double& rate_bps);

    void resetIoTracking();
    enum class IoStatsSource { None, ProcSelf, Diskstats };
    enum class IoCollectionStatus { Unsupported, NoDataYet, Success };
    IoCollectionStatus collectIoFromProcSelf(double& read_bps, double& write_bps);
    IoCollectionStatus collectIoFromDiskstats(double& read_bps, double& write_bps);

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
    double last_update_time_;

    unsigned long long last_total_cpu_time_;
    unsigned long long last_idle_cpu_time_;
    bool cpu_initialized_;
    std::mutex resource_stats_mutex_;
    double resource_stats_snapshot_interval_seconds_ = 5.0;
    double resource_stats_last_snapshot_time_ = 0.0;
    bool resource_stats_snapshot_initialized_ = false;
    double resource_stats_cpu_total_sum_ = 0.0;
    unsigned long long resource_stats_cpu_total_count_ = 0;
    double resource_stats_cpu_total_max_ = 0.0;
    double resource_stats_cpu_avg_latest_ = 0.0;
    double resource_stats_cpu_max_latest_ = 0.0;
    bool resource_stats_cpu_available_ = false;
    double resource_stats_memory_total_sum_ = 0.0;
    unsigned long long resource_stats_memory_total_count_ = 0;
    size_t resource_stats_memory_total_max_ = 0;
    double resource_stats_memory_avg_latest_ = 0.0;
    size_t resource_stats_memory_max_latest_ = 0;
    bool resource_stats_memory_available_ = false;
    double resource_stats_io_read_total_sum_ = 0.0;
    double resource_stats_io_write_total_sum_ = 0.0;
    unsigned long long resource_stats_io_sample_count_ = 0;
    double resource_stats_io_read_max_ = 0.0;
    double resource_stats_io_write_max_ = 0.0;
    double resource_stats_io_read_avg_latest_ = 0.0;
    double resource_stats_io_write_avg_latest_ = 0.0;
    double resource_stats_io_read_max_latest_ = 0.0;
    double resource_stats_io_write_max_latest_ = 0.0;
    bool resource_stats_io_available_ = false;
    double resource_stats_memory_interaction_total_sum_ = 0.0;
    unsigned long long resource_stats_memory_interaction_count_ = 0;
    double resource_stats_memory_interaction_max_ = 0.0;
    double resource_stats_memory_interaction_avg_latest_ = 0.0;
    double resource_stats_memory_interaction_max_latest_ = 0.0;
    bool resource_stats_memory_interaction_available_ = false;
    bool resource_stats_memory_interaction_process_scope_ = true;
    uint64_t last_io_read_bytes_ = 0;
    uint64_t last_io_write_bytes_ = 0;
    double last_io_sample_time_ = 0.0;
    bool io_initialized_ = false;
    IoStatsSource io_stats_source_ = IoStatsSource::None;
    MemoryRateSource memory_rate_source_ = MemoryRateSource::None;
    uint64_t last_memory_interaction_total_bytes_ = 0;
    double last_memory_interaction_sample_time_ = 0.0;
    bool memory_interaction_initialized_ = false;
    bool memory_interaction_process_scope_ = true;

    double session_start_time_;
    double cumulative_trajectory_distance_;

    double cur_time_consu_ = 0.0;
    double cur_time_icp_ = 0.0;
    double cur_time_map_inre_ = 0.0;

    std::vector<Eigen::Isometry3d> backend_vertices_;
    std::vector<std::pair<int, int>> backend_odometry_edges_;
    std::vector<std::pair<int, Feyman_lio::V3D>> backend_gnss_edges_;
    std::vector<std::pair<int, int>> backend_loop_closure_edges_;

    int backend_num_vertices_ = 0;
    int backend_num_odometry_edges_ = 0;
    int backend_num_gnss_edges_ = 0;
    int backend_num_loop_closure_edges_ = 0;
    double backend_last_chi2_ = 0.0;
    int backend_last_iterations_ = 0;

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

    struct StoredKeyframeUtm {
        Feyman_lio::V3D pos;
        Feyman_lio::V3D utm;
        Feyman_lio::V3D blh;
        int zone;
        bool northp;
        double timestamp;
    };
    std::mutex keyframe_utm_mutex_;
    Feyman_lio::V3D latest_keyframe_pos_;
    Feyman_lio::V3D latest_keyframe_utm_;
    Feyman_lio::V3D latest_keyframe_blh_;
    int latest_keyframe_utm_zone_ = 0;
    bool latest_keyframe_utm_northp_ = true;
    double latest_keyframe_utm_timestamp_ = 0.0;
    std::vector<StoredKeyframeUtm> stored_keyframe_utms_;
};

#endif  // WEB_SERVER_H
