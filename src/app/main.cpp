#include "data/a13_zmq_data.h"
#include "core/common/lio_config.h"
#include "tools/logger.h"
#include "tools/read_config.h"
#include "data/read_data.h"
#include "core/lio.h"
#include "web/web_server.h"
#include "tools/system_helper.h"

#include <chrono>
#include <filesystem>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>
#include <csignal>

using namespace Feyman_lio;

namespace {
struct AppOptions {
    std::string cfg_path{"./config/a13.yaml"};
    std::string data_dir;
    bool use_file_data{false};
    bool real_time_playback{false};
    double playback_rate{1.0};
    bool enable_web{true};
    int web_port{8081};
    bool show_help{false};
    bool parse_error{false};
};

static bool ExitFlag = false;
std::unique_ptr<SystemResourceHelper> system_resource_helper;
void printUsage(const char* program);
AppOptions parseArgs(int argc, char** argv);
void initializeLogger(const LioConfig& config);
std::unique_ptr<LidarImuData> createDataSource(const AppOptions& opts, const LioConfig& config, FileData*& file_data_ptr);
std::unique_ptr<WebServer> createWebServer(const AppOptions& opts);
void runMainLoop(Odom& odom, LidarImuData& data_source, FileData* file_data_ptr, WebServer* web_server);
void SignalHandler(int)
{
    ExitFlag = true;
}
} // namespace

int main(int argc, char** argv)
{
    signal(SIGINT, SignalHandler);  // Ctrl+C
    signal(SIGTERM,SignalHandler);  // kill
    signal(SIGQUIT,SignalHandler);  // Ctrl+/


    AppOptions opts = parseArgs(argc, argv);
    if (opts.show_help) {
        printUsage(argv[0]);
        return 0;
    }
    if (opts.parse_error) {
        printUsage(argv[0]);
        return -1;
    }
    if (opts.playback_rate <= 0.0) { opts.playback_rate = 1.0; }

    if (opts.use_file_data && !std::filesystem::exists(opts.data_dir)) {
        std::cerr << "Data directory does not exist: " << opts.data_dir << std::endl;
        return -1;
    }

    LioConfig config;
    if (!ReadConfig(opts.cfg_path, config)) {
        std::cerr << "Failed to read config file: " << opts.cfg_path << std::endl;
        return -1;
    }
    if (config.log_save_path.empty()) {
        config.log_save_path = "logs/feyman_lio.log";
    }
    std::cout << "log_save_path: " << config.log_save_path << std::endl;

    initializeLogger(config);
    LogConfig(config);

    system_resource_helper = std::make_unique<SystemResourceHelper>();

    FileData* file_data_ptr = nullptr;
    auto data = createDataSource(opts, config, file_data_ptr);
    data->start();

    Odom odom(config);
    auto web_server = createWebServer(opts);

    runMainLoop(odom, *data, file_data_ptr, web_server.get());

    odom.saveFullPointCloud();

    data->stop();
    if (web_server) {
        web_server->stop();
    }

    LogSys::stopSysLog();

    return 0;
}

namespace {

void printUsage(const char* program)
{
    std::cout << "Usage: " << program
              << " [-c config_path] [-d data_dir] [--real-time] [--rate playback_rate] [--no-web] [--web-port port]\n";
}

AppOptions parseArgs(int argc, char** argv)
{
    AppOptions opts;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if ((arg == "-c" || arg == "--config") && i + 1 < argc) {
            opts.cfg_path = argv[++i];
        } else if ((arg == "-d" || arg == "--data-dir") && i + 1 < argc) {
            opts.data_dir = argv[++i];
            opts.use_file_data = true;
        } else if (arg == "--real-time") {
            opts.real_time_playback = true;
        } else if ((arg == "-r" || arg == "--rate") && i + 1 < argc) {
            opts.playback_rate = std::stod(argv[++i]);
        } else if (arg == "--no-web") {
            opts.enable_web = false;
        } else if (arg == "--web-port" && i + 1 < argc) {
            opts.web_port = std::stoi(argv[++i]);
        } else if (arg == "-h" || arg == "--help") {
            opts.show_help = true;
        } else {
            std::cerr << "Unknown argument: " << arg << std::endl;
            opts.parse_error = true;
            break;
        }
    }
    return opts;
}

void initializeLogger(const LioConfig& config)
{
    // constexpr fmtlog::LogLevel log_level = fmtlog::LogLevel::INF;
    constexpr fmtlog::LogLevel log_level = fmtlog::LogLevel::DBG;
    LogSys::startSysLog(config.log_save_path, log_level);
}

std::unique_ptr<LidarImuData> createDataSource(const AppOptions& opts, const LioConfig& config, FileData*& file_data_ptr)
{
    if (opts.use_file_data) {
        auto data = std::make_unique<FileData>(opts.data_dir, config, opts.real_time_playback, opts.playback_rate);
        file_data_ptr = static_cast<FileData*>(data.get());
        return data;
    }
    file_data_ptr = nullptr;
    return std::make_unique<A13Data>(config);
}

std::unique_ptr<WebServer> createWebServer(const AppOptions& opts)
{
    if (!opts.enable_web) { return nullptr; }
    auto server = std::make_unique<WebServer>(opts.web_port, "./web");
    server->start();
    return server;
}

void runMainLoop(Odom& odom, LidarImuData& data_source, FileData* file_data_ptr, WebServer* web_server)
{
    SyncLidarImuData sync_data;
    int idle_after_finish = 0;
    const int idle_finish_limit = 200; // ~1s with 5 ms sleep
    size_t lidar_frame_count = 0;
    double cpu_usage = 0.0;
    size_t used_bytes = 0, total_bytes = 0;
    double max_cpu_usage = 0.0;
    size_t max_memory_used = 0;
    const bool playback_control_enabled = (web_server != nullptr && file_data_ptr != nullptr);
    bool stepping_playback = false;

    const auto extR = odom.getExtrinR();
    const auto extT = odom.getExtrinT();
    if (web_server) {
        web_server->setPlaybackControlEnabled(playback_control_enabled);
    }
    while (ExitFlag == false) {
        if (web_server && !web_server->getLioProcessState()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }
        if (playback_control_enabled && !stepping_playback && web_server->consumePlaybackStepRequest()) {
            stepping_playback = true;
        }

        const bool paused_for_playback =
            playback_control_enabled && web_server->isPlaybackPaused() && !stepping_playback;
        if (file_data_ptr) {
            file_data_ptr->setPlaybackPaused(paused_for_playback);
        }
        if (paused_for_playback) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }
        if (!data_source.getSyncLidarImuData2(sync_data)) {
            if (file_data_ptr && file_data_ptr->finished()) {
                if (++idle_after_finish > idle_finish_limit) {
                    logi("File playback completed, exiting main loop.");
                    break;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }
        idle_after_finish = 0;

        lidar_frame_count++;
        double scan_dura = sync_data.end_ts - sync_data.start_ts;
        double imu_dura = sync_data.imu.back().ts - sync_data.imu.front().ts;
        double t1 = sync_data.imu.front().ts - sync_data.start_ts;
        // double t2 = sync_data.end_ts - sync_data.imu.back().ts;
        double t2 = sync_data.imu.back().ts - sync_data.end_ts;
        logd("scan point num: {}, imu num: {}", sync_data.pointcloud->size(), sync_data.imu.size());
        logd("scan_dura: {:.6f}, imu_dura: {:.6f}, t1: {:.6f}(>10ms), t2: {:.6f}(>0)", scan_dura, imu_dura, t1, t2);

        odom.update(sync_data);
        if (stepping_playback) {
            stepping_playback = false;
            file_data_ptr->setPlaybackPaused(true);
        }

        if (lidar_frame_count % 10 == 0) {
            cpu_usage = system_resource_helper->getCpuUsage();
            system_resource_helper->getMemoryUsage(used_bytes, total_bytes);
            max_cpu_usage = system_resource_helper->getMaxCpuUsage();
            max_memory_used = system_resource_helper->getMaxMemoryUsage();
            if (web_server && web_server->isRunning()) {
                web_server->updateSystemResources(cpu_usage * 100.0, used_bytes, total_bytes,
                                                  max_cpu_usage * 100.0, max_memory_used);
            }
            logi("[ System ] cpu_usage: {:.2f}% (max {:.2f}%), mem_usage: {:.2f}GB/{:.2f}GB (max {:.2f}GB)",
                 cpu_usage * 100.0, max_cpu_usage * 100.0,
                 used_bytes / (1024.0 * 1024.0 * 1024.0),
                 total_bytes / (1024.0 * 1024.0 * 1024.0),
                 max_memory_used / (1024.0 * 1024.0 * 1024.0));
        }
        if (web_server && web_server->isRunning()) {
            const auto& feats_dense = odom.getUndistorted();
            const auto& feats_down_body = odom.getStateUpdateFeats();
            const auto& state = odom.getState();
            if (feats_dense && !feats_dense->empty()) {
                web_server->updateProcessedData(feats_dense,
                                                feats_down_body,
                                                state.pos,
                                                state.rot,
                                                extR, extT,
                                                sync_data.start_ts,
                                                sync_data.end_ts);
                const auto timing = odom.getProcessingTimeStats();
                web_server->updateProcessingTime(timing.total, timing.icp, timing.map_update);
            }
        }
    }
}

} // namespace
