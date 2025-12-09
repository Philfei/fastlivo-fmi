#include "data/a13_zmq_data.h"
#include "core/common/lio_config.h"
#include "tools/logger.h"
#include "tools/read_config.h"
#include "data/read_data.h"
#include "core/lio.h"
#include "web/web_server.h"

#include <filesystem>
#include <iostream>
#include <memory>
#include <thread>
#include <chrono>
#include <vector>

using namespace Feyman_lio;

int main(int argc, char** argv) 
{
    std::string cfg_path = "../config/a13.yaml";
    std::string data_dir;
    bool use_file_data = false;
    bool real_time_playback = false;
    double playback_rate = 1.0;
    bool enable_web = true;
    int web_port = 8080;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if ((arg == "-c" || arg == "--config") && i + 1 < argc) {
            cfg_path = argv[++i];
        } else if ((arg == "-d" || arg == "--data-dir") && i + 1 < argc) {
            data_dir = argv[++i];
            use_file_data = true;
        } else if (arg == "--real-time") {
            real_time_playback = true;
        } else if ((arg == "-r" || arg == "--rate") && i + 1 < argc) {
            playback_rate = std::stod(argv[++i]);
        } else if (arg == "--no-web") {
            enable_web = false;
        } else if ((arg == "--web-port") && i + 1 < argc) {
            web_port = std::stoi(argv[++i]);
        } else if (arg == "-h" || arg == "--help") {
            std::cout << "Usage: " << argv[0]
                      << " [-c config_path] [-d data_dir] [--real-time] [--rate playback_rate] [--no-web] [--web-port port]\n";
            return 0;
        } else {
            std::cerr << "Unknown argument: " << arg << std::endl;
            return -1;
        }
    }

    if (playback_rate <= 0.0) {
        playback_rate = 1.0;
    }

    if (use_file_data && !std::filesystem::exists(data_dir)) {
        std::cerr << "Data directory does not exist: " << data_dir << std::endl;
        return -1;
    }
    LioConfig config;
    if (!ReadConfig(cfg_path, config)) {
        std::cerr << "Failed to read config file: " << cfg_path << std::endl;
        return -1;
    }
    if (config.log_save_path.empty()) {
        config.log_save_path = "logs/feyman_lio.log";
    }
    std::cout << "log_save_path: " << config.log_save_path << std::endl;

    fmtlog::LogLevel log_level = fmtlog::LogLevel::DBG;
    // fmtlog::LogLevel log_level = fmtlog::LogLevel::INF;
    fmtlog::setLogLevel(log_level);
    LogSys::log_file_path = config.log_save_path;
    fmtlog::setLogFile(LogSys::log_file_path.c_str(), true);
    fmtlog::setFlushDelay(1);
    // 参数单位是 ns，每 100 ms 输出一次日志
    fmtlog::startPollingThread(1e8);
    // 设置日志轮询回调函数，日志大小超出限制新建日志文件
    fmtlog::setLogCB(LogSys::logCallback, log_level);

    LogConfig(config);

    SyncLidarImuData sync_data;
    std::unique_ptr<LidarImuData> data;
    FileData* file_data_ptr = nullptr;
    if (use_file_data) {
        data = std::make_unique<FileData>(data_dir, config, real_time_playback, playback_rate);
        file_data_ptr = static_cast<FileData*>(data.get());
    } else {
        data = std::make_unique<A13Data>(config);
    }
    data->start();

    Odom odom(config);
    std::unique_ptr<WebServer> web_server;
    if (enable_web) {
        web_server = std::make_unique<WebServer>(web_port, "../web");
        web_server->start();
    }
    int idle_after_finish = 0;
    const int idle_finish_limit = 200; // ~1s with 5 ms sleep
    while (true) {
        if (web_server && !web_server->getLioProcessState()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }
        if (!data->getSyncLidarImuData(sync_data)) {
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

        double scan_dura = sync_data.end_ts - sync_data.start_ts;
        double imu_dura = sync_data.imu.back().ts - sync_data.imu.front().ts;
        double t1 = sync_data.imu.front().ts - sync_data.start_ts;
        double t2 = sync_data.end_ts - sync_data.imu.back().ts;
        logd("scan point num: {}, imu num: {}", sync_data.pointcloud->size(), sync_data.imu.size());
        logd("scan_dura: {:.6f}, imu_dura: {:.6f}, t1: {:.6f}, t2: {:.6f}", scan_dura, imu_dura, t1, t2);


        odom.update(sync_data);
        if (web_server && web_server->isRunning()) {
            std::vector<ImuData, Eigen::aligned_allocator<ImuData>> imu_vec(sync_data.imu.begin(), sync_data.imu.end());
            web_server->updatePointCloud(sync_data.pointcloud, imu_vec, sync_data.start_ts, sync_data.end_ts);
            const auto& feats_down_world = odom.getFeatsDownWorld();
            if (feats_down_world && !feats_down_world->empty()) {
                web_server->updateProcessedData(feats_down_world, odom.getState().pos, imu_vec, sync_data.start_ts, sync_data.end_ts);
            }
        }
    }

    data->stop();
    if (web_server) {
        web_server->stop();
    }

    fmtlog::stopPollingThread();
    fmtlog::poll(true);
    fmtlog::closeLogFile();

    return 0;
}
