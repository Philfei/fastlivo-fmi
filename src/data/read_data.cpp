#include "data/read_data.h"

#include "tools/logger.h"

#include "ImuMsg.pb.h"
#include "LivoxMsg.pb.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <regex>

namespace fs = std::filesystem;

namespace {

double ExtractTimestamp(const std::string& filename) {
    static const std::regex pattern(R"((\d+)_([0-9]+))");
    std::smatch match;
    if (std::regex_search(filename, match, pattern) && match.size() >= 3) {
        const double seconds = static_cast<double>(std::stoll(match[1].str()));
        const double nanos = static_cast<double>(std::stoll(match[2].str()));
        return seconds + nanos * 1e-9;
    }
    return 0.0;
}

}  // namespace

namespace Feyman_lio {

FileData::FileData(const std::string& data_dir,
                   const LioConfig& config,
                   bool real_time,
                   double rate_multiplier)
    : data_dir_(data_dir),
      blind_sqr_(config.blind * config.blind),
      point_filter_num_(std::max(1, config.point_filter_num)),
      real_time_(real_time),
      rate_multiplier_(rate_multiplier > 0.0 ? rate_multiplier : 1.0) {
    data_files_ = loadDataFiles();
    logi("FileData init, dir: {}, files: {}, real_time: {}, rate: {}",
         data_dir_, data_files_.size(), real_time_, rate_multiplier_);
}

FileData::~FileData() {
    stop();
}

void FileData::start() {
    bool expected = false;
    if (!running_.compare_exchange_strong(expected, true)) {
        return;
    }
    finished_.store(false, std::memory_order_relaxed);
    worker_ = std::thread(&FileData::playbackLoop, this);
}

void FileData::stop() {
    bool expected = true;
    running_.compare_exchange_strong(expected, false);
    if (worker_.joinable()) {
        worker_.join();
    }
    finished_.store(true, std::memory_order_relaxed);
}

bool FileData::finished() const {
    return finished_.load(std::memory_order_relaxed);
}

std::vector<FileData::DataFile> FileData::loadDataFiles() const {
    std::vector<DataFile> files;
    if (!fs::exists(data_dir_)) {
        loge("Data directory does not exist: {}", data_dir_);
        return files;
    }

    auto add_files = [&](const std::string& sub, SensorType type) {
        fs::path dir = fs::path(data_dir_) / sub;
        if (!fs::exists(dir)) {
            logw("Data subdir not found: {}", dir.string());
            return;
        }
        for (const auto& entry : fs::directory_iterator(dir)) {
            if (!entry.is_regular_file() || entry.path().extension() != ".pb") {
                continue;
            }
            const std::string filename = entry.path().filename().string();
            files.push_back({entry.path().string(), ExtractTimestamp(filename), type});
        }
    };

    add_files("gnss", SensorType::Gnss);
    add_files("imu", SensorType::Imu);
    add_files("lidar", SensorType::Lidar);
    add_files("camera", SensorType::Camera);

    std::sort(files.begin(), files.end(), [](const DataFile& a, const DataFile& b) {
        return a.timestamp < b.timestamp;
    });
    return files;
}

void FileData::handleImuFile(const std::string& filepath) {
    std::ifstream fin(filepath, std::ios::binary);
    if (!fin.is_open()) {
        loge("Failed to open IMU file: {}", filepath);
        return;
    }

    int parsed = 0;
    while (running_.load(std::memory_order_relaxed)) {
        uint32_t msg_size = 0;
        fin.read(reinterpret_cast<char*>(&msg_size), sizeof(msg_size));
        if (!fin) {
            break;
        }
        if (msg_size == 0) {
            continue;
        }

        std::string buffer(msg_size, '\0');
        fin.read(buffer.data(), static_cast<std::streamsize>(msg_size));
        if (!fin) {
            logw("IMU file truncated: {}", filepath);
            break;
        }

        mercuryslam::proto::ImuMsg imu_msg;
        if (!imu_msg.ParseFromArray(buffer.data(), static_cast<int>(buffer.size()))) {
            loge("Failed to parse IMU message in {}", filepath);
            continue;
        }

        ImuData imu;
        imu.acc << imu_msg.linear_acceleration().x(), imu_msg.linear_acceleration().y(),
                   imu_msg.linear_acceleration().z();
        imu.gyr << imu_msg.angular_velocity().x(), imu_msg.angular_velocity().y(),
                   imu_msg.angular_velocity().z();
        imu.ts = imu_msg.header().stamp().seconds() + imu_msg.header().stamp().nanos() * 1e-9;
        addImuData(imu);
        ++parsed;
    }

    if (parsed == 0) {
        logw("No IMU messages parsed from {}", filepath);
    }
}

void FileData::handleLidarFile(const std::string& filepath) {
    std::ifstream fin(filepath, std::ios::binary);
    if (!fin.is_open()) {
        loge("Failed to open LiDAR file: {}", filepath);
        return;
    }

    std::string buffer((std::istreambuf_iterator<char>(fin)), std::istreambuf_iterator<char>());
    mercuryslam::proto::LivoxCustomMsg lidar_msg;
    if (!lidar_msg.ParseFromArray(buffer.data(), static_cast<int>(buffer.size()))) {
        loge("Failed to parse LiDAR message in {}", filepath);
        return;
    }

    PointCloudPtr pointcloud = std::make_shared<PointCloud>();
    const auto& points = lidar_msg.points();
    pointcloud->reserve(points.size());
    const int step = std::max(1, point_filter_num_);
    for (int i = 0; i < points.size(); i += step) {
        Point p;
        p.pos[0] = points[i].x();
        p.pos[1] = points[i].y();
        p.pos[2] = points[i].z();
        const double dist2 = p.pos[0] * p.pos[0] + p.pos[1] * p.pos[1] + p.pos[2] * p.pos[2];
        if (dist2 < blind_sqr_) {
            continue;
        }
        p.intensity = static_cast<float>(points[i].reflectivity());
        p.time_offset = static_cast<float>(points[i].offset_time()) / 1e6f;
        pointcloud->push_back(std::move(p));
    }

    if (pointcloud->empty()) {
        logw("LiDAR frame empty after filtering: {}", filepath);
        return;
    }

    const auto& stamp = lidar_msg.header().stamp();
    const double start_ts = stamp.seconds() + stamp.nanos() * 1e-9;
    addPointCloudData(pointcloud, start_ts);
}

void FileData::playbackLoop() {
    if (data_files_.empty()) {
        finished_.store(true, std::memory_order_relaxed);
        running_.store(false, std::memory_order_relaxed);
        return;
    }

    const double rate = rate_multiplier_ > 0.0 ? rate_multiplier_ : 1.0;
    const double first_ts = data_files_.front().timestamp;
    const auto start_wall = std::chrono::steady_clock::now();

    for (size_t i = 0; i < data_files_.size() && running_.load(std::memory_order_relaxed); ++i) {
        const auto& file = data_files_[i];
        if (real_time_) {
            const double elapsed_data = file.timestamp - first_ts;
            const auto target_time = start_wall + std::chrono::duration<double>(elapsed_data / rate);
            const auto now = std::chrono::steady_clock::now();
            if (target_time > now) {
                std::this_thread::sleep_for(target_time - now);
            }
        }

        switch (file.type) {
            case SensorType::Imu:
                handleImuFile(file.path);
                break;
            case SensorType::Lidar:
                handleLidarFile(file.path);
                break;
            default:
                // GNSS / camera not used in the current pipeline.
                break;
        }

        if (!real_time_) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    finished_.store(true, std::memory_order_relaxed);
    running_.store(false, std::memory_order_relaxed);
    logi("FileData playback finished.");
}

}  // namespace Feyman_lio
