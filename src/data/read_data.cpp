#include "data/read_data.h"

#include "tools/logger.h"

#include "CompressedImageMsg.pb.h"
#include "GnssMsg.pb.h"
#include "ImuMsg.pb.h"
#include "LivoxMsg.pb.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <queue>
#include <regex>
#include <string_view>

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

bool IsChunkFile(const std::string& filepath) {
    const std::string name = fs::path(filepath).filename().string();
    constexpr std::string_view suffix = "_chunk.pb";
    return name.size() >= suffix.size() &&
           name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0;
}

}  // namespace

namespace Feyman_lio {

#define IS_VALID_POINT(p)       (p.x() != 0 || p.y() != 0 || p.z() != 0) && p.reflectivity() != 0
#define IS_NORMAL_POINT(tag)    (((tag & 0x30) >> 4) | ((tag & 0x0C) >> 2) | (tag & 0x03)) == 0

FileData::StreamArray FileData::buildStreams() const {
    auto make_stream = [&](SensorType type, const std::string& subdir) {
        SensorStream stream;
        stream.type = type;

        fs::path dir = fs::path(data_dir_) / subdir;
        if (!fs::exists(dir)) {
            logw("Data subdir not found: {}", dir.string());
            return stream;
        }

        for (const auto& entry : fs::directory_iterator(dir)) {
            if (!entry.is_regular_file() || entry.path().extension() != ".pb") {
                continue;
            }
            stream.files.push_back(entry.path().string());
        }

        std::sort(stream.files.begin(), stream.files.end(), [](const std::string& a, const std::string& b) {
            const double ta = ExtractTimestamp(fs::path(a).filename().string());
            const double tb = ExtractTimestamp(fs::path(b).filename().string());
            if (ta == 0.0 || tb == 0.0) { return a < b; }
            if (ta != tb) { return ta < tb; }
            return a < b;
        });
        return stream;
    };

    return StreamArray{
        make_stream(SensorType::Gnss, "gnss"),
        make_stream(SensorType::Imu, "imu"),
        make_stream(SensorType::Lidar, "lidar"),
        make_stream(SensorType::Camera, "camera"),
    };
}

double FileData::timestampFromPayload(SensorType type, const std::string& payload) {
    switch (type) {
        case SensorType::Lidar: {
            mercuryslam::proto::LivoxCustomMsg msg;
            if (msg.ParseFromArray(payload.data(), static_cast<int>(payload.size())) &&
                msg.has_header() && msg.header().has_stamp()) {
                return msg.header().stamp().seconds() + msg.header().stamp().nanos() * 1e-9;
            }
            break;
        }
        case SensorType::Imu: {
            mercuryslam::proto::ImuMsg msg;
            if (msg.ParseFromArray(payload.data(), static_cast<int>(payload.size())) &&
                msg.has_header() && msg.header().has_stamp()) {
                return msg.header().stamp().seconds() + msg.header().stamp().nanos() * 1e-9;
            }
            break;
        }
        case SensorType::Gnss: {
            mercuryslam::proto::GnssMsg msg;
            if (msg.ParseFromArray(payload.data(), static_cast<int>(payload.size())) &&
                msg.has_header() && msg.header().has_stamp()) {
                return msg.header().stamp().seconds() + msg.header().stamp().nanos() * 1e-9;
            }
            break;
        }
        case SensorType::Camera: {
            mercuryslam::proto::CompressedImageMsg msg;
            if (msg.ParseFromArray(payload.data(), static_cast<int>(payload.size())) &&
                msg.has_header() && msg.header().has_stamp()) {
                return msg.header().stamp().seconds() + msg.header().stamp().nanos() * 1e-9;
            }
            break;
        }
        default:
            break;
    }
    return 0.0;
}

bool FileData::isChunkFile(const std::string& filepath) {
    return IsChunkFile(filepath);
}

bool FileData::loadNextMessage(size_t stream_index, Message& out_msg) {
    if (stream_index >= streams_.size()) { return false; }
    auto& stream = streams_[stream_index];

    while (true) {
        if (stream.chunk_stream.is_open()) {
            uint32_t msg_size = 0;
            stream.chunk_stream.read(reinterpret_cast<char*>(&msg_size), sizeof(msg_size));
            if (!stream.chunk_stream || msg_size == 0) {
                stream.chunk_stream.close();
                continue;
            }
            std::string buffer(msg_size, '\0');
            stream.chunk_stream.read(buffer.data(), static_cast<std::streamsize>(msg_size));
            if (!stream.chunk_stream) {
                stream.chunk_stream.close();
                continue;
            }

            out_msg.payload = std::move(buffer);
            out_msg.timestamp = timestampFromPayload(stream.type, out_msg.payload);
            if (out_msg.timestamp == 0.0) {
                out_msg.timestamp = ExtractTimestamp(fs::path(stream.current_path).filename().string());
            }
            out_msg.type = stream.type;
            out_msg.stream_index = stream_index;
            return true;
        }

        if (stream.file_index >= stream.files.size()) {
            return false;
        }

        stream.current_path = stream.files[stream.file_index++];
        if (isChunkFile(stream.current_path)) {
            stream.chunk_stream.open(stream.current_path, std::ios::binary);
            if (!stream.chunk_stream.is_open()) {
                loge("Failed to open chunk file: {}", stream.current_path);
                continue;
            }
            continue;
        }

        std::ifstream fin(stream.current_path, std::ios::binary);
        if (!fin.is_open()) {
            loge("Failed to open file: {}", stream.current_path);
            continue;
        }
        out_msg.payload.assign(std::istreambuf_iterator<char>(fin), std::istreambuf_iterator<char>());
        if (out_msg.payload.empty()) {
            logw("Empty payload in file: {}", stream.current_path);
            continue;
        }

        out_msg.timestamp = timestampFromPayload(stream.type, out_msg.payload);
        if (out_msg.timestamp == 0.0) {
            out_msg.timestamp = ExtractTimestamp(fs::path(stream.current_path).filename().string());
        }
        out_msg.type = stream.type;
        out_msg.stream_index = stream_index;
        return true;
    }
}

FileData::FileData(const std::string& data_dir,
                   const LioConfig& config,
                   bool real_time,
                   double rate_multiplier)
    : data_dir_(data_dir),
      blind_sqr_(config.blind * config.blind),
      point_filter_num_(std::max(1, config.point_filter_num)),
      real_time_(real_time),
      rate_multiplier_(rate_multiplier > 0.0 ? rate_multiplier : 1.0),
      streams_(buildStreams()) {
    size_t total_files = 0;
    for (const auto& s : streams_) {
        total_files += s.files.size();
    }
    logi("FileData init, dir: {}, files: {}, real_time: {}, rate: {}",
         data_dir_, total_files, real_time_, rate_multiplier_);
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
    playback_paused_.store(false, std::memory_order_relaxed);
    worker_ = std::thread(&FileData::playbackLoop, this);
}

void FileData::stop() {
    bool expected = true;
    running_.compare_exchange_strong(expected, false);
    playback_pause_cv_.notify_all();
    if (worker_.joinable()) {
        worker_.join();
    }
    finished_.store(true, std::memory_order_relaxed);
}

bool FileData::finished() const {
    return finished_.load(std::memory_order_relaxed);
}

void FileData::setPlaybackPaused(bool paused) {
    playback_paused_.store(paused, std::memory_order_relaxed);
    if (!paused) {
        playback_pause_cv_.notify_all();
    }
}

void FileData::handleImuPayload(const std::string& payload) {
    mercuryslam::proto::ImuMsg imu_msg;
    if (!imu_msg.ParseFromArray(payload.data(), static_cast<int>(payload.size()))) {
        loge("Failed to parse IMU message");
        return;
    }

    ImuData imu;
    imu.acc << imu_msg.linear_acceleration().x(), imu_msg.linear_acceleration().y(),
               imu_msg.linear_acceleration().z();
    imu.gyr << imu_msg.angular_velocity().x(), imu_msg.angular_velocity().y(),
               imu_msg.angular_velocity().z();
    imu.ts = imu_msg.header().stamp().seconds() + imu_msg.header().stamp().nanos() * 1e-9;
    addImuData(imu);
}

void FileData::handleLidarPayload(const std::string& payload) {
    mercuryslam::proto::LivoxCustomMsg lidar_msg;
    if (!lidar_msg.ParseFromArray(payload.data(), static_cast<int>(payload.size()))) {
        loge("Failed to parse LiDAR message");
        return;
    }

    PointCloudPtr pointcloud = std::make_shared<PointCloud>();
    const auto& points = lidar_msg.points();
    pointcloud->reserve(points.size());
    // for (int i = 0; i < points.size(); i += point_filter_num_) {
    //     Point p;
    //     p.x = points[i].x();
    //     p.y = points[i].y();
    //     p.z = points[i].z();
    //     const double dist2 = p.x * p.x + p.y * p.y + p.z * p.z;
    //     if (dist2 < blind_sqr_) {
    //         continue;
    //     }
    //     p.intensity = static_cast<float>(points[i].reflectivity());
    //     p.time_offset = static_cast<float>(points[i].offset_time()) / 1e6f;
    //     pointcloud->push_back(std::move(p));
    // }

    for (int i = 0; i < points.size(); ++i) {
        if (IS_VALID_POINT(points[i]) && IS_NORMAL_POINT(points[i].tag())) {
            Point p;
            p.x = points[i].x();
            p.y = points[i].y();
            p.z = points[i].z();
            double dist2 = p.x*p.x + p.y*p.y + p.z*p.z;
            if (dist2 >= blind_sqr_) {
                p.intensity = points[i].reflectivity();
                p.time_offset = static_cast<float> (points[i].offset_time()) / 1e6f;
                pointcloud->push_back(std::move(p));
            }
        }
    }

    if (pointcloud->empty()) {
        logw("LiDAR frame empty after filtering");
        return;
    }

    const auto& stamp = lidar_msg.header().stamp();
    const double start_ts = stamp.seconds() + stamp.nanos() * 1e-9;
    addPointCloudData(pointcloud, start_ts);
}

void FileData::playbackLoop() {
    auto cmp = [](const Message& a, const Message& b) {
        if (a.timestamp == b.timestamp) {
            return a.stream_index > b.stream_index;
        }
        return a.timestamp > b.timestamp;
    };
    std::priority_queue<Message, std::vector<Message>, decltype(cmp)> queue(cmp);

    for (size_t i = 0; i < streams_.size(); ++i) {
        Message msg;
        if (loadNextMessage(i, msg)) {
            queue.push(std::move(msg));
        }
    }

    if (queue.empty()) {
        finished_.store(true, std::memory_order_relaxed);
        running_.store(false, std::memory_order_relaxed);
        logw("No data to playback in directory: {}", data_dir_);
        return;
    }

    const double first_ts = queue.top().timestamp;
    PlaybackPacer pacer(rate_multiplier_);
    if (real_time_) {
        pacer.start(first_ts, PlaybackPacer::Clock::now());
    }
    size_t processed = 0;

    while (running_.load(std::memory_order_relaxed) && !queue.empty()) {
        waitWhilePaused(real_time_ ? &pacer : nullptr);
        if (!running_.load(std::memory_order_relaxed)) {
            break;
        }

        Message msg = std::move(queue.top());
        queue.pop();

        if (real_time_ && msg.timestamp > first_ts) {
            const auto target_time = pacer.targetTime(msg.timestamp);
            const auto now = PlaybackPacer::Clock::now();
            if (target_time > now) {
                std::this_thread::sleep_for(target_time - now);
            }
        }

        switch (msg.type) {
            case SensorType::Imu:
                handleImuPayload(msg.payload);
                break;
            case SensorType::Lidar:
                handleLidarPayload(msg.payload);
                break;
            default:
                break;
        }
        ++processed;

        Message next_msg;
        if (loadNextMessage(msg.stream_index, next_msg)) {
            queue.push(std::move(next_msg));
        }

        if (!real_time_) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    finished_.store(true, std::memory_order_relaxed);
    running_.store(false, std::memory_order_relaxed);
    logi("FileData playback finished. Messages processed: {}", processed);
}

void FileData::waitWhilePaused(PlaybackPacer* pacer) {
    if (!playback_paused_.load(std::memory_order_relaxed)) {
        return;
    }

    std::unique_lock<std::mutex> lock(playback_pause_mutex_);
    if (!playback_paused_.load(std::memory_order_relaxed)) {
        return;
    }

    if (pacer) {
        pacer->pause(PlaybackPacer::Clock::now());
    }

    playback_pause_cv_.wait(lock, [this]() {
        return !running_.load(std::memory_order_relaxed) ||
               !playback_paused_.load(std::memory_order_relaxed);
    });

    if (pacer && running_.load(std::memory_order_relaxed)) {
        pacer->resume(PlaybackPacer::Clock::now());
    }
}

}  // namespace Feyman_lio
