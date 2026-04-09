#ifndef READ_DATA_H_
#define READ_DATA_H_

#include "data/base_data.h"
#include "data/playback_pacer.h"
#include "core/common/lio_config.h"

#include <atomic>
#include <array>
#include <condition_variable>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace Feyman_lio {

// Playback data directly from serialized files rather than ZMQ.
class FileData : public LidarImuData {
public:
    FileData(const std::string& data_dir,
             const LioConfig& config,
             bool real_time = false,
             double rate_multiplier = 1.0);
    ~FileData() override;

    void start() override;
    void stop() override;

    bool finished() const;
    void setPlaybackPaused(bool paused);

private:
    enum class SensorType { Gnss, Imu, Lidar, Camera };

    struct Message {
        double timestamp = 0.0;
        SensorType type = SensorType::Lidar;
        std::string payload;
        size_t stream_index = 0;
    };

    struct SensorStream {
        SensorType type = SensorType::Lidar;
        std::vector<std::string> files;
        size_t file_index = 0;
        std::ifstream chunk_stream;
        std::string current_path;
    };

    using StreamArray = std::array<SensorStream, 4>;

    void playbackLoop();
    StreamArray buildStreams() const;
    bool loadNextMessage(size_t stream_index, Message& out_msg);
    static bool isChunkFile(const std::string& filepath);
    static double timestampFromPayload(SensorType type, const std::string& payload);
    void handleImuPayload(const std::string& payload);
    void handleLidarPayload(const std::string& payload);
    void waitWhilePaused(PlaybackPacer* pacer);

private:
    std::string data_dir_;
    double blind_sqr_;
    int point_filter_num_;
    bool real_time_;
    double rate_multiplier_;

    StreamArray streams_;
    std::atomic<bool> running_{false};
    std::atomic<bool> finished_{false};
    std::atomic<bool> playback_paused_{false};
    std::mutex playback_pause_mutex_;
    std::condition_variable playback_pause_cv_;
    std::thread worker_;
};

}  // namespace Feyman_lio

#endif  // READ_DATA_H_
