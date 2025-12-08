#ifndef READ_DATA_H_
#define READ_DATA_H_

#include "data/base_data.h"
#include "core/common/lio_config.h"

#include <atomic>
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

private:
    enum class SensorType { Gnss, Imu, Lidar, Camera };

    struct DataFile {
        std::string path;
        double timestamp;
        SensorType type;
    };

    void playbackLoop();
    std::vector<DataFile> loadDataFiles() const;
    void handleImuFile(const std::string& filepath);
    void handleLidarFile(const std::string& filepath);

private:
    std::string data_dir_;
    double blind_sqr_;
    int point_filter_num_;
    bool real_time_;
    double rate_multiplier_;

    std::vector<DataFile> data_files_;
    std::atomic<bool> running_{false};
    std::atomic<bool> finished_{false};
    std::thread worker_;
};

}  // namespace Feyman_lio

#endif  // READ_DATA_H_
