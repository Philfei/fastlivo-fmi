#ifndef A13_ZMQ_DATA_H_
#define A13_ZMQ_DATA_H_

#include "base_data.h"
#include "core/common/lio_config.h"

#include <atomic>
#include <string>
#include <thread>
#include <zmq.hpp>

namespace Feyman_lio {
class A13Data: public LidarImuData {
public:
    A13Data(const LioConfig& config);
    ~A13Data();

    void start() override;
    void stop() override;

private:
    void imuListener();
    void lidarListener();

private:
    zmq::context_t ctx;

    std::string imu_topic;
    std::string lidar_topic;
    // std::string gnss_topic;

    std::string imu_endpoint;
    std::string lidar_endpoint;
    // std::string gnss_endpoint;

    const double ratio = 1.2;
    double lidar_interval;
    double imu_interval;
    double gnss_interval;
    double image_interval;

    zmq::socket_t imu_sub;
    zmq::socket_t lidar_sub;
    // zmq::socket_t gnss_sub;

    std::thread imu_thread;
    std::thread lidar_thread;
    // std::thread gnss_thread;

    std::atomic<bool> running{false};
    double blind_sqr;
    int point_filter_num = 1;

    double last_lidar_ts = 0.0;
    double last_imu_ts = 0.0;
};
}


#endif
