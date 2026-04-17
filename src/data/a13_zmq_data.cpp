#include "a13_zmq_data.h"
#include "tools/logger.h"

#include "ImuMsg.pb.h"
#include "LivoxMsg.pb.h"

#include <algorithm>
#include <chrono>

namespace {

void setSubscribeOption(zmq::socket_t& socket, const std::string& topic)
{
#if defined(CPPZMQ_VERSION) && CPPZMQ_VERSION >= ZMQ_MAKE_VERSION(4, 7, 0)
    socket.set(zmq::sockopt::subscribe, topic);
#else
    socket.setsockopt(ZMQ_SUBSCRIBE, topic.c_str(), topic.size());
#endif
}

void setReceiveTimeoutOption(zmq::socket_t& socket, int timeout_ms)
{
#if defined(CPPZMQ_VERSION) && CPPZMQ_VERSION >= ZMQ_MAKE_VERSION(4, 7, 0)
    socket.set(zmq::sockopt::rcvtimeo, timeout_ms);
#else
    socket.setsockopt(ZMQ_RCVTIMEO, &timeout_ms, sizeof(timeout_ms));
#endif
}

} // namespace

namespace Feyman_lio {

#define IS_VALID_POINT(p)       (p.x() != 0 || p.y() != 0 || p.z() != 0) && p.reflectivity() != 0
#define IS_NORMAL_POINT(tag)    (((tag & 0x30) >> 4) | ((tag & 0x0C) >> 2) | (tag & 0x03)) == 0

A13Data::A13Data(const LioConfig& config):
    ctx(1),
    imu_sub(ctx, ZMQ_SUB),
    lidar_sub(ctx, ZMQ_SUB),
    imu_topic(config.zmq_imu_topic),
    lidar_topic(config.zmq_lidar_topic),
    // gnss_topic(config.zmq_gnss_topic),
    imu_endpoint(config.zmq_imu_endpoint),
    lidar_endpoint(config.zmq_lidar_endpoint),
    // gnss_endpoint(config.zmq_gnss_endpoint),
    lidar_interval(ratio / config.zmq_lidar_fps),
    imu_interval(ratio / config.zmq_imu_fps),
    // gnss_interval(ratio / config.zmq_gnss_fps),
    // image_interval(ratio / config.zmq_image_fps),
    blind_sqr(config.blind * config.blind),
    point_filter_num(config.point_filter_num)
{
    // 设置所有 socket 为订阅模式
    imu_sub.connect(imu_endpoint);
    lidar_sub.connect(lidar_endpoint);
    // gnss_sub.connect(gnss_endpoint);
    
    // 根据 cppzmq 版本自动选择新旧接口。
    setSubscribeOption(imu_sub, imu_topic);
    setSubscribeOption(lidar_sub, lidar_topic);
    // gnss_sub.setsockopt(ZMQ_SUBSCRIBE, gnss_topic.c_str(), gnss_topic.size());
    
    // 设置接收超时避免永久阻塞。
    int timeout_ms = 10; // 0.01秒
    setReceiveTimeoutOption(imu_sub, timeout_ms);
    setReceiveTimeoutOption(lidar_sub, timeout_ms);
    // gnss_sub.setsockopt(ZMQ_RCVTIMEO, &timeout_ms, sizeof(timeout_ms));

    logi("A13Data init, lidar_endpoint: {}, lidar_topic: {}\n imu_endpoint: {}, imu_topic: {}", 
        lidar_endpoint, lidar_topic, imu_endpoint, imu_topic);
}

A13Data::~A13Data() {
    stop();
}

void A13Data::start() {
    bool expected = false;
    if (!running.compare_exchange_strong(expected, true)) {
        return;
    }
    logi("A13Data zmq subscribe started.");
    imu_thread = std::thread(&A13Data::imuListener, this);
    lidar_thread = std::thread(&A13Data::lidarListener, this);
}

void A13Data::stop() {
    bool expected = true;
    if (!running.compare_exchange_strong(expected, false)) {
        return;
    }

    if (imu_thread.joinable()) {
        imu_thread.join();
    }

    if (lidar_thread.joinable()) {
        lidar_thread.join();
    }

    imu_sub.close();
    lidar_sub.close();
    logi("A13Data zmq subscribe stopped.");
}

void A13Data::imuListener() {
    logi("IMU listener started.");

    int count = 0;
    auto last_time = std::chrono::steady_clock::now();
    bool window_started = false;

    while (running.load(std::memory_order_relaxed)) {
        try {
            zmq::message_t topic_msg;
            zmq::message_t data_msg;
            
            if (!imu_sub.recv(topic_msg, zmq::recv_flags::none)) continue;
            if (!imu_sub.recv(data_msg, zmq::recv_flags::none)) continue;
            
            mercuryslam::proto::ImuMsg imu_msg;
            if (!imu_msg.ParseFromArray(data_msg.data(), data_msg.size())) {
                // std::cerr << getLogPrefix() << "IMU: Failed to parse message" << std::endl;
                loge("IMU: Failed to parse message");
                continue;
            }

            count++;

            auto current_time = std::chrono::steady_clock::now();
            if (!window_started) {
                window_started = true;
                last_time = current_time;
            } else {
                const double elapsed_sec =
                    std::chrono::duration_cast<std::chrono::duration<double>>(current_time - last_time).count();
                if (elapsed_sec >= 5.0) { // 每5秒计算一次帧率
                    double fps = static_cast<double>(count) / elapsed_sec;
                    logi("IMU data rate: {:.2f} Hz, {} frames in {:.3f} s", fps, count, elapsed_sec);
                    count = 0;
                    last_time = current_time;
                }
            }

            double ts = imu_msg.header().stamp().seconds() + imu_msg.header().stamp().nanos() * 1e-9;
            ImuData imu;
            imu.acc << imu_msg.linear_acceleration().x(), imu_msg.linear_acceleration().y(), imu_msg.linear_acceleration().z();
            imu.gyr << imu_msg.angular_velocity().x(), imu_msg.angular_velocity().y(), imu_msg.angular_velocity().z();
            imu.ts = ts;
            addImuData(imu);

            if (last_imu_ts != 0.0 && ts - last_imu_ts > imu_interval) {
                logw("IMU data interval abnormal: {:.6f} s", ts - last_imu_ts);
            }
            last_imu_ts = ts;

        } catch (const zmq::error_t& e) {
            if (e.num() == ETERM) break; // Context终止
            loge("IMU ZMQ error: {}", e.what());
        } catch (const std::exception& e) {
            loge("IMU error: {}", e.what());
        }
    }

    logi("IMU listener stopped.");
}

void A13Data::lidarListener() {
    int count = 0;
    auto last_time = std::chrono::steady_clock::now();
    bool window_started = false;

    logi("LiDAR listener started.");
    while (running.load(std::memory_order_relaxed)) {
        try {
            zmq::message_t topic_msg;
            zmq::message_t data_msg;
            
            if (!lidar_sub.recv(topic_msg, zmq::recv_flags::none)) continue;
            if (!lidar_sub.recv(data_msg, zmq::recv_flags::none)) continue;
            
            mercuryslam::proto::LivoxCustomMsg lidar_msg;
            if (!lidar_msg.ParseFromArray(data_msg.data(), data_msg.size())) {
                loge("LiDAR: Failed to parse message");
                continue;
            }

            count++;

            auto current_time = std::chrono::steady_clock::now();
            if (!window_started) {
                window_started = true;
                last_time = current_time;
            } else {
                const double elapsed_sec =
                    std::chrono::duration_cast<std::chrono::duration<double>>(current_time - last_time).count();
                if (elapsed_sec >= 5.0) { // 每5秒计算一次帧率
                    double fps = static_cast<double>(count) / elapsed_sec;
                    logi("LiDAR data rate: {:.2f} Hz, {} frames in {:.3f} s", fps, count, elapsed_sec);
                    count = 0;
                    last_time = current_time;
                }
            }

            double start_ts = lidar_msg.header().stamp().seconds() + lidar_msg.header().stamp().nanos() * 1e-9;
            auto pointcloud = std::make_shared<PointCloud>();
            const auto& points = lidar_msg.points();
            const int filter_step = std::max(1, point_filter_num);
            pointcloud->reserve(points.size());
            
            // for (int i = 0; i < points.size(); i += filter_step) {
            //     Point p;
            //     p.x = points[i].x();
            //     p.y = points[i].y();
            //     p.z = points[i].z();
            //     double dist2 = p.x*p.x + p.y*p.y + p.z*p.z;
            //     if (dist2 >= blind_sqr) {
            //         p.intensity = points[i].reflectivity();
            //         p.time_offset = static_cast<float> (points[i].offset_time()) / 1e6;
            //         pointcloud->push_back(std::move(p));
            //     }
            // }

            for (int i = 0; i < points.size(); ++i) {
                if (IS_VALID_POINT(points[i]) && IS_NORMAL_POINT(points[i].tag())) {
                    Point p;
                    p.x = points[i].x();
                    p.y = points[i].y();
                    p.z = points[i].z();
                    double dist2 = p.x*p.x + p.y*p.y + p.z*p.z;
                    if (dist2 >= blind_sqr) {
                        p.intensity = points[i].reflectivity();
                        p.time_offset = static_cast<float> (points[i].offset_time()) / 1e6;
                        pointcloud->push_back(std::move(p));
                    }
                }
            }

            addPointCloudData(pointcloud, start_ts);

            if (last_lidar_ts != 0.0 && start_ts - last_lidar_ts > lidar_interval) {
                logw("LiDAR data interval abnormal: {:.6f} s", start_ts - last_lidar_ts);
            }
            last_lidar_ts = start_ts;

        } catch (const zmq::error_t& e) {
            if (e.num() == ETERM) break; // Context终止
            loge("LiDAR ZMQ error: {}", e.what());
        } catch (const std::exception& e) {
            loge("LiDAR error: {}", e.what());
        }
    }
    
    logi("LiDAR listener stopped.");
}

}
