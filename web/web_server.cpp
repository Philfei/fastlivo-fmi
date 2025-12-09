#include "web_server.h"
#include "tools/logger.h"

#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <fcntl.h>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <iomanip>

namespace Feyman_lio {

WebServer::WebServer(int port, const std::string& static_dir) 
    : port_(port), static_dir_(static_dir), running_(false), server_sock_(-1), frame_counter_(0) {
    current_pointcloud_ = std::make_shared<PointCloud>();
    current_feats_down_world_ = std::make_shared<PointCloud>();
    current_position_ = V3D::Zero();
    trajectory_points_.reserve(MAX_TRAJECTORY_POINTS);
    // lio_process_enabled_ = false;
    lio_process_enabled_ = true;
    last_update_time_ = 0;
}

WebServer::~WebServer() {
    stop();
}

void WebServer::start() {
    if (running_) return;

    // Create socket
    server_sock_ = socket(AF_INET, SOCK_STREAM, 0);
    if (server_sock_ < 0) {
        loge("Failed to create socket");
        return;
    }

    // Set socket options
    int opt = 1;
    setsockopt(server_sock_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    // Bind socket
    struct sockaddr_in addr;
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(port_);

    if (bind(server_sock_, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        loge("Failed to bind socket to port {}", port_);
        close(server_sock_);
        return;
    }

    // Listen
    if (listen(server_sock_, 10) < 0) {
        loge("Failed to listen on socket");
        close(server_sock_);
        return;
    }

    running_ = true;
    server_thread_ = std::thread(&WebServer::serverLoop, this);
    
    logi("Web server started on port {}", port_);
    logi("Visualization available at: http://localhost:{}", port_);
}

void WebServer::stop() {
    if (!running_) return;
    
    running_ = false;
    
    if (server_sock_ >= 0) {
        close(server_sock_);
        server_sock_ = -1;
    }
    
    if (server_thread_.joinable()) {
        server_thread_.join();
    }
    
    logi("Web server stopped");
}

void WebServer::updatePointCloud(const PointCloudPtr& pointcloud, 
                                 const std::vector<ImuData, Eigen::aligned_allocator<ImuData>>& imu_data,
                                 double start_ts, double end_ts) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    if (pointcloud) {
        // Deep copy the point cloud
        current_pointcloud_ = std::make_shared<PointCloud>(*pointcloud);
    } else {
        current_pointcloud_ = std::make_shared<PointCloud>();
    }
    current_imu_data_ = imu_data;
    current_start_ts_ = start_ts;
    current_end_ts_ = end_ts;
    frame_counter_++;
}

void WebServer::serverLoop() {
    while (running_) {
        struct sockaddr_in client_addr;
        socklen_t client_len = sizeof(client_addr);
        
        int client_sock = accept(server_sock_, (struct sockaddr*)&client_addr, &client_len);
        if (client_sock < 0) {
            if (running_) {
                loge("Failed to accept client connection");
            }
            continue;
        }
        
        // Handle request in a separate thread for better performance
        std::thread([this, client_sock]() {
            handleRequest(client_sock);
            close(client_sock);
        }).detach();
    }
}

void WebServer::handleRequest(int client_sock) {
    char buffer[4096];
    int bytes_read = recv(client_sock, buffer, sizeof(buffer) - 1, 0);
    if (bytes_read <= 0) return;
    
    buffer[bytes_read] = '\0';
    std::string request(buffer);
    
    // Parse HTTP request line
    std::istringstream iss(request);
    std::string method, path, version;
    iss >> method >> path >> version;
    
    std::string response;
    std::string content_type;
    
    if (method == "GET") {
        if (path == "/" || path == "/index.html") {
            path = "/index.html";
        }
        
        if (path == "/api/pointcloud") {
            // Serve raw point cloud data as JSON
            std::string json_data = generatePointCloudJson();
            content_type = "application/json";
            
            response = "HTTP/1.1 200 OK\r\n";
            response += "Content-Type: " + content_type + "\r\n";
            response += "Access-Control-Allow-Origin: *\r\n";
            response += "Content-Length: " + std::to_string(json_data.length()) + "\r\n";
            response += "Connection: close\r\n\r\n";
            response += json_data;
        } else if (path == "/api/processed") {
            // Serve processed point cloud and trajectory data as JSON
            std::string json_data = generateProcessedDataJson();
            content_type = "application/json";
            
            response = "HTTP/1.1 200 OK\r\n";
            response += "Content-Type: " + content_type + "\r\n";
            response += "Access-Control-Allow-Origin: *\r\n";
            response += "Content-Length: " + std::to_string(json_data.length()) + "\r\n";
            response += "Connection: close\r\n\r\n";
            response += json_data;
        } else if (path == "/api/status") {
            // Serve system status
            std::string json_data = generateStatusJson();
            content_type = "application/json";
            
            response = "HTTP/1.1 200 OK\r\n";
            response += "Content-Type: " + content_type + "\r\n";
            response += "Access-Control-Allow-Origin: *\r\n";
            response += "Content-Length: " + std::to_string(json_data.length()) + "\r\n";
            response += "Connection: close\r\n\r\n";
            response += json_data;
        } else if (path == "/api/toggle") {
            // Toggle LIO process state
            bool current_state = getLioProcessState();
            setLioProcessState(!current_state);
            
            std::string status = !current_state ? "started" : "stopped";
            std::string message = !current_state ? "LIO process started" : "LIO process stopped";
            
            std::ostringstream json;
            json << "{\"status\":\"" << status << "\",\"message\":\"" << message << "\",\"running\":" << (!current_state ? "true" : "false") << "}";
            std::string json_data = json.str();
            content_type = "application/json";
            
            response = "HTTP/1.1 200 OK\r\n";
            response += "Content-Type: " + content_type + "\r\n";
            response += "Access-Control-Allow-Origin: *\r\n";
            response += "Content-Length: " + std::to_string(json_data.length()) + "\r\n";
            response += "Connection: close\r\n\r\n";
            response += json_data;
        } else {
            // Serve static files
            std::string filepath = static_dir_ + path;
            std::string file_content = readFile(filepath);
            
            if (!file_content.empty()) {
                content_type = getContentType(filepath);
                response = "HTTP/1.1 200 OK\r\n";
                response += "Content-Type: " + content_type + "\r\n";
                response += "Content-Length: " + std::to_string(file_content.length()) + "\r\n";
                response += "Connection: close\r\n\r\n";
                response += file_content;
            } else {
                response = "HTTP/1.1 404 Not Found\r\n";
                response += "Content-Type: text/plain\r\n";
                response += "Content-Length: 9\r\n";
                response += "Connection: close\r\n\r\n";
                response += "Not Found";
            }
        }
    }
    
    send(client_sock, response.c_str(), response.length(), 0);
}

std::string WebServer::readFile(const std::string& filepath) {
    std::ifstream file(filepath, std::ios::binary);
    if (!file.is_open()) {
        return "";
    }
    
    std::ostringstream oss;
    oss << file.rdbuf();
    return oss.str();
}

std::string WebServer::generatePointCloudJson() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    std::ostringstream json;
    json << std::fixed << std::setprecision(6);
    
    json << "{";
    json << "\"frame\": " << frame_counter_ << ",";
    json << "\"timestamp\": " << current_start_ts_ << ",";
    json << "\"duration\": " << (current_end_ts_ - current_start_ts_) << ",";
    json << "\"pointCount\": " << (current_pointcloud_ ? current_pointcloud_->size() : 0) << ",";
    json << "\"points\": [";
    
    if (current_pointcloud_) {
        for (size_t i = 0; i < current_pointcloud_->size(); ++i) {
            const auto& point = (*current_pointcloud_)[i];
            if (i > 0) json << ",";
            json << "[" << point.pos[0] << "," << point.pos[1] << "," << point.pos[2] << "," << static_cast<int>(point.intensity) << "]";
        }
    }
    
    json << "],";
    json << "\"imuData\": [";
    
    for (size_t i = 0; i < current_imu_data_.size(); ++i) {
        const auto& imu = current_imu_data_[i];
        if (i > 0) json << ",";
        json << "{";
        json << "\"ts\": " << imu.ts << ",";
        json << "\"acc\": [" << imu.acc.x() << "," << imu.acc.y() << "," << imu.acc.z() << "],";
        json << "\"gyr\": [" << imu.gyr.x() << "," << imu.gyr.y() << "," << imu.gyr.z() << "]";
        json << "}";
    }
    
    json << "]";
    json << "}";
    
    return json.str();
}

void WebServer::setLioProcessState(bool should_run) {
    lio_process_enabled_ = should_run;
    if (!should_run) {
        // Clear trajectory when stopping
        clearTrajectory();
    }
}

bool WebServer::getLioProcessState() const {
    return lio_process_enabled_.load();
}

void WebServer::clearTrajectory() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    trajectory_points_.clear();
    frame_counter_ = 0;
}

std::string WebServer::generateStatusJson() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    std::ostringstream json;
    json << std::fixed << std::setprecision(6);
    
    json << "{";
    json << "\"lioProcessing\": " << (lio_process_enabled_.load() ? "true" : "false") << ",";
    json << "\"frame\": " << frame_counter_ << ",";
    json << "\"lastUpdateTime\": " << last_update_time_ << ",";
    json << "\"trajectoryLength\": " << trajectory_points_.size() << ",";
    json << "\"webServerRunning\": true";
    json << "}";
    
    return json.str();
}

void WebServer::updateProcessedData(const PointCloudPtr& feats_down_world,
                                    const V3D& current_position,
                                    const std::vector<ImuData, Eigen::aligned_allocator<ImuData>>& imu_data,
                                    double start_ts, double end_ts) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Deep copy the processed point cloud
    if (feats_down_world) {
        current_feats_down_world_ = std::make_shared<PointCloud>(*feats_down_world);
    } else {
        current_feats_down_world_ = std::make_shared<PointCloud>();
    }
    current_imu_data_ = imu_data;
    current_start_ts_ = start_ts;
    current_end_ts_ = end_ts;
    current_position_ = current_position;
    frame_counter_++;
    last_update_time_ = start_ts;
    
    // Add current position to trajectory
    trajectory_points_.push_back(current_position);
    
    // Keep trajectory size manageable
    if (trajectory_points_.size() > MAX_TRAJECTORY_POINTS) {
        trajectory_points_.erase(trajectory_points_.begin(), 
                               trajectory_points_.begin() + (trajectory_points_.size() - MAX_TRAJECTORY_POINTS));
    }
}

std::string WebServer::generateProcessedDataJson() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    std::ostringstream json;
    json << std::fixed << std::setprecision(6);
    
    json << "{";
    json << "\"frame\": " << frame_counter_ << ",";
    json << "\"timestamp\": " << current_start_ts_ << ",";
    json << "\"duration\": " << (current_end_ts_ - current_start_ts_) << ",";
    json << "\"pointCount\": " << (current_feats_down_world_ ? current_feats_down_world_->size() : 0) << ",";
    json << "\"currentPosition\": [" << current_position_.x() << "," << current_position_.y() << "," << current_position_.z() << "],";
    
    // Processed point cloud (feats_down_world)
    json << "\"points\": [";
    if (current_feats_down_world_) {
        for (size_t i = 0; i < current_feats_down_world_->size(); ++i) {
            const auto& point = (*current_feats_down_world_)[i];
            if (i > 0) json << ",";
            json << "[" << point.pos[0] << "," << point.pos[1] << "," << point.pos[2] << "," << static_cast<int>(point.intensity) << "]";
        }
    }
    json << "],";
    
    // Trajectory points
    json << "\"trajectory\": [";
    for (size_t i = 0; i < trajectory_points_.size(); ++i) {
        const auto& pos = trajectory_points_[i];
        if (i > 0) json << ",";
        json << "[" << pos.x() << "," << pos.y() << "," << pos.z() << "]";
    }
    json << "],";
    
    // IMU data
    json << "\"imuData\": [";
    for (size_t i = 0; i < current_imu_data_.size(); ++i) {
        const auto& imu = current_imu_data_[i];
        if (i > 0) json << ",";
        json << "{";
        json << "\"ts\": " << imu.ts << ",";
        json << "\"acc\": [" << imu.acc.x() << "," << imu.acc.y() << "," << imu.acc.z() << "],";
        json << "\"gyr\": [" << imu.gyr.x() << "," << imu.gyr.y() << "," << imu.gyr.z() << "]";
        json << "}";
    }
    
    json << "]";
    json << "}";
    
    return json.str();
}

std::string WebServer::getContentType(const std::string& filepath) {
    std::string ext = filepath.substr(filepath.find_last_of('.') + 1);
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
    
    if (ext == "html") return "text/html";
    if (ext == "css") return "text/css";
    if (ext == "js") return "application/javascript";
    if (ext == "json") return "application/json";
    if (ext == "png") return "image/png";
    if (ext == "jpg" || ext == "jpeg") return "image/jpeg";
    
    return "text/plain";
}

} // namespace Feyman_lio
