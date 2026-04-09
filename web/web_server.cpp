#include "web_server.h"

#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <chrono>
#include <cmath>

#include "tools/logger.h"

using Feyman_lio::Point;
using Feyman_lio::PointCloud;
using Feyman_lio::PointCloudPtr;
using Feyman_lio::V3D;
using Feyman_lio::M3D;

namespace {

PointCloudPtr TransformCloudToWorld(const PointCloudPtr& cloud,
                                    const M3D& extR, const V3D& extT,
                                    const M3D& orientation,
                                    const V3D& position) {
    PointCloudPtr transformed = std::make_shared<PointCloud>();
    if (!cloud || cloud->empty()) {
        return transformed;
    }

    transformed->reserve(cloud->size());
    for (const auto& pt : *cloud) {
        V3D local(pt.x, pt.y, pt.z);
        V3D world = orientation * (extR * local + extT) + position;
        Point out = pt;
        out.x = static_cast<float>(world.x());
        out.y = static_cast<float>(world.y());
        out.z = static_cast<float>(world.z());
        transformed->push_back(out);
    }
    return transformed;
}

constexpr const char* kDefaultIndex = "/static/index.html";

}  // namespace

WebServer::WebServer(int port, const std::string& static_dir)
    : port_(port), static_dir_(static_dir), running_(false), server_sock_(-1), frame_counter_(0) {
    current_feats_down_world_ = std::make_shared<PointCloud>();
    current_feats_down_world_downsampled_ = std::make_shared<PointCloud>();
    current_position_ = V3D::Zero();
    trajectory_points_.reserve(10000); // Reserve space for 10k points initially
    lio_process_enabled_ = false;
    playback_control_enabled_ = false;
    playback_paused_ = false;
    playback_step_requested_ = false;
    last_update_time_ = 0;

    // Initialize session start time
    session_start_time_ = 0.0;

    // Initialize cumulative trajectory distance
    cumulative_trajectory_distance_ = 0.0;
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

    setLioProcessState(true);
}

void WebServer::stop() {
    if (!running_) return;
    
    running_ = false;
    
    // Close socket to unblock accept() call
    if (server_sock_ >= 0) {
        shutdown(server_sock_, SHUT_RDWR);
        close(server_sock_);
        server_sock_ = -1;
    }
    
    if (server_thread_.joinable()) {
        server_thread_.join();
    }
    
    logi("Web server stopped");
}

void WebServer::serverLoop() {
    // Set socket to non-blocking mode for proper shutdown
    int flags = fcntl(server_sock_, F_GETFL, 0);
    fcntl(server_sock_, F_SETFL, flags | O_NONBLOCK);
    
    while (running_) {
        struct sockaddr_in client_addr;
        socklen_t client_len = sizeof(client_addr);
        
        int client_sock = accept(server_sock_, (struct sockaddr*)&client_addr, &client_len);
        if (client_sock < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                // No pending connections, check if we should continue
                if (!running_) break;
                // Small sleep to prevent busy waiting
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }
            if (running_) {
                loge("Failed to accept client connection");
            }
            continue;
        }
        
        // Optimize TCP socket for low latency
        int flag = 1;
        setsockopt(client_sock, IPPROTO_TCP, TCP_NODELAY, (char*)&flag, sizeof(int));
        
        // Handle request in a separate thread for better performance
        // Support HTTP keep-alive by handling multiple requests per connection
        std::thread([this, client_sock]() {
            handleClientConnection(client_sock);
            close(client_sock);
        }).detach();
    }
}

// Handle multiple requests on a single connection (HTTP keep-alive)
void WebServer::handleClientConnection(int client_sock) {
    // Set socket timeout to prevent indefinite blocking
    struct timeval timeout;
    timeout.tv_sec = 5;   // 5 second timeout
    timeout.tv_usec = 0;
    setsockopt(client_sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    
    // Handle multiple requests on this connection
    int request_count = 0;
    const int MAX_REQUESTS_PER_CONNECTION = 1000;  // Limit to prevent resource exhaustion
    
    while (request_count < MAX_REQUESTS_PER_CONNECTION) {
        bool keep_alive = handleRequest(client_sock);
        request_count++;
        
        if (!keep_alive) {
            break;  // Client requested connection close
        }
    }
}

// Returns true if connection should be kept alive, false if it should be closed
bool WebServer::handleRequest(int client_sock) {
    char buffer[4096];
    int bytes_read = recv(client_sock, buffer, sizeof(buffer) - 1, 0);
    if (bytes_read <= 0) return false;
    
    buffer[bytes_read] = '\0';
    std::string request(buffer);
    
    // Parse HTTP request line
    std::istringstream iss(request);
    std::string method, path, version;
    iss >> method >> path >> version;
    
    // Check if client wants to keep connection alive
    bool client_wants_keepalive = (request.find("Connection: keep-alive") != std::string::npos);
    bool use_keepalive = client_wants_keepalive;
    
    std::string response;
    std::string content_type;
    
    if (method == "GET" || method == "POST") {
        if (path == "/" || path == "/static/index.html") {
            path = "/static/index.html";
        }

        if (path == "/api/processed") {
            // Serve processed point cloud and trajectory data as JSON
            std::string json_data = generateProcessedDataJson();
            content_type = "application/json";
            
            response = "HTTP/1.1 200 OK\r\n";
            response += "Content-Type: " + content_type + "\r\n";
            response += "Access-Control-Allow-Origin: *\r\n";
            response += "Content-Length: " + std::to_string(json_data.length()) + "\r\n";
            if (use_keepalive) {
                response += "Connection: keep-alive\r\n";
                response += "Keep-Alive: timeout=5, max=1000\r\n\r\n";
            } else {
                response += "Connection: close\r\n\r\n";
            }
            response += json_data;
        } else if (path == "/api/status") {
            // Serve system status
            std::string json_data = generateStatusJson();
            content_type = "application/json";
            
            response = "HTTP/1.1 200 OK\r\n";
            response += "Content-Type: " + content_type + "\r\n";
            response += "Access-Control-Allow-Origin: *\r\n";
            response += "Content-Length: " + std::to_string(json_data.length()) + "\r\n";
            if (use_keepalive) {
                response += "Connection: keep-alive\r\n";
                response += "Keep-Alive: timeout=5, max=1000\r\n\r\n";
            } else {
                response += "Connection: close\r\n\r\n";
            }
            response += json_data;
        } else if (path == "/api/system") {
            // Serve system resources (CPU and memory usage)
            std::string json_data = generateSystemResourcesJson();
            content_type = "application/json";
            
            response = "HTTP/1.1 200 OK\r\n";
            response += "Content-Type: " + content_type + "\r\n";
            response += "Access-Control-Allow-Origin: *\r\n";
            response += "Content-Length: " + std::to_string(json_data.length()) + "\r\n";
            if (use_keepalive) {
                response += "Connection: keep-alive\r\n";
                response += "Keep-Alive: timeout=5, max=1000\r\n\r\n";
            } else {
                response += "Connection: close\r\n\r\n";
            }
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
            if (use_keepalive) {
                response += "Connection: keep-alive\r\n";
                response += "Keep-Alive: timeout=5, max=1000\r\n\r\n";
            } else {
                response += "Connection: close\r\n\r\n";
            }
            response += json_data;
        } else if (path == "/api/playback/pause") {
            bool paused = togglePlaybackPaused();

            std::ostringstream json;
            json << "{\"playbackControlEnabled\":" << (isPlaybackControlEnabled() ? "true" : "false")
                 << ",\"paused\":" << (paused ? "true" : "false")
                 << ",\"stepPending\":" << (hasPlaybackStepRequest() ? "true" : "false") << "}";
            std::string json_data = json.str();
            content_type = "application/json";

            response = "HTTP/1.1 200 OK\r\n";
            response += "Content-Type: " + content_type + "\r\n";
            response += "Access-Control-Allow-Origin: *\r\n";
            response += "Content-Length: " + std::to_string(json_data.length()) + "\r\n";
            if (use_keepalive) {
                response += "Connection: keep-alive\r\n";
                response += "Keep-Alive: timeout=5, max=1000\r\n\r\n";
            } else {
                response += "Connection: close\r\n\r\n";
            }
            response += json_data;
        } else if (path == "/api/playback/step") {
            bool accepted = requestPlaybackStep();

            std::ostringstream json;
            json << "{\"playbackControlEnabled\":" << (isPlaybackControlEnabled() ? "true" : "false")
                 << ",\"paused\":" << (isPlaybackPaused() ? "true" : "false")
                 << ",\"stepPending\":" << (hasPlaybackStepRequest() ? "true" : "false")
                 << ",\"accepted\":" << (accepted ? "true" : "false") << "}";
            std::string json_data = json.str();
            content_type = "application/json";

            response = "HTTP/1.1 200 OK\r\n";
            response += "Content-Type: " + content_type + "\r\n";
            response += "Access-Control-Allow-Origin: *\r\n";
            response += "Content-Length: " + std::to_string(json_data.length()) + "\r\n";
            if (use_keepalive) {
                response += "Connection: keep-alive\r\n";
                response += "Keep-Alive: timeout=5, max=1000\r\n\r\n";
            } else {
                response += "Connection: close\r\n\r\n";
            }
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
                if (use_keepalive) {
                    response += "Connection: keep-alive\r\n";
                    response += "Keep-Alive: timeout=5, max=1000\r\n\r\n";
                } else {
                    response += "Connection: close\r\n\r\n";
                }
                response += file_content;
            } else {
                response = "HTTP/1.1 404 Not Found\r\n";
                response += "Content-Type: text/plain\r\n";
                response += "Content-Length: 9\r\n";
                if (use_keepalive) {
                    response += "Connection: keep-alive\r\n";
                    response += "Keep-Alive: timeout=5, max=1000\r\n\r\n";
                } else {
                    response += "Connection: close\r\n\r\n";
                }
                response += "Not Found";
            }
        }
    }
    
    send(client_sock, response.c_str(), response.length(), 0);
    return use_keepalive;  // Return whether to keep connection alive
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

void WebServer::setLioProcessState(bool should_run) {
    lio_process_enabled_ = should_run;
    if (should_run) {
        // Clear trajectory when starting new LIO session
        clearTrajectory();
        
        // Set session start time when starting LIO processing
        // Always use current system time for session start
        auto now = std::chrono::high_resolution_clock::now();
        auto duration = now.time_since_epoch();
        session_start_time_ = std::chrono::duration<double>(duration).count();
    }
    // Don't clear trajectory when stopping - keep visualization content
}

bool WebServer::getLioProcessState() const {
    return lio_process_enabled_.load();
}

void WebServer::setPlaybackControlEnabled(bool enabled) {
    playback_control_enabled_.store(enabled, std::memory_order_relaxed);
    if (!enabled) {
        playback_paused_.store(false, std::memory_order_relaxed);
        playback_step_requested_.store(false, std::memory_order_relaxed);
    }
}

bool WebServer::isPlaybackControlEnabled() const {
    return playback_control_enabled_.load(std::memory_order_relaxed);
}

void WebServer::setPlaybackPaused(bool paused) {
    if (!isPlaybackControlEnabled()) {
        playback_paused_.store(false, std::memory_order_relaxed);
        playback_step_requested_.store(false, std::memory_order_relaxed);
        return;
    }

    playback_paused_.store(paused, std::memory_order_relaxed);
    if (!paused) {
        playback_step_requested_.store(false, std::memory_order_relaxed);
    }
}

bool WebServer::isPlaybackPaused() const {
    return isPlaybackControlEnabled() && playback_paused_.load(std::memory_order_relaxed);
}

bool WebServer::togglePlaybackPaused() {
    if (!isPlaybackControlEnabled()) {
        return false;
    }

    const bool paused = !playback_paused_.load(std::memory_order_relaxed);
    setPlaybackPaused(paused);
    return paused;
}

bool WebServer::requestPlaybackStep() {
    if (!isPlaybackControlEnabled() || !isPlaybackPaused()) {
        return false;
    }

    playback_step_requested_.store(true, std::memory_order_relaxed);
    return true;
}

bool WebServer::hasPlaybackStepRequest() const {
    return isPlaybackControlEnabled() && playback_step_requested_.load(std::memory_order_relaxed);
}

bool WebServer::consumePlaybackStepRequest() {
    if (!isPlaybackControlEnabled()) {
        return false;
    }

    return playback_step_requested_.exchange(false, std::memory_order_relaxed);
}

void WebServer::clearTrajectory() {
    trajectory_points_.clear();
    cumulative_trajectory_distance_ = 0.0;
    frame_counter_ = 0;
}

void WebServer::updateGnssStatus(double timestamp, int satellites, float hrms, float vrms,
                          float hdop, float vdop, int pos_type, int pos_sol_status,
                          bool is_valid, bool is_fixed) {
    last_gnss_timestamp_ = timestamp;
    gnss_satellites_ = satellites;
    gnss_hrms_ = hrms;
    gnss_vrms_ = vrms;
    gnss_hdop_ = hdop;
    gnss_vdop_ = vdop;
    gnss_pos_type_ = pos_type;
    gnss_pos_sol_status_ = pos_sol_status;
    gnss_is_valid_ = is_valid;
    gnss_is_fixed_ = is_fixed;
    gnss_last_update_time_ = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count() / 1000.0;
}


std::string WebServer::generateStatusJson() {
    std::ostringstream json;
    json << std::fixed << std::setprecision(6);

    json << "{";
    json << "\"lioProcessing\": " << (lio_process_enabled_.load() ? "true" : "false") << ",";
    json << "\"playbackControlEnabled\": " << (isPlaybackControlEnabled() ? "true" : "false") << ",";
    json << "\"paused\": " << (isPlaybackPaused() ? "true" : "false") << ",";
    json << "\"stepPending\": " << (hasPlaybackStepRequest() ? "true" : "false") << ",";
    json << "\"frame\": " << frame_counter_ << ",";
    json << "\"lastUpdateTime\": " << last_update_time_ << ",";
    json << "\"trajectoryLength\": " << trajectory_points_.size() << ",";
    json << "\"webServerRunning\": true,";
    json << "\"gnssStatus\": {";
    json << "\"timestamp\": " << last_gnss_timestamp_ << ",";
    json << "\"satellites\": " << gnss_satellites_ << ",";
    json << "\"hrms\": " << gnss_hrms_ << ",";
    json << "\"vrms\": " << gnss_vrms_ << ",";
    json << "\"hdop\": " << gnss_hdop_ << ",";
    json << "\"vdop\": " << gnss_vdop_ << ",";
    json << "\"posType\": " << gnss_pos_type_ << ",";
    json << "\"posSolStatus\": " << gnss_pos_sol_status_ << ",";
    json << "\"isValid\": " << (gnss_is_valid_ ? "true" : "false") << ",";
    json << "\"isFixed\": " << (gnss_is_fixed_ ? "true" : "false") << ",";
    json << "\"lastUpdateTime\": " << gnss_last_update_time_;
    json << "}";
    json << "}";

    return json.str();
}

void WebServer::updateProcessedData(const PointCloudPtr& feats_down_world,
                                    const PointCloudPtr& feats_down_world_downsampled,
                                    const V3D& current_position,
                                    const M3D& current_orientation,
                                    const M3D& extR, const V3D& extT,
                                    double start_ts, double end_ts) {
    std::lock_guard<std::mutex> lock(processed_data_mutex_);

    current_feats_down_world_ = TransformCloudToWorld(feats_down_world, extR, extT, current_orientation, current_position);
    if (feats_down_world_downsampled && !feats_down_world_downsampled->empty()) {
        current_feats_down_world_downsampled_ =
            TransformCloudToWorld(feats_down_world_downsampled, extR, extT, current_orientation, current_position);
    } else {
        current_feats_down_world_downsampled_ = current_feats_down_world_;
    }
    current_start_ts_ = start_ts;
    current_end_ts_ = end_ts;
    current_position_ = current_position;
    current_orientation_ = current_orientation;
    frame_counter_++;
    last_update_time_ = start_ts;

    // Add current position to trajectory and update cumulative distance
    if (!trajectory_points_.empty()) {
        const auto& last_position = trajectory_points_.back();
        double dx = current_position.x() - last_position.x();
        double dy = current_position.y() - last_position.y();
        double dz = current_position.z() - last_position.z();
        double segment_distance = std::sqrt(dx*dx + dy*dy + dz*dz);
        cumulative_trajectory_distance_ += segment_distance;
    }
    trajectory_points_.push_back(current_position);
}

void WebServer::updateProcessingTime(double cur_time_consu, double cur_time_icp, double cur_time_map_inre)
{
    cur_time_consu_ = cur_time_consu;
    cur_time_icp_ = cur_time_icp;
    cur_time_map_inre_ = cur_time_map_inre;
}

void WebServer::updateSystemResources(double cpu_usage_percent, size_t memory_used_bytes, size_t memory_total_bytes,
                                      double max_cpu_usage_percent, size_t max_memory_used_bytes)
{
    std::lock_guard<std::mutex> lock(system_resource_mutex_);
    cpu_usage_percent_ = cpu_usage_percent;
    memory_used_bytes_ = memory_used_bytes;
    memory_total_bytes_ = memory_total_bytes;
    max_cpu_usage_percent_ = max_cpu_usage_percent;
    max_memory_used_bytes_ = max_memory_used_bytes;
}


std::string WebServer::generateProcessedDataJson() {
    std::lock_guard<std::mutex> lock(processed_data_mutex_);
    
    std::ostringstream json;
    json << std::fixed << std::setprecision(6);
    
    json << "{";
    json << "\"frame\": " << frame_counter_ << ",";
    json << "\"timestamp\": " << current_start_ts_ << ",";
    json << "\"duration\": " << (current_end_ts_ - current_start_ts_) << ",";
    json << "\"pointCount\": " << current_feats_down_world_->size() << ",";
    json << "\"pointCountDownsampled\": " << current_feats_down_world_downsampled_->size() << ",";
    json << "\"currentPosition\": [" << current_position_.x() << "," << current_position_.y() << "," << current_position_.z() << "],";
    json << "\"currentOrientation\": [";
    json << "[" << current_orientation_(0,0) << "," << current_orientation_(0,1) << "," << current_orientation_(0,2) << "],";
    json << "[" << current_orientation_(1,0) << "," << current_orientation_(1,1) << "," << current_orientation_(1,2) << "],";
    json << "[" << current_orientation_(2,0) << "," << current_orientation_(2,1) << "," << current_orientation_(2,2) << "]";
    json << "],";

    // Dense processed point cloud (feats_down_world)
    json << "\"points\": [";
    for (size_t i = 0; i < current_feats_down_world_->size(); ++i) {
        const auto& point = current_feats_down_world_->at(i);
        if (i > 0) json << ",";
        json << "[" << point.x << "," << point.y << "," << point.z << "," << static_cast<int>(point.intensity) << "]";
    }
    json << "],";

    // Downsampled point cloud
    json << "\"pointsDownsampled\": [";
    for (size_t i = 0; i < current_feats_down_world_downsampled_->size(); ++i) {
        const auto& point = current_feats_down_world_downsampled_->at(i);
        if (i > 0) json << ",";
        json << "[" << point.x << "," << point.y << "," << point.z << "," << static_cast<int>(point.intensity) << "]";
    }
    json << "],";

    // Trajectory points
    json << "\"trajectory\": [";
    for (size_t i = 0; i < trajectory_points_.size(); ++i) {
        const auto& pos = trajectory_points_[i];
        if (i > 0) json << ",";
        json << "[" << pos.x() << "," << pos.y() << "," << pos.z() << "]";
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

std::string WebServer::generateSystemResourcesJson() {
    std::ostringstream json;
    json << std::fixed << std::setprecision(1);

    double cpu_usage_percent = -1.0;
    size_t memory_used_bytes = 0;
    size_t memory_total_bytes = 0;
    double max_cpu_usage_percent = -1.0;
    size_t max_memory_used_bytes = 0;
    {
        std::lock_guard<std::mutex> lock(system_resource_mutex_);
        cpu_usage_percent = cpu_usage_percent_;
        memory_used_bytes = memory_used_bytes_;
        memory_total_bytes = memory_total_bytes_;
        max_cpu_usage_percent = max_cpu_usage_percent_;
        max_memory_used_bytes = max_memory_used_bytes_;
    }

    // Calculate session duration and get trajectory distance
    double session_duration = 0.0;
    double trajectory_distance = 0.0;
    
    {
        // Use pre-calculated cumulative distance
        trajectory_distance = cumulative_trajectory_distance_;
        
        if (lio_process_enabled_.load() && session_start_time_ > 0.0) {
            // Always use current system time for session duration calculation
            auto now = std::chrono::high_resolution_clock::now();
            auto duration = now.time_since_epoch();
            double current_time = std::chrono::duration<double>(duration).count();
            session_duration = current_time - session_start_time_;
        }
    }

    json << "{";

    if (cpu_usage_percent >= 0) {
        json << "\"cpuUsage\": " << cpu_usage_percent;
    } else {
        json << "\"cpuUsage\": null";
    }

    json << ",";
    if (max_cpu_usage_percent >= 0) {
        json << "\"cpuUsageMax\": " << max_cpu_usage_percent;
    } else {
        json << "\"cpuUsageMax\": null";
    }

    json << ",";

    if (memory_total_bytes > 0) {
        json << "\"memoryUsage\": {";
        json << "\"used\": " << memory_used_bytes << ",";
        json << "\"total\": " << memory_total_bytes;
        json << "}";
    } else {
        json << "\"memoryUsage\": null";
    }

    json << ",";
    if (max_memory_used_bytes > 0) {
        json << "\"memoryUsageMax\": " << max_memory_used_bytes;
    } else {
        json << "\"memoryUsageMax\": null";
    }

    json << ",";
    json << "\"sessionDuration\": " << session_duration << ",";
    json << "\"trajectoryLength\": " << trajectory_distance << ",";
    
    json << std::fixed << std::setprecision(3);
    json << "\"timing\": {";
    json << "\"current\": " << cur_time_consu_ << ",";
    json << "\"icp\": " << cur_time_icp_ << ",";
    json << "\"mapIncrement\": " << cur_time_map_inre_;
    json << "}";
    
    json << "}";
    
    return json.str();
}
