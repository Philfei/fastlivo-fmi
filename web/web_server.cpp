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
    last_update_time_ = 0;

    // Initialize CPU monitoring
    last_total_cpu_time_ = 0;
    last_idle_cpu_time_ = 0;
    cpu_initialized_ = false;

    // Initialize session start time
    session_start_time_ = 0.0;

    // Initialize cumulative trajectory distance
    cumulative_trajectory_distance_ = 0.0;

    // Initialize keyframe UTM tracking
    latest_keyframe_utm_ = V3D::Zero();
    latest_keyframe_utm_zone_ = 0;
    latest_keyframe_utm_northp_ = true;
    latest_keyframe_utm_timestamp_ = 0.0;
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
        } else if (path == "/api/graph") {
            // Serve backend graph data
            std::string json_data = generateGraphDataJson();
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
        } else if (path == "/api/keyframe-utm") {
            // Serve latest keyframe UTM coordinate
            std::string json_data = generateKeyframeUtmJson();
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
        } else if (path == "/api/store-keyframe-utm") {
            // Store the latest keyframe UTM coordinate
            size_t stored_count = 0;
            {
                std::lock_guard<std::mutex> lock(keyframe_utm_mutex_);
                if (latest_keyframe_utm_timestamp_ > 0.0) {
                    StoredKeyframeUtm stored;
                    stored.pos = latest_keyframe_pos_;
                    stored.blh = latest_keyframe_blh_;
                    stored.utm = latest_keyframe_utm_;
                    stored.zone = latest_keyframe_utm_zone_;
                    stored.northp = latest_keyframe_utm_northp_;
                    stored.timestamp = latest_keyframe_utm_timestamp_;
                    stored_keyframe_utms_.push_back(stored);
                }
                stored_count = stored_keyframe_utms_.size();
            }
            
            std::ostringstream json;
            json << "{\"success\":true,\"stored_count\":" << stored_count << "}";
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
        } else if (path == "/api/stored-keyframes") {
            // Serve list of stored keyframe UTM coordinates as JSON
            std::string json_data = generateStoredKeyframesJson();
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
        } else if (path == "/api/download-keyframes") {
            // Serve list of stored keyframe UTM coordinates as CSV
            std::string csv_data = generateStoredKeyframesCsv();
            content_type = "text/csv";
            
            response = "HTTP/1.1 200 OK\r\n";
            response += "Content-Type: " + content_type + "\r\n";
            response += "Content-Disposition: attachment; filename=\"keyframe_utm_coordinates.csv\"\r\n";
            response += "Access-Control-Allow-Origin: *\r\n";
            response += "Content-Length: " + std::to_string(csv_data.length()) + "\r\n";
            if (use_keepalive) {
                response += "Connection: keep-alive\r\n";
                response += "Keep-Alive: timeout=5, max=1000\r\n\r\n";
            } else {
                response += "Connection: close\r\n\r\n";
            }
            response += csv_data;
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

void WebServer::updateLatestKeyframeUtm(const V3D& pos, const V3D& utm, const V3D& blh, int zone, bool northp, double timestamp) {
    std::lock_guard<std::mutex> lock(keyframe_utm_mutex_);
    latest_keyframe_pos_ = pos;
    latest_keyframe_blh_ = blh;
    latest_keyframe_utm_ = utm;
    latest_keyframe_utm_zone_ = zone;
    latest_keyframe_utm_northp_ = northp;
    latest_keyframe_utm_timestamp_ = timestamp;
}

std::string WebServer::generateStatusJson() {
    std::ostringstream json;
    json << std::fixed << std::setprecision(6);

    json << "{";
    json << "\"lioProcessing\": " << (lio_process_enabled_.load() ? "true" : "false") << ",";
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

std::string WebServer::generateGraphDataJson() {
    std::ostringstream json;
    json << std::fixed << std::setprecision(6);
    
    json << "{";
    
    // Graph statistics
    json << "\"statistics\": {";
    json << "\"numVertices\": " << backend_num_vertices_ << ",";
    json << "\"numOdometryEdges\": " << backend_num_odometry_edges_ << ",";
    json << "\"numGnssEdges\": " << backend_num_gnss_edges_ << ",";
    json << "\"numLoopClosureEdges\": " << backend_num_loop_closure_edges_ << ",";
    json << "\"lastChi2\": " << backend_last_chi2_ << ",";
    json << "\"lastIterations\": " << backend_last_iterations_;
    json << "},";
    
    // Vertices (poses)
    json << "\"vertices\": [";
    for (size_t i = 0; i < backend_vertices_.size(); ++i) {
        if (i > 0) json << ",";
        const auto& pose = backend_vertices_[i];
        json << "{";
        json << "\"id\": " << i << ",";
        json << "\"position\": [" << pose.translation().x() << "," 
             << pose.translation().y() << "," << pose.translation().z() << "],";
        
        // Convert rotation matrix to quaternion for easier handling
        Eigen::Quaterniond q(pose.rotation());
        json << "\"orientation\": [" << q.w() << "," << q.x() << "," 
             << q.y() << "," << q.z() << "]";
        json << "}";
    }
    json << "],";
    
    // Odometry edges
    json << "\"odometryEdges\": [";
    for (size_t i = 0; i < backend_odometry_edges_.size(); ++i) {
        if (i > 0) json << ",";
        const auto& edge = backend_odometry_edges_[i];
        json << "{\"from\": " << edge.first << ", \"to\": " << edge.second << "}";
    }
    json << "],";
    
    // GNSS edges
    json << "\"gnssEdges\": [";
    for (size_t i = 0; i < backend_gnss_edges_.size(); ++i) {
        if (i > 0) json << ",";
        const auto& edge = backend_gnss_edges_[i];
        json << "{";
        json << "\"vertexId\": " << edge.first << ",";
        json << "\"gnssPosition\": [" << edge.second.x() << "," 
             << edge.second.y() << "," << edge.second.z() << "]";
        json << "}";
    }
    json << "],";
    
    // Loop closure edges
    json << "\"loopClosureEdges\": [";
    for (size_t i = 0; i < backend_loop_closure_edges_.size(); ++i) {
        if (i > 0) json << ",";
        const auto& edge = backend_loop_closure_edges_[i];
        json << "{\"from\": " << edge.first << ", \"to\": " << edge.second << "}";
    }
    json << "]";
    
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

void WebServer::updateBackendGraphData(const std::vector<Eigen::Isometry3d>& vertices,
                                      const std::vector<std::pair<int, int>>& odometry_edges,
                                      const std::vector<std::pair<int, V3D>>& gnss_edges,
                                      const std::vector<std::pair<int, int>>& loop_closure_edges)
{
    backend_vertices_ = vertices;
    backend_odometry_edges_ = odometry_edges;
    backend_gnss_edges_ = gnss_edges;
    backend_loop_closure_edges_ = loop_closure_edges;
}

void WebServer::updateBackendGraphStats(int num_vertices, int num_odometry_edges, 
                                       int num_gnss_edges, int num_loop_closure_edges,
                                       double last_chi2, int last_iterations)
{
    backend_num_vertices_ = num_vertices;
    backend_num_odometry_edges_ = num_odometry_edges;
    backend_num_gnss_edges_ = num_gnss_edges;
    backend_num_loop_closure_edges_ = num_loop_closure_edges;
    backend_last_chi2_ = last_chi2;
    backend_last_iterations_ = last_iterations;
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

double WebServer::getCpuUsage() {
    std::ifstream file("/proc/stat");
    if (!file.is_open()) {
        return -1.0; // Error reading CPU stats
    }
    
    std::string line;
    std::getline(file, line);
    file.close();
    
    // Parse the first line which contains overall CPU stats
    // Format: cpu user nice system idle iowait irq softirq steal guest guest_nice
    std::istringstream iss(line);
    std::string cpu_label;
    unsigned long long user, nice, system, idle, iowait, irq, softirq, steal, guest, guest_nice;
    
    iss >> cpu_label >> user >> nice >> system >> idle >> iowait >> irq >> softirq >> steal >> guest >> guest_nice;
    
    // Calculate total and idle time
    unsigned long long total_time = user + nice + system + idle + iowait + irq + softirq + steal + guest + guest_nice;
    unsigned long long idle_time = idle + iowait;
    
    if (!cpu_initialized_) {
        // First measurement, just store values
        last_total_cpu_time_ = total_time;
        last_idle_cpu_time_ = idle_time;
        cpu_initialized_ = true;
        return 0.0; // Return 0 for first measurement
    }
    
    // Calculate differences
    unsigned long long total_diff = total_time - last_total_cpu_time_;
    unsigned long long idle_diff = idle_time - last_idle_cpu_time_;
    
    // Update last values
    last_total_cpu_time_ = total_time;
    last_idle_cpu_time_ = idle_time;
    
    // Calculate CPU usage percentage
    if (total_diff == 0) {
        return 0.0;
    }
    
    double cpu_usage = 100.0 * (1.0 - (double)idle_diff / (double)total_diff);
    return std::max(0.0, std::min(100.0, cpu_usage)); // Clamp between 0 and 100
}

void WebServer::getMemoryUsage(size_t& used_bytes, size_t& total_bytes) {
    used_bytes = 0;
    total_bytes = 0;
    
    std::ifstream file("/proc/meminfo");
    if (!file.is_open()) {
        return; // Error reading memory stats
    }
    
    std::string line;
    size_t mem_total = 0, mem_free = 0, mem_available = 0, buffers = 0, cached = 0;
    
    while (std::getline(file, line)) {
        std::istringstream iss(line);
        std::string key;
        size_t value;
        std::string unit;
        
        iss >> key >> value >> unit;
        
        if (key == "MemTotal:") {
            mem_total = value * 1024; // Convert kB to bytes
        } else if (key == "MemFree:") {
            mem_free = value * 1024;
        } else if (key == "MemAvailable:") {
            mem_available = value * 1024;
        } else if (key == "Buffers:") {
            buffers = value * 1024;
        } else if (key == "Cached:") {
            cached = value * 1024;
        }
    }
    file.close();
    
    total_bytes = mem_total;
    
    // Use MemAvailable if available (more accurate), otherwise calculate
    if (mem_available > 0) {
        used_bytes = mem_total - mem_available;
    } else {
        // Fallback calculation: used = total - free - buffers - cached
        used_bytes = mem_total - mem_free - buffers - cached;
    }
    
    // Ensure used doesn't exceed total
    used_bytes = std::min(used_bytes, total_bytes);
}

void WebServer::resetIoTracking() {
    io_initialized_ = false;
    last_io_read_bytes_ = 0;
    last_io_write_bytes_ = 0;
    last_io_sample_time_ = 0.0;
}

void WebServer::resetMemoryInteractionTracking() {
    memory_interaction_initialized_ = false;
    last_memory_interaction_total_bytes_ = 0;
    last_memory_interaction_sample_time_ = 0.0;
}

bool WebServer::updateMemoryInteractionSample(uint64_t total_bytes, double now_seconds, double& rate_bps) {
    if (!memory_interaction_initialized_) {
        last_memory_interaction_total_bytes_ = total_bytes;
        last_memory_interaction_sample_time_ = now_seconds;
        memory_interaction_initialized_ = true;
        return false;
    }

    double delta_t = now_seconds - last_memory_interaction_sample_time_;
    if (delta_t <= 0.0) {
        last_memory_interaction_total_bytes_ = total_bytes;
        last_memory_interaction_sample_time_ = now_seconds;
        return false;
    }

    uint64_t diff = (total_bytes >= last_memory_interaction_total_bytes_) ?
                    (total_bytes - last_memory_interaction_total_bytes_) : 0;
    rate_bps = static_cast<double>(diff) / delta_t;

    last_memory_interaction_total_bytes_ = total_bytes;
    last_memory_interaction_sample_time_ = now_seconds;
    return true;
}

bool WebServer::updateIoSample(uint64_t read_total_bytes, uint64_t write_total_bytes,
                               double now_seconds, double& read_bps, double& write_bps) {
    if (!io_initialized_) {
        last_io_read_bytes_ = read_total_bytes;
        last_io_write_bytes_ = write_total_bytes;
        last_io_sample_time_ = now_seconds;
        io_initialized_ = true;
        return false;
    }

    double delta_t = now_seconds - last_io_sample_time_;
    if (delta_t <= 0.0) {
        last_io_sample_time_ = now_seconds;
        last_io_read_bytes_ = read_total_bytes;
        last_io_write_bytes_ = write_total_bytes;
        return false;
    }

    uint64_t read_diff = (read_total_bytes >= last_io_read_bytes_) ?
                         (read_total_bytes - last_io_read_bytes_) : 0;
    uint64_t write_diff = (write_total_bytes >= last_io_write_bytes_) ?
                          (write_total_bytes - last_io_write_bytes_) : 0;

    read_bps = static_cast<double>(read_diff) / delta_t;
    write_bps = static_cast<double>(write_diff) / delta_t;

    last_io_sample_time_ = now_seconds;
    last_io_read_bytes_ = read_total_bytes;
    last_io_write_bytes_ = write_total_bytes;
    return true;
}

bool WebServer::shouldSkipDiskstatsDevice(const std::string& name) const {
    return name.rfind("loop", 0) == 0 ||
           name.rfind("ram", 0) == 0;
}

WebServer::IoCollectionStatus WebServer::collectIoFromProcSelf(double& read_bps, double& write_bps) {
    std::ifstream file("/proc/self/io");
    if (!file.is_open()) {
        return IoCollectionStatus::Unsupported;
    }

    uint64_t read_bytes = 0;
    uint64_t write_bytes = 0;
    std::string line;
    while (std::getline(file, line)) {
        std::istringstream iss(line);
        std::string key;
        uint64_t value = 0;
        if (!(iss >> key >> value)) {
            continue;
        }
        if (!key.empty() && key.back() == ':') {
            key.pop_back();
        }
        if (key == "read_bytes") {
            read_bytes = value;
        } else if (key == "write_bytes") {
            write_bytes = value;
        }
    }
    file.close();

    const double now = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();

    if (!updateIoSample(read_bytes, write_bytes, now, read_bps, write_bps)) {
        return IoCollectionStatus::NoDataYet;
    }
    return IoCollectionStatus::Success;
}

WebServer::IoCollectionStatus WebServer::collectIoFromDiskstats(double& read_bps, double& write_bps) {
    std::ifstream file("/proc/diskstats");
    if (!file.is_open()) {
        return IoCollectionStatus::Unsupported;
    }

    uint64_t total_read_sectors = 0;
    uint64_t total_write_sectors = 0;
    bool has_data = false;
    std::string line;
    while (std::getline(file, line)) {
        std::istringstream iss(line);
        uint64_t major = 0, minor = 0;
        std::string device;
        uint64_t reads_completed = 0, reads_merged = 0, read_sectors = 0, read_ms = 0;
        uint64_t writes_completed = 0, writes_merged = 0, write_sectors = 0, write_ms = 0;
        uint64_t ios_in_progress = 0, time_io_ms = 0, weighted_time_io_ms = 0;
        if (!(iss >> major >> minor >> device >> reads_completed >> reads_merged >> read_sectors >> read_ms
              >> writes_completed >> writes_merged >> write_sectors >> write_ms
              >> ios_in_progress >> time_io_ms >> weighted_time_io_ms)) {
            continue;
        }

        if (shouldSkipDiskstatsDevice(device)) {
            continue;
        }

        total_read_sectors += read_sectors;
        total_write_sectors += write_sectors;
        has_data = true;
    }
    file.close();

    if (!has_data) {
        return IoCollectionStatus::Unsupported;
    }

    constexpr uint64_t kSectorBytes = 512ULL;
    uint64_t total_read_bytes = total_read_sectors * kSectorBytes;
    uint64_t total_write_bytes = total_write_sectors * kSectorBytes;

    const double now = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();

    if (!updateIoSample(total_read_bytes, total_write_bytes, now, read_bps, write_bps)) {
        return IoCollectionStatus::NoDataYet;
    }
    return IoCollectionStatus::Success;
}

bool WebServer::getIoThroughput(double& read_bps, double& write_bps) {
    read_bps = 0.0;
    write_bps = 0.0;

    if (io_stats_source_ == IoStatsSource::ProcSelf) {
        auto status = collectIoFromProcSelf(read_bps, write_bps);
        if (status == IoCollectionStatus::Success) {
            return true;
        }
        if (status == IoCollectionStatus::NoDataYet) {
            return false;
        }
        io_stats_source_ = IoStatsSource::None;
        resetIoTracking();
    }

    if (io_stats_source_ == IoStatsSource::Diskstats) {
        auto status = collectIoFromDiskstats(read_bps, write_bps);
        if (status == IoCollectionStatus::Success) {
            return true;
        }
        if (status == IoCollectionStatus::NoDataYet) {
            return false;
        }
        io_stats_source_ = IoStatsSource::None;
        resetIoTracking();
    }

    resetIoTracking();
    auto proc_status = collectIoFromProcSelf(read_bps, write_bps);
    if (proc_status != IoCollectionStatus::Unsupported) {
        io_stats_source_ = IoStatsSource::ProcSelf;
        return proc_status == IoCollectionStatus::Success;
    }

    resetIoTracking();
    auto disk_status = collectIoFromDiskstats(read_bps, write_bps);
    if (disk_status != IoCollectionStatus::Unsupported) {
        io_stats_source_ = IoStatsSource::Diskstats;
        return disk_status == IoCollectionStatus::Success;
    }

    return false;
}

WebServer::MemoryRateCollectionStatus WebServer::collectProcessMemoryInteraction(double& rate_bps) {
    std::ifstream file("/proc/self/stat");
    if (!file.is_open()) {
        return MemoryRateCollectionStatus::Unsupported;
    }

    std::string line;
    std::getline(file, line);
    file.close();

    size_t end_pos = line.find(')');
    if (end_pos == std::string::npos || end_pos + 2 >= line.size()) {
        return MemoryRateCollectionStatus::Unsupported;
    }

    std::string after = line.substr(end_pos + 2);
    std::istringstream iss(after);
    char state;
    if (!(iss >> state)) {
        return MemoryRateCollectionStatus::Unsupported;
    }

    unsigned long long value = 0;
    for (int i = 0; i < 6; ++i) {
        if (!(iss >> value)) {
            return MemoryRateCollectionStatus::Unsupported;
        }
    }

    unsigned long long minflt = 0, cminflt = 0, majflt = 0, cmajflt = 0;
    if (!(iss >> minflt >> cminflt >> majflt >> cmajflt)) {
        return MemoryRateCollectionStatus::Unsupported;
    }

    uint64_t total_faults = static_cast<uint64_t>(minflt) + static_cast<uint64_t>(majflt);
    const uint64_t page_size = static_cast<uint64_t>(sysconf(_SC_PAGESIZE));
    uint64_t total_bytes = total_faults * page_size;

    const double now = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();

    if (!updateMemoryInteractionSample(total_bytes, now, rate_bps)) {
        return MemoryRateCollectionStatus::NoDataYet;
    }

    return MemoryRateCollectionStatus::Success;
}

WebServer::MemoryRateCollectionStatus WebServer::collectSystemMemoryInteraction(double& rate_bps) {
    std::ifstream file("/proc/vmstat");
    if (!file.is_open()) {
        return MemoryRateCollectionStatus::Unsupported;
    }

    uint64_t pgpgin = 0;
    uint64_t pgpgout = 0;
    bool has_in = false, has_out = false;
    std::string line;
    while (std::getline(file, line)) {
        std::istringstream iss(line);
        std::string key;
        uint64_t value = 0;
        if (!(iss >> key >> value)) {
            continue;
        }
        if (key == "pgpgin") {
            pgpgin = value;
            has_in = true;
        } else if (key == "pgpgout") {
            pgpgout = value;
            has_out = true;
        }
    }
    file.close();

    if (!has_in && !has_out) {
        return MemoryRateCollectionStatus::Unsupported;
    }

    uint64_t total_bytes = (pgpgin + pgpgout) * 1024ULL;
    const double now = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();

    if (!updateMemoryInteractionSample(total_bytes, now, rate_bps)) {
        return MemoryRateCollectionStatus::NoDataYet;
    }

    return MemoryRateCollectionStatus::Success;
}

bool WebServer::getMemoryInteractionRate(double& rate_bps) {
    rate_bps = 0.0;

    auto attemptSource = [this, &rate_bps](MemoryRateSource source) -> MemoryRateCollectionStatus {
        switch (source) {
            case MemoryRateSource::ProcessFaults:
                memory_interaction_process_scope_ = true;
                return collectProcessMemoryInteraction(rate_bps);
            case MemoryRateSource::SystemFaults:
                memory_interaction_process_scope_ = false;
                return collectSystemMemoryInteraction(rate_bps);
            default:
                break;
        }
        return MemoryRateCollectionStatus::Unsupported;
    };

    if (memory_rate_source_ == MemoryRateSource::ProcessFaults) {
        auto status = attemptSource(MemoryRateSource::ProcessFaults);
        if (status == MemoryRateCollectionStatus::Success) {
            return true;
        }
        if (status == MemoryRateCollectionStatus::NoDataYet) {
            return false;
        }
        memory_rate_source_ = MemoryRateSource::None;
        resetMemoryInteractionTracking();
    }

    if (memory_rate_source_ == MemoryRateSource::SystemFaults) {
        auto status = attemptSource(MemoryRateSource::SystemFaults);
        if (status == MemoryRateCollectionStatus::Success) {
            return true;
        }
        if (status == MemoryRateCollectionStatus::NoDataYet) {
            return false;
        }
        memory_rate_source_ = MemoryRateSource::None;
        resetMemoryInteractionTracking();
    }

    resetMemoryInteractionTracking();
    auto process_status = attemptSource(MemoryRateSource::ProcessFaults);
    if (process_status != MemoryRateCollectionStatus::Unsupported) {
        memory_rate_source_ = MemoryRateSource::ProcessFaults;
        return process_status == MemoryRateCollectionStatus::Success;
    }

    resetMemoryInteractionTracking();
    auto system_status = attemptSource(MemoryRateSource::SystemFaults);
    if (system_status != MemoryRateCollectionStatus::Unsupported) {
        memory_rate_source_ = MemoryRateSource::SystemFaults;
        return system_status == MemoryRateCollectionStatus::Success;
    }

    memory_rate_source_ = MemoryRateSource::None;
    memory_interaction_process_scope_ = true;
    return false;
}

std::string WebServer::generateSystemResourcesJson() {
    std::ostringstream json;
    json << std::fixed << std::setprecision(1);

    // Get CPU usage
    double cpu_usage = getCpuUsage();

    // Get memory usage
    size_t used_memory, total_memory;
    getMemoryUsage(used_memory, total_memory);

    // Get IO throughput for this process
    double io_read_speed = 0.0;
    double io_write_speed = 0.0;
    bool io_sample_valid = getIoThroughput(io_read_speed, io_write_speed);

    // Get memory interaction rate (prefer process scope)
    double memory_interaction_rate = 0.0;
    bool memory_interaction_valid = getMemoryInteractionRate(memory_interaction_rate);
    bool memory_interaction_process_scope = memory_interaction_process_scope_;

    // Update aggregated resource stats every 5 seconds
    double cpu_avg_snapshot = 0.0;
    double cpu_max_snapshot = 0.0;
    bool cpu_stats_ready = false;
    double memory_avg_snapshot = 0.0;
    size_t memory_max_snapshot = 0;
    bool memory_stats_ready = false;
    double io_avg_read_snapshot = 0.0;
    double io_avg_write_snapshot = 0.0;
    double io_max_read_snapshot = 0.0;
    double io_max_write_snapshot = 0.0;
    bool io_stats_ready = false;
    double memory_interaction_avg_snapshot = 0.0;
    double memory_interaction_max_snapshot = 0.0;
    bool memory_interaction_stats_ready = false;
    bool memory_interaction_stats_process_scope = resource_stats_memory_interaction_process_scope_;

    {
        std::lock_guard<std::mutex> lock(resource_stats_mutex_);
        const double now_seconds = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count();

        if (!resource_stats_snapshot_initialized_) {
            resource_stats_last_snapshot_time_ = now_seconds;
            resource_stats_snapshot_initialized_ = true;
        }

        const bool cpu_sample_valid = cpu_usage >= 0.0;
        const bool memory_sample_valid = total_memory > 0;
        const bool io_stats_valid = io_sample_valid;
        const bool memory_interaction_sample_valid = memory_interaction_valid;

        if (cpu_sample_valid) {
            resource_stats_cpu_total_sum_ += cpu_usage;
            resource_stats_cpu_total_count_ += 1;
            resource_stats_cpu_total_max_ = std::max(resource_stats_cpu_total_max_, cpu_usage);
        }

        if (memory_sample_valid) {
            resource_stats_memory_total_sum_ += static_cast<double>(used_memory);
            resource_stats_memory_total_count_ += 1;
            resource_stats_memory_total_max_ = std::max(resource_stats_memory_total_max_, used_memory);
        }

        if (io_stats_valid) {
            resource_stats_io_read_total_sum_ += io_read_speed;
            resource_stats_io_write_total_sum_ += io_write_speed;
            resource_stats_io_sample_count_ += 1;
            resource_stats_io_read_max_ = std::max(resource_stats_io_read_max_, io_read_speed);
            resource_stats_io_write_max_ = std::max(resource_stats_io_write_max_, io_write_speed);
        }

        if (memory_interaction_sample_valid) {
            resource_stats_memory_interaction_total_sum_ += memory_interaction_rate;
            resource_stats_memory_interaction_count_ += 1;
            resource_stats_memory_interaction_max_ = std::max(resource_stats_memory_interaction_max_, memory_interaction_rate);
            resource_stats_memory_interaction_process_scope_ = memory_interaction_process_scope;
        }

        if (now_seconds - resource_stats_last_snapshot_time_ >= resource_stats_snapshot_interval_seconds_) {
            if (resource_stats_cpu_total_count_ > 0) {
                resource_stats_cpu_avg_latest_ = resource_stats_cpu_total_sum_ / resource_stats_cpu_total_count_;
                resource_stats_cpu_max_latest_ = resource_stats_cpu_total_max_;
                resource_stats_cpu_available_ = true;
            } else {
                resource_stats_cpu_available_ = false;
            }

            if (resource_stats_memory_total_count_ > 0) {
                resource_stats_memory_avg_latest_ = resource_stats_memory_total_sum_ / resource_stats_memory_total_count_;
                resource_stats_memory_max_latest_ = resource_stats_memory_total_max_;
                resource_stats_memory_available_ = true;
            } else {
                resource_stats_memory_available_ = false;
            }

            if (resource_stats_io_sample_count_ > 0) {
                resource_stats_io_read_avg_latest_ = resource_stats_io_read_total_sum_ / resource_stats_io_sample_count_;
                resource_stats_io_write_avg_latest_ = resource_stats_io_write_total_sum_ / resource_stats_io_sample_count_;
                resource_stats_io_read_max_latest_ = resource_stats_io_read_max_;
                resource_stats_io_write_max_latest_ = resource_stats_io_write_max_;
                resource_stats_io_available_ = true;
            } else {
                resource_stats_io_available_ = false;
            }

            if (resource_stats_memory_interaction_count_ > 0) {
                resource_stats_memory_interaction_avg_latest_ = resource_stats_memory_interaction_total_sum_ /
                    resource_stats_memory_interaction_count_;
                resource_stats_memory_interaction_max_latest_ = resource_stats_memory_interaction_max_;
                resource_stats_memory_interaction_available_ = true;
            } else {
                resource_stats_memory_interaction_available_ = false;
            }

            resource_stats_last_snapshot_time_ = now_seconds;
        }

        cpu_avg_snapshot = resource_stats_cpu_avg_latest_;
        cpu_max_snapshot = resource_stats_cpu_max_latest_;
        cpu_stats_ready = resource_stats_cpu_available_;
        memory_avg_snapshot = resource_stats_memory_avg_latest_;
        memory_max_snapshot = resource_stats_memory_max_latest_;
        memory_stats_ready = resource_stats_memory_available_;
        io_avg_read_snapshot = resource_stats_io_read_avg_latest_;
        io_avg_write_snapshot = resource_stats_io_write_avg_latest_;
        io_max_read_snapshot = resource_stats_io_read_max_latest_;
        io_max_write_snapshot = resource_stats_io_write_max_latest_;
        io_stats_ready = resource_stats_io_available_;
        memory_interaction_avg_snapshot = resource_stats_memory_interaction_avg_latest_;
        memory_interaction_max_snapshot = resource_stats_memory_interaction_max_latest_;
        memory_interaction_stats_ready = resource_stats_memory_interaction_available_;
        memory_interaction_stats_process_scope = resource_stats_memory_interaction_process_scope_;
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

    if (cpu_usage >= 0) {
        json << "\"cpuUsage\": " << cpu_usage;
    } else {
        json << "\"cpuUsage\": null";
    }

    json << ",";

    if (cpu_stats_ready) {
        json << "\"cpuStats\": {";
        json << "\"average\": " << std::fixed << std::setprecision(1) << cpu_avg_snapshot << ",";
        json << "\"max\": " << std::fixed << std::setprecision(1) << cpu_max_snapshot << ",";
        json << "\"updateIntervalSeconds\": " << resource_stats_snapshot_interval_seconds_;
        json << "}";
    } else {
        json << "\"cpuStats\": null";
    }

    json << ",";

    if (total_memory > 0) {
        json << "\"memoryUsage\": {";
        json << "\"used\": " << used_memory << ",";
        json << "\"total\": " << total_memory;
        json << "}";
    } else {
        json << "\"memoryUsage\": null";
    }

    json << ",";

    if (memory_stats_ready) {
        json << "\"memoryStats\": {";
        json << "\"averageUsed\": " << static_cast<size_t>(memory_avg_snapshot) << ",";
        json << "\"maxUsed\": " << memory_max_snapshot << ",";
        json << "\"updateIntervalSeconds\": " << resource_stats_snapshot_interval_seconds_;
        json << "}";
    } else {
        json << "\"memoryStats\": null";
    }

    json << ",";

    if (io_sample_valid) {
        json << "\"ioUsage\": {";
        json << "\"readBps\": " << io_read_speed << ",";
        json << "\"writeBps\": " << io_write_speed;
        json << "}";
    } else {
        json << "\"ioUsage\": null";
    }

    json << ",";

    if (io_stats_ready) {
        json << "\"ioStats\": {";
        json << "\"averageReadBps\": " << io_avg_read_snapshot << ",";
        json << "\"averageWriteBps\": " << io_avg_write_snapshot << ",";
        json << "\"maxReadBps\": " << io_max_read_snapshot << ",";
        json << "\"maxWriteBps\": " << io_max_write_snapshot << ",";
        json << "\"updateIntervalSeconds\": " << resource_stats_snapshot_interval_seconds_;
        json << "}";
    } else {
        json << "\"ioStats\": null";
    }

    json << ",";

    if (memory_interaction_valid) {
        json << "\"memoryInteraction\": {";
        json << "\"rate\": " << memory_interaction_rate << ",";
        json << "\"processScope\": " << (memory_interaction_process_scope ? "true" : "false") << "}";
    } else {
        json << "\"memoryInteraction\": null";
    }

    json << ",";

    if (memory_interaction_stats_ready) {
        json << "\"memoryInteractionStats\": {";
        json << "\"average\": " << memory_interaction_avg_snapshot << ",";
        json << "\"max\": " << memory_interaction_max_snapshot << ",";
        json << "\"processScope\": " << (memory_interaction_stats_process_scope ? "true" : "false") << ",";
        json << "\"updateIntervalSeconds\": " << resource_stats_snapshot_interval_seconds_;
        json << "}";
    } else {
        json << "\"memoryInteractionStats\": null";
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
    
    json << "}"; // 这个闭合大括号之前被注释掉了，现在恢复
    
    return json.str();
}

std::string WebServer::generateKeyframeUtmJson() {
    std::lock_guard<std::mutex> lock(keyframe_utm_mutex_);
    
    std::ostringstream json;
    json << std::fixed << std::setprecision(6);
    
    json << "{";
    json << "\"available\": " << (latest_keyframe_utm_timestamp_ > 0.0 ? "true" : "false") << ",";
    if (latest_keyframe_utm_timestamp_ > 0.0) {
        json << "\"pos\": [" << latest_keyframe_pos_.x() << "," << latest_keyframe_pos_.y() << "," << latest_keyframe_pos_.z() << "],";
        json << "\"utm\": [" << latest_keyframe_utm_.x() << "," << latest_keyframe_utm_.y() << "," << latest_keyframe_utm_.z() << "],";
        json << "\"zone\": " << latest_keyframe_utm_zone_ << ",";
        json << "\"northp\": " << (latest_keyframe_utm_northp_ ? "true" : "false") << ",";
        json << "\"timestamp\": " << latest_keyframe_utm_timestamp_;
    } else {
        json << "\"pos\": null,";
        json << "\"utm\": null,";
        json << "\"zone\": 0,";
        json << "\"northp\": true,";
        json << "\"timestamp\": 0.0";
    }
    json << "}";
    
    return json.str();
}

std::string WebServer::generateStoredKeyframesJson() {
    std::lock_guard<std::mutex> lock(keyframe_utm_mutex_);
    
    std::ostringstream json;
    json << std::fixed << std::setprecision(6);
    
    json << "{";
    json << "\"count\": " << stored_keyframe_utms_.size() << ",";
    json << "\"keyframes\": [";
    for (size_t i = 0; i < stored_keyframe_utms_.size(); ++i) {
        if (i > 0) json << ",";
        const auto& kf = stored_keyframe_utms_[i];
        json << "{";
        json << "\"index\": " << i << ",";
        json << "\"pos\": [" << kf.pos.x() << "," << kf.pos.y() << "," << kf.pos.z() << "],";
        json << "\"utm\": [" << kf.utm.x() << "," << kf.utm.y() << "," << kf.utm.z() << "],";
        json << "\"blh\": [" << kf.blh.x() << "," << kf.blh.y() << "," << kf.blh.z() << "],";
        json << "\"zone\": " << kf.zone << ",";
        json << "\"northp\": " << (kf.northp ? "true" : "false") << ",";
        json << "\"timestamp\": " << kf.timestamp;
        json << "}";
    }
    json << "]";
    json << "}";
    
    return json.str();
}

std::string WebServer::generateStoredKeyframesCsv() {
    std::lock_guard<std::mutex> lock(keyframe_utm_mutex_);
    
    std::ostringstream csv;
    
    // CSV header
    csv << "Index,X,Y,Z,Latitude,Longitude,Height,UTM_Easting,UTM_Northing,Timestamp,Zone,Northp\n";
    
    // CSV data
    for (size_t i = 0; i < stored_keyframe_utms_.size(); ++i) {
        const auto& kf = stored_keyframe_utms_[i];
        csv << i << ",";
        csv << std::fixed << std::setprecision(9);
        csv << kf.pos.x() << ",";
        csv << kf.pos.y() << ",";
        csv << kf.pos.z() << ",";
        csv << kf.blh.x() << ",";
        csv << kf.blh.y() << ",";
        csv << std::fixed << std::setprecision(3);
        csv << kf.blh.z() << ",";
        csv << kf.utm.x() << ",";
        csv << kf.utm.y() << ",";
        csv << kf.timestamp << ",";
        csv << kf.zone << ",";
        csv << (kf.northp ? "true" : "false") << "\n";
    }
    
    return csv.str();
}
