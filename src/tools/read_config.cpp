#include "read_config.h"
#include "logger.h"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

std::string Trim(const std::string& s) {
    size_t start = 0;
    while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start]))) {
        ++start;
    }
    size_t end = s.size();
    while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) {
        --end;
    }
    return s.substr(start, end - start);
}

std::string RemoveInlineComment(const std::string& s) {
    const size_t pos = s.find('#');
    if (pos == std::string::npos) {
        return s;
    }
    return s.substr(0, pos);
}

std::string StripQuotes(const std::string& s) {
    if (s.size() >= 2 &&
        ((s.front() == '"' && s.back() == '"') || (s.front() == '\'' && s.back() == '\''))) {
        return s.substr(1, s.size() - 2);
    }
    return s;
}

bool ParseBool(std::string value, bool& out) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    if (value == "true" || value == "1") {
        out = true;
        return true;
    }
    if (value == "false" || value == "0") {
        out = false;
        return true;
    }
    return false;
}

bool ParseInt(const std::string& value, int& out) {
    try {
        out = std::stoi(value);
        return true;
    } catch (...) {
        return false;
    }
}

bool ParseDouble(const std::string& value, double& out) {
    try {
        out = std::stod(value);
        return true;
    } catch (...) {
        return false;
    }
}

template <typename T, typename Parser>
bool ParseList(const std::string& value, std::vector<T>& out, Parser parser) {
    std::string body = Trim(value);
    if (body.empty()) {
        return false;
    }

    if (body.front() == '[' && body.back() == ']') {
        body = body.substr(1, body.size() - 2);
    }

    std::stringstream ss(body);
    std::string item;
    out.clear();

    while (std::getline(ss, item, ',')) {
        std::string token = Trim(item);
        if (token.empty()) {
            continue;
        }
        T parsed{};
        if (!parser(token, parsed)) {
            return false;
        }
        out.push_back(parsed);
    }

    return !out.empty();
}

bool GetValue(const std::unordered_map<std::string, std::string>& kv,
              const std::string& key,
              std::string& value) {
    auto it = kv.find(key);
    if (it == kv.end()) {
        return false;
    }
    value = StripQuotes(it->second);
    return true;
}

bool RequireString(const std::unordered_map<std::string, std::string>& kv,
                   const std::string& key,
                   std::string& out) {
    if (!GetValue(kv, key, out)) {
        std::cerr << "Missing config key: " << key << std::endl;
        return false;
    }
    return true;
}

bool RequireInt(const std::unordered_map<std::string, std::string>& kv,
                const std::string& key,
                int& out) {
    std::string value;
    if (!GetValue(kv, key, value)) {
        std::cerr << "Missing config key: " << key << std::endl;
        return false;
    }
    if (!ParseInt(value, out)) {
        std::cerr << "Invalid int for key: " << key << std::endl;
        return false;
    }
    return true;
}

bool RequireDouble(const std::unordered_map<std::string, std::string>& kv,
                   const std::string& key,
                   double& out) {
    std::string value;
    if (!GetValue(kv, key, value)) {
        std::cerr << "Missing config key: " << key << std::endl;
        return false;
    }
    if (!ParseDouble(value, out)) {
        std::cerr << "Invalid double for key: " << key << std::endl;
        return false;
    }
    return true;
}

bool RequireBool(const std::unordered_map<std::string, std::string>& kv,
                 const std::string& key,
                 bool& out) {
    std::string value;
    if (!GetValue(kv, key, value)) {
        std::cerr << "Missing config key: " << key << std::endl;
        return false;
    }
    if (!ParseBool(value, out)) {
        std::cerr << "Invalid bool for key: " << key << std::endl;
        return false;
    }
    return true;
}

bool RequireDoubleList(const std::unordered_map<std::string, std::string>& kv,
                       const std::string& key,
                       std::vector<double>& out) {
    std::string value;
    if (!GetValue(kv, key, value)) {
        std::cerr << "Missing config key: " << key << std::endl;
        return false;
    }
    if (!ParseList<double>(value, out, ParseDouble)) {
        std::cerr << "Invalid double list for key: " << key << std::endl;
        return false;
    }
    return true;
}

bool RequireIntList(const std::unordered_map<std::string, std::string>& kv,
                    const std::string& key,
                    std::vector<int>& out) {
    std::string value;
    if (!GetValue(kv, key, value)) {
        std::cerr << "Missing config key: " << key << std::endl;
        return false;
    }
    if (!ParseList<int>(value, out, ParseInt)) {
        std::cerr << "Invalid int list for key: " << key << std::endl;
        return false;
    }
    return true;
}

}  // namespace

namespace Feyman_lio {

bool ReadConfig(const std::string& config_path, LioConfig& config) {
    std::ifstream fin(config_path);
    if (!fin.is_open()) {
        std::cerr << "Failed to open config file: " << config_path << std::endl;
        return false;
    }

    config.traj_save_path.clear();
    config.log_save_path.clear();
    config.pcd_path.clear();
    config.save_pcd_en = false;

    std::unordered_map<std::string, std::string> kv;
    std::string section;
    std::string pending_key;
    std::string pending_value;
    std::string line;
    while (std::getline(fin, line)) {
        const std::string no_comment = RemoveInlineComment(line);
        std::string trimmed = Trim(no_comment);
        if (trimmed.empty()) {
            continue;
        }

        if (!pending_key.empty()) {
            if (trimmed.back() == ':' && trimmed.find(' ') == std::string::npos) {
                std::cerr << "Unterminated list for key: " << pending_key << std::endl;
                kv[pending_key] = pending_value;
                pending_key.clear();
                pending_value.clear();
                section = trimmed.substr(0, trimmed.size() - 1);
                continue;
            }
            pending_value += " ";
            pending_value += trimmed;
            if (pending_value.find(']') != std::string::npos) {
                kv[pending_key] = pending_value;
                pending_key.clear();
                pending_value.clear();
            }
            continue;
        }

        if (trimmed.back() == ':' && trimmed.find(' ') == std::string::npos) {
            section = trimmed.substr(0, trimmed.size() - 1);
            continue;
        }

        const size_t colon_pos = trimmed.find(':');
        if (colon_pos == std::string::npos) {
            continue;
        }

        std::string key = Trim(trimmed.substr(0, colon_pos));
        std::string value = Trim(trimmed.substr(colon_pos + 1));
        const std::string full_key = section.empty() ? key : section + "." + key;
        if (value.find('[') != std::string::npos && value.find(']') == std::string::npos) {
            pending_key = full_key;
            pending_value = value;
            continue;
        }
        kv[full_key] = value;
    }
    if (!pending_key.empty()) {
        std::cerr << "Unterminated list for key: " << pending_key << std::endl;
        kv[pending_key] = pending_value;
    }

    bool ok = true;

    ok &= RequireString(kv, "zmq_setting.zmq_lidar_endpoint", config.zmq_lidar_endpoint);
    ok &= RequireString(kv, "zmq_setting.zmq_imu_endpoint", config.zmq_imu_endpoint);
    ok &= RequireString(kv, "zmq_setting.zmq_gnss_endpoint", config.zmq_gnss_endpoint);
    ok &= RequireString(kv, "zmq_setting.zmq_image_endpoint", config.zmq_image_endpoint);
    ok &= RequireString(kv, "zmq_setting.zmq_lidar_topic", config.zmq_lidar_topic);
    ok &= RequireString(kv, "zmq_setting.zmq_imu_topic", config.zmq_imu_topic);
    ok &= RequireString(kv, "zmq_setting.zmq_gnss_topic", config.zmq_gnss_topic);
    ok &= RequireString(kv, "zmq_setting.zmq_image_topic", config.zmq_image_topic);
    // fps setting, for log only
    ok &= RequireDouble(kv, "zmq_setting.zmq_lidar_fps", config.zmq_lidar_fps);
    ok &= RequireDouble(kv, "zmq_setting.zmq_imu_fps", config.zmq_imu_fps);
    ok &= RequireDouble(kv, "zmq_setting.zmq_gnss_fps", config.zmq_gnss_fps);
    ok &= RequireDouble(kv, "zmq_setting.zmq_image_fps", config.zmq_image_fps);

    // init info setting
    ok &= RequireBool(kv, "init_info.init_from_prior", config.init_from_prior);
    ok &= RequireDoubleList(kv, "init_info.init_pos", config.init_pos);
    if (!ok) {
        config.init_pos = {0.0, 0.0, 0.0};
        ok = true;
    }
    ok &= RequireDoubleList(kv, "init_info.init_quat", config.init_quat);
    if (!ok) {
        config.init_quat = {0.0, 0.0, 0.0, 1.0};
        ok = true;
    }
    ok &= RequireDoubleList(kv, "init_info.init_ba", config.init_ba);
    if (!ok) {
        config.init_ba = {0.0, 0.0, 0.0};
        ok = true;
    }
    ok &= RequireDoubleList(kv, "init_info.init_bg", config.init_bg);
    if (!ok) {
        config.init_bg = {0.0, 0.0, 0.0};
        ok = true;
    }

    ok &= RequireDoubleList(kv, "extrin_calib.extrinT", config.extrinT);
    ok &= RequireDoubleList(kv, "extrin_calib.extrinR", config.extrinR);

    ok &= RequireInt(kv, "preprocess.point_filter_num", config.point_filter_num);
    ok &= RequireDouble(kv, "preprocess.filter_size_surf", config.filter_size_surf);
    ok &= RequireInt(kv, "preprocess.downsample_point_min", config.downsample_point_min);
    ok &= RequireInt(kv, "preprocess.downsample_point_max", config.downsample_point_max);
    ok &= RequireInt(kv, "preprocess.scan_line", config.scan_line);
    ok &= RequireDouble(kv, "preprocess.blind", config.blind);

    std::string imu_init_value;
    std::string imu_init_key;
    if (GetValue(kv, "imu.imu_init_frame", imu_init_value)) {
        imu_init_key = "imu.imu_init_frame";
    } else if (GetValue(kv, "imu.imu_int_frame", imu_init_value)) {
        imu_init_key = "imu.imu_int_frame";
    }
    if (!imu_init_key.empty()) {
        if (!ParseInt(imu_init_value, config.imu_init_frame)) {
            std::cerr << "Invalid int for key: " << imu_init_key << std::endl;
            ok = false;
        }
    } else {
        std::cerr << "Missing config key: imu.imu_init_frame" << std::endl;
        ok = false;
    }
    ok &= RequireDouble(kv, "imu.acc_cov", config.acc_cov);
    ok &= RequireDouble(kv, "imu.gyr_cov", config.gyr_cov);
    ok &= RequireDouble(kv, "imu.b_acc_cov", config.b_acc_cov);
    ok &= RequireDouble(kv, "imu.b_gyr_cov", config.b_gyr_cov);

    ok &= RequireInt(kv, "lio.max_iterations", config.max_iterations);
    ok &= RequireDouble(kv, "lio.dept_err", config.dept_err);
    ok &= RequireDouble(kv, "lio.beam_err", config.beam_err);
    ok &= RequireDouble(kv, "lio.min_eigen_value", config.min_eigen_value);
    ok &= RequireDouble(kv, "lio.voxel_size", config.voxel_size);
    ok &= RequireInt(kv, "lio.max_layer", config.max_layer);
    ok &= RequireInt(kv, "lio.max_points_num", config.max_points_num);
    ok &= RequireIntList(kv, "lio.layer_init_num", config.layer_init_num);
    ok &= RequireDouble(kv, "lio.sigma_num", config.sigma_num);

    ok &= RequireBool(kv, "local_map.map_sliding_en", config.map_sliding_en);
    ok &= RequireDouble(kv, "local_map.half_map_size", config.half_map_size);
    ok &= RequireDouble(kv, "local_map.sliding_thresh", config.sliding_thresh);

    std::string tmp;
    if (GetValue(kv, "save.traj_save_path", tmp)) {
        config.traj_save_path = tmp;
    }
    if (GetValue(kv, "save.log_save_path", tmp)) {
        config.log_save_path = tmp;
    }
    if (GetValue(kv, "save.pcd_save_path", tmp)) {
        config.pcd_path = tmp;
    }
    if (GetValue(kv, "save.pcd_save_en", tmp)) {
        if (!ParseBool(tmp, config.save_pcd_en)) {
            std::cerr << "Invalid bool for key: save.pcd_save_en" << std::endl;
            ok = false;
        }
    }
    ok &= RequireBool(kv, "save.pcd_save_all_frame", config.pcd_save_all_frame);
    ok &= RequireBool(kv, "save.save_state_en", config.save_state_en);
    ok &= RequireString(kv, "save.save_state_path", config.save_state_path);
    ok &= RequireBool(kv, "save.save_condation_num_en", config.save_condation_num_en);
    ok &= RequireString(kv, "save.save_condation_num_path", config.save_condation_num_path);

    return ok;
}

void LogConfig(const LioConfig& config) {
    auto vec_to_str = [](const auto& vec) {
        std::ostringstream oss;
        oss << "[";
        for (size_t i = 0; i < vec.size(); ++i) {
            oss << vec[i];
            if (i + 1 < vec.size()) {
                oss << ", ";
            }
        }
        oss << "]";
        return oss.str();
    };

    logi("zmq_setting:");
    logi("  zmq_lidar_endpoint: {}", config.zmq_lidar_endpoint);
    logi("  zmq_imu_endpoint: {}", config.zmq_imu_endpoint);
    logi("  zmq_gnss_endpoint: {}", config.zmq_gnss_endpoint);
    logi("  zmq_image_endpoint: {}", config.zmq_image_endpoint);
    logi("  zmq_lidar_topic: {}", config.zmq_lidar_topic);
    logi("  zmq_imu_topic: {}", config.zmq_imu_topic);
    logi("  zmq_gnss_topic: {}", config.zmq_gnss_topic);
    logi("  zmq_image_topic: {}", config.zmq_image_topic);
    logi("  zmq_lidar_fps: {}", config.zmq_lidar_fps);
    logi("  zmq_imu_fps: {}", config.zmq_imu_fps);
    logi("  zmq_gnss_fps: {}", config.zmq_gnss_fps);
    logi("  zmq_image_fps: {}", config.zmq_image_fps);

    logi("init_info:");
    logi("  init_from_prior: {}", config.init_from_prior);
    if (config.init_from_prior) {
        logi("  init_pos: {}", vec_to_str(config.init_pos));
        logi("  init_quat: {}", vec_to_str(config.init_quat));
        logi("  init_ba: {}", vec_to_str(config.init_ba));
        logi("  init_bg: {}", vec_to_str(config.init_bg));
    }

    logi("extrin_calib:");
    logi("  extrinT: {}", vec_to_str(config.extrinT));
    logi("  extrinR: {}", vec_to_str(config.extrinR));

    logi("preprocess:");
    logi("  point_filter_num: {}", config.point_filter_num);
    logi("  filter_size_surf: {}", config.filter_size_surf);
    logi("  downsample_point_min: {}", config.downsample_point_min);
    logi("  downsample_point_max: {}", config.downsample_point_max);
    logi("  scan_line: {}", config.scan_line);
    logi("  blind: {}", config.blind);

    logi("imu:");
    logi("  imu_init_frame: {}", config.imu_init_frame);
    logi("  acc_cov: {}", config.acc_cov);
    logi("  gyr_cov: {}", config.gyr_cov);
    logi("  b_acc_cov: {}", config.b_acc_cov);
    logi("  b_gyr_cov: {}", config.b_gyr_cov);

    logi("lio:");
    logi("  max_iterations: {}", config.max_iterations);
    logi("  dept_err: {}", config.dept_err);
    logi("  beam_err: {}", config.beam_err);
    logi("  min_eigen_value: {}", config.min_eigen_value);
    logi("  voxel_size: {}", config.voxel_size);
    logi("  max_layer: {}", config.max_layer);
    logi("  max_points_num: {}", config.max_points_num);
    logi("  layer_init_num: {}", vec_to_str(config.layer_init_num));
    logi("  sigma_num: {}", config.sigma_num);

    logi("local_map:");
    logi("  map_sliding_en: {}", config.map_sliding_en);
    logi("  half_map_size: {}", config.half_map_size);
    logi("  sliding_thresh: {}", config.sliding_thresh);

    logi("save:");
    logi("  traj_save_path: {}", config.traj_save_path);
    logi("  log_save_path: {}", config.log_save_path);
    logi("  pcd_save_en: {}", config.save_pcd_en);
    logi("  pcd_save_path: {}", config.pcd_path);
    logi("  pcd_save_all_frame: {}", config.pcd_save_all_frame);
    logi("  save_state_en: {}", config.save_state_en);
    logi("  save_state_path: {}", config.save_state_path);
    logi("  save_condation_num_en: {}", config.save_condation_num_en);
    logi("  save_condation_num_path: {}", config.save_condation_num_path);
}

}  // namespace Feyman_lio
