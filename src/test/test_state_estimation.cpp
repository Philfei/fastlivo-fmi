#include "core/voxel_map.h"

#include "core/common/lio_config.h"
#include "tools/logger.h"

#include <Eigen/Dense>

#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

using namespace Feyman_lio;

namespace {

bool loadPointCloud(const std::string& path, PointCloud& cloud)
{
    std::ifstream ifs(path);
    if (!ifs.is_open())
    {
        std::cerr << "Failed to open points file: " << path << std::endl;
        return false;
    }
    cloud.clear();
    std::string line;
    while (std::getline(ifs, line))
    {
        if (line.empty()) { continue; }
        std::istringstream iss(line);
        Point p;
        if (!(iss >> p.pos[0] >> p.pos[1] >> p.pos[2] >> p.intensity)) { continue; }
        cloud.push_back(p);
    }
    return !cloud.empty();
}

bool loadState(const std::string& path, LioState& state)
{
    std::ifstream ifs(path);
    if (!ifs.is_open())
    {
        std::cerr << "Failed to open state file: " << path << std::endl;
        return false;
    }
    std::string token;
    ifs >> token; // rot_end
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c) { ifs >> state.rot(r, c); }
    }
    ifs >> token; // pos_end
    for (int i = 0; i < 3; ++i) { ifs >> state.pos(i); }
    ifs >> token; // vel_end
    for (int i = 0; i < 3; ++i) { ifs >> state.vel(i); }
    ifs >> token; // bias_g
    for (int i = 0; i < 3; ++i) { ifs >> state.bias_g(i); }
    ifs >> token; // bias_a
    for (int i = 0; i < 3; ++i) { ifs >> state.bias_a(i); }
    ifs >> token; // gravity
    for (int i = 0; i < 3; ++i) { ifs >> state.gravity(i); }
    ifs >> token; // inv_expo_time
    double inv_expo_time;
    ifs >> inv_expo_time;
    ifs >> token; // cov
    std::vector<double> vals;
    vals.reserve((DIM_STATE + 1) * (DIM_STATE + 1));
    double v = 0.0;
    while (ifs >> v) { vals.push_back(v); }
    int raw_dim = static_cast<int>(std::round(std::sqrt(static_cast<double>(vals.size()))));
    if (raw_dim * raw_dim != static_cast<int>(vals.size())) { return false; }
    if (raw_dim == DIM_STATE)
    {
        for (int r = 0; r < DIM_STATE; ++r)
        {
            for (int c = 0; c < DIM_STATE; ++c) { state.cov(r, c) = vals[r * raw_dim + c]; }
        }
    }
    else if (raw_dim == DIM_STATE + 1)
    {
        for (int r_raw = 0; r_raw < raw_dim; ++r_raw)
        {
            if (r_raw == 6) { continue; }
            int r = (r_raw > 6) ? r_raw - 1 : r_raw;
            for (int c_raw = 0; c_raw < raw_dim; ++c_raw)
            {
                if (c_raw == 6) { continue; }
                int c = (c_raw > 6) ? c_raw - 1 : c_raw;
                state.cov(r, c) = vals[r_raw * raw_dim + c_raw];
            }
        }
    }
    else { return false; }
    return true;
}

struct PlaneEntry
{
    VOXEL_LOC loc;
    int layer = 0;
    bool is_plane = false;
    V3D center = V3D::Zero();
    V3D normal = V3D::Zero();
    double d = 0.0;
    double radius = 0.0;
    double min_eigen = 0.0;
    double mid_eigen = 0.0;
    double max_eigen = 0.0;
    int points_size = 0;
    M6D plane_var = M6D::Zero();
};

bool loadPlaneFile(const std::string& path, std::unordered_map<VOXEL_LOC, PlaneEntry>& planes)
{
    std::ifstream ifs(path);
    if (!ifs.is_open())
    {
        std::cerr << "Failed to open voxel plane file: " << path << std::endl;
        return false;
    }
    std::string line;
    while (std::getline(ifs, line))
    {
        if (line.empty()) { continue; }
        std::istringstream iss(line);
        std::string token;
        iss >> token;
        if (token != "map_loc") { continue; }
        PlaneEntry entry;
        iss >> entry.loc.x >> entry.loc.y >> entry.loc.z;
        while (iss >> token)
        {
            if (token == "layer") { iss >> entry.layer; }
            else if (token == "voxel_center")
            {
                // skip center of voxel
                double tmp;
                iss >> tmp >> tmp >> tmp;
            }
            else if (token == "is_plane")
            {
                iss >> entry.is_plane;
            }
            else if (token == "center")
            {
                for (int i = 0; i < 3; ++i) { iss >> entry.center(i); }
            }
            else if (token == "normal")
            {
                for (int i = 0; i < 3; ++i) { iss >> entry.normal(i); }
            }
            else if (token == "d")
            {
                iss >> entry.d;
            }
            else if (token == "radius")
            {
                iss >> entry.radius;
            }
            else if (token == "eigen")
            {
                iss >> entry.min_eigen >> entry.mid_eigen >> entry.max_eigen;
            }
            else if (token == "points")
            {
                iss >> entry.points_size;
            }
            else if (token == "plane_var")
            {
                for (int r = 0; r < 6; ++r)
                {
                    for (int c = 0; c < 6; ++c) { iss >> entry.plane_var(r, c); }
                }
            }
            else
            {
                double dummy = 0.0;
                iss >> dummy;
            }
        }
        planes[entry.loc] = entry;
    }
    return !planes.empty();
}

VoxelMapConfig loadVoxelConfig(const std::string& path)
{
    VoxelMapConfig cfg{};
    cfg.max_voxel_size_ = 0.3;
    cfg.planner_threshold_ = 0.0025;
    cfg.max_layer_ = 2;
    cfg.max_points_num_ = 50;
    cfg.layer_init_num_ = {5, 5, 5};
    cfg.beam_err_ = 0.05;
    cfg.dept_err_ = 0.02;
    cfg.sigma_num_ = 3.0;
    cfg.map_sliding_en = false;
    cfg.sliding_thresh = 1.0;
    cfg.half_map_size = 10;

    std::ifstream ifs(path);
    if (!ifs.is_open()) { return cfg; }

    std::string key;
    while (ifs >> key)
    {
        if (key == "max_iterations")
        {
            ifs >> cfg.max_iterations_;
        }
        else if (key == "beam_err")
        {
            ifs >> cfg.beam_err_;
        }
        else if (key == "dept_err")
        {
            ifs >> cfg.dept_err_;
        }
        else if (key == "sigma_num")
        {
            ifs >> cfg.sigma_num_;
        }
        else if (key == "max_layer")
        {
            ifs >> cfg.max_layer_;
        }
        else if (key == "max_voxel_size")
        {
            ifs >> cfg.max_voxel_size_;
        }
    }
    cfg.layer_init_num_.assign(cfg.max_layer_ + 1, 5);
    return cfg;
}

void cleanupVoxelMap(std::unordered_map<VOXEL_LOC, VoxelOctoTree*>& map)
{
    for (auto& kv : map) { delete kv.second; }
    map.clear();
}

void populateVoxelMapFromPlanes(const std::unordered_map<VOXEL_LOC, PlaneEntry>& planes, VoxelMapManager& manager)
{
    const float voxel_size = static_cast<float>(manager.config_setting_.max_voxel_size_);
    for (const auto& kv : planes)
    {
        const VOXEL_LOC& loc = kv.first;
        const PlaneEntry& pe = kv.second;
        VoxelOctoTree* node = new VoxelOctoTree(manager.config_setting_.max_layer_, pe.layer, 0,
                                               manager.config_setting_.max_points_num_, static_cast<float>(manager.config_setting_.planner_threshold_));
        node->layer_init_num_ = manager.config_setting_.layer_init_num_;
        node->voxel_center_[0] = (0.5 + loc.x) * voxel_size;
        node->voxel_center_[1] = (0.5 + loc.y) * voxel_size;
        node->voxel_center_[2] = (0.5 + loc.z) * voxel_size;
        node->quater_length_ = voxel_size / 4.0f;
        node->init_octo_ = true;
        node->octo_state_ = 0;
        node->plane_ptr_->center_ = pe.center;
        node->plane_ptr_->normal_ = pe.normal;
        node->plane_ptr_->d_ = static_cast<float>(pe.d);
        node->plane_ptr_->radius_ = static_cast<float>(pe.radius);
        node->plane_ptr_->min_eigen_value_ = static_cast<float>(pe.min_eigen);
        node->plane_ptr_->mid_eigen_value_ = static_cast<float>(pe.mid_eigen);
        node->plane_ptr_->max_eigen_value_ = static_cast<float>(pe.max_eigen);
        node->plane_ptr_->points_size_ = pe.points_size;
        node->plane_ptr_->plane_var_ = pe.plane_var;
        node->plane_ptr_->is_plane_ = pe.is_plane;
        node->plane_ptr_->is_update_ = true;
        node->plane_ptr_->is_init_ = true;
        manager.voxel_map_[loc] = node;
        if (pe.is_plane) { VoxelMapManager::plane_num_++; }
    }
}

double matrixDiffNorm(const M3D& a, const M3D& b)
{
    return (a - b).norm();
}

double covDiff(const MD(DIM_STATE, DIM_STATE)& a, const MD(DIM_STATE, DIM_STATE)& b)
{
    return (a - b).norm();
}

} // namespace

int main()
{
    fmtlog::LogLevel log_level = fmtlog::LogLevel::DBG;
    fmtlog::setLogLevel(log_level);

    const std::string base_path = "../logs/temp/state_esti_prior";
    const std::string result_path = "../logs/temp/state_esti_result";

    VoxelMapConfig cfg = loadVoxelConfig(base_path + "/state_estimation_config.txt");

    PointCloud feats_body;
    PointCloud feats_world;
    PointCloud feats_undistort;
    if (!loadPointCloud(base_path + "/feats_down_body.txt", feats_body)) { return 1; }
    if (!loadPointCloud(base_path + "/feats_down_world.txt", feats_world)) { return 1; }
    if (!loadPointCloud(base_path + "/feats_undistort.txt", feats_undistort)) { return 1; }

    LioState state_propagat;
    if (!loadState(base_path + "/state_propagat.txt", state_propagat)) { return 1; }

    LioState expected_final;
    if (!loadState(result_path + "/state_final.txt", expected_final)) { return 1; }

    std::unordered_map<VOXEL_LOC, PlaneEntry> plane_entries;
    if (!loadPlaneFile(base_path + "/voxel_planes.txt", plane_entries)) { return 1; }

    std::unordered_map<VOXEL_LOC, VoxelOctoTree*> voxel_map;
    VoxelMapManager manager(cfg, voxel_map);
    manager.extR_ = M3D::Identity();
    manager.extT_ = {-0.011, -0.02329, 0.04412};
    manager.state_ = state_propagat;
    manager.feats_down_body_ = std::make_shared<PointCloud>(feats_body);
    manager.feats_down_world_ = std::make_shared<PointCloud>(feats_world);
    manager.feats_undistort_ = std::make_shared<PointCloud>(feats_undistort);

    populateVoxelMapFromPlanes(plane_entries, manager);

    manager.StateEstimation(state_propagat);

    std::cout << "State differences (final - expected):" << std::endl;
    std::cout << "rot diff norm: " << matrixDiffNorm(state_propagat.rot, expected_final.rot) << std::endl;
    std::cout << "pos diff: " << (state_propagat.pos - expected_final.pos).transpose() << std::endl;
    std::cout << "vel diff: " << (state_propagat.vel - expected_final.vel).transpose() << std::endl;
    std::cout << "bias_g diff: " << (state_propagat.bias_g - expected_final.bias_g).transpose() << std::endl;
    std::cout << "bias_a diff: " << (state_propagat.bias_a - expected_final.bias_a).transpose() << std::endl;
    std::cout << "gravity diff: " << (state_propagat.gravity - expected_final.gravity).transpose() << std::endl;
    std::cout << "cov diff Frobenius norm: " << covDiff(state_propagat.cov, expected_final.cov) << std::endl;

    cleanupVoxelMap(voxel_map);
    return 0;
}
