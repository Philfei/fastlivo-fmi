#include "core/voxel_map.h"

#include "core/common/lio_config.h"
#include "tools/logger.h"

#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
#include <cmath>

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

bool loadExtrinsic(const std::string& path, M3D& R, V3D& T)
{
    std::ifstream ifs(path);
    if (!ifs.is_open())
    {
        std::cerr << "Failed to open extrinsic file: " << path << std::endl;
        return false;
    }
    std::string token;
    ifs >> token; // extR
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c) { ifs >> R(r, c); }
    }
    ifs >> token; // extT
    for (int i = 0; i < 3; ++i) { ifs >> T(i); }
    return true;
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
    ifs >> token; // inv_expo_time (not used in LioState)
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
        // skip index 6 (inv_expo_time) row/col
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
            else if (token == "is_plane") { iss >> entry.is_plane; }
            else if (token == "center")
            {
                for (int i = 0; i < 3; ++i) { iss >> entry.center(i); }
            }
            else if (token == "normal")
            {
                for (int i = 0; i < 3; ++i) { iss >> entry.normal(i); }
            }
            else
            {
                // skip associated numeric values for other fields
                double dummy_val = 0.0;
                iss >> dummy_val;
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

} // namespace

int main()
{
    const std::string base_path = "../logs/temp/voxel_map_prior";
    const std::string result_path = "../logs/temp/voxel_map_result";
    const std::string pts_world_file = base_path + "/build_voxel_feats_down_world.txt";
    const std::string pts_body_file = base_path + "/build_voxel_feats_down_body.txt";
    const std::string state_file = base_path + "/build_voxel_state.txt";
    const std::string extrinsic_file = base_path + "/extrinsic.txt";
    const std::string plane_file = result_path + "/voxel_planes.txt";
    const std::string cfg_file = base_path + "/state_estimation_config.txt";

    PointCloud world_pts;
    PointCloud body_pts;
    if (!loadPointCloud(pts_world_file, world_pts)) { return 1; }
    if (!loadPointCloud(pts_body_file, body_pts)) { return 1; }
    if (world_pts.size() != body_pts.size())
    {
        std::cerr << "Mismatched body/world point sizes." << std::endl;
        return 1;
    }

    LioState state;
    if (!loadState(state_file, state)) { return 1; }

    M3D extR = M3D::Identity();
    V3D extT = V3D::Zero();
    if (!loadExtrinsic(extrinsic_file, extR, extT)) { return 1; }

    VoxelMapConfig cfg = loadVoxelConfig(cfg_file);
    cfg.map_sliding_en = false;
    cfg.sliding_thresh = 1.0;
    cfg.half_map_size = 10;

    std::unordered_map<VOXEL_LOC, VoxelOctoTree*> voxel_map;
    VoxelMapManager::plane_num_ = 0;
    VoxelMapManager manager(cfg, voxel_map);
    manager.extR_ = extR;
    manager.extT_ = extT;
    manager.state_ = state;
    manager.feats_down_body_ = std::make_shared<PointCloud>(body_pts);
    manager.feats_down_world_ = std::make_shared<PointCloud>(world_pts);
    manager.feats_undistort_ = std::make_shared<PointCloud>(world_pts);

    manager.BuildVoxelMap();

    std::unordered_map<VOXEL_LOC, PlaneEntry> file_planes;
    if (!loadPlaneFile(plane_file, file_planes))
    {
        cleanupVoxelMap(voxel_map);
        return 1;
    }

    size_t built_voxels = manager.voxel_map_.size();
    size_t file_voxels = file_planes.size();
    size_t intersection = 0;
    size_t plane_match = 0;
    size_t plane_mismatch = 0;
    size_t plane_count_built = 0;
    size_t plane_count_file = 0;
    struct DiffInfo
    {
        VOXEL_LOC loc;
        double center_diff;
        double normal_diff;
    };
    std::vector<DiffInfo> plane_diffs;

    auto file_planes_copy = file_planes;
    std::vector<VOXEL_LOC> mismatch_locs;
    for (const auto& kv : manager.voxel_map_)
    {
        const VOXEL_LOC& loc = kv.first;
        if (file_planes.find(loc) != file_planes.end())
        {
            intersection++;
            file_planes_copy.erase(loc);
            const PlaneEntry& file_entry = file_planes.at(loc);
            const VoxelOctoTree* node = kv.second;
            const VoxelPlane* plane = node->plane_ptr_;
            if (plane->is_plane_) { plane_count_built++; }
            if (file_entry.is_plane) { plane_count_file++; }
            if (plane->is_plane_ == file_entry.is_plane)
            {
                plane_match++;
                if (plane->is_plane_ && file_entry.is_plane)
                {
                    double center_diff = (plane->center_ - file_entry.center).norm();
                    double normal_diff = (plane->normal_ - file_entry.normal).norm();
                    plane_diffs.push_back({loc, center_diff, normal_diff});
                }
            }
            else
            {
                plane_mismatch++;
                std::cout << "Plane mismatch at voxel (" << loc.x << "," << loc.y << "," << loc.z << ") "
                          << "built_is_plane=" << plane->is_plane_ << " file_is_plane=" << file_entry.is_plane << std::endl;
            }
        }
        else {
            mismatch_locs.push_back(loc);
        }
    }
    std::cout << "mismatch locs: " << mismatch_locs.size() << std::endl;
    std::cout << "mismatch voxels: \n";
    for (const auto& loc : mismatch_locs)
    {
        std::cout << "Build plane voxel(" << loc.x << "," << loc.y << "," << loc.z << ") "
                  << "is_plane=" << manager.voxel_map_[loc]->plane_ptr_->is_plane_ << std::endl;
    }
    std::cout << "mismatch file planes: " << file_planes_copy.size() << std::endl;
    for (const auto& loc : file_planes_copy)
    {
        std::cout << "File plane voxel (" << loc.first.x << "," << loc.first.y << "," << loc.first.z << ") "
                  << "is_plane=" << loc.second.is_plane << std::endl;
    }

    std::sort(plane_diffs.begin(), plane_diffs.end(), [](const DiffInfo& a, const DiffInfo& b) {
        if (a.center_diff == b.center_diff) { return a.normal_diff > b.normal_diff; }
        return a.center_diff > b.center_diff;
    });

    std::cout << "Built voxel roots: " << built_voxels << std::endl;
    std::cout << "File voxel entries: " << file_voxels << std::endl;
    std::cout << "Intersection count: " << intersection << std::endl;
    std::cout << "Built plane count (flagged): " << plane_count_built << " file plane count: " << plane_count_file << std::endl;
    std::cout << "Plane flag match: " << plane_match << " mismatch: " << plane_mismatch << std::endl;
    std::cout << "Built plane count (manager): " << manager.getPlaneNum() << std::endl;

    const size_t top_k = std::min<size_t>(10, plane_diffs.size());
    if (top_k > 0)
    {
        std::cout << "Top " << top_k << " plane center/normal diffs:" << std::endl;
        for (size_t i = 0; i < top_k; ++i)
        {
            const auto& d = plane_diffs[i];
            const PlaneEntry& fe = file_planes.at(d.loc);
            const VoxelPlane* bp = manager.voxel_map_[d.loc]->plane_ptr_;
            std::cout << "Voxel (" << d.loc.x << "," << d.loc.y << "," << d.loc.z << ") "
                      << "center_diff=" << d.center_diff << " normal_diff=" << d.normal_diff << " "
                      << "built_center=" << bp->center_.transpose() << " file_center=" << fe.center.transpose() << " "
                      << "built_normal=" << bp->normal_.transpose() << " file_normal=" << fe.normal.transpose() << std::endl;
        }
    }

    cleanupVoxelMap(voxel_map);
    return 0;
}
