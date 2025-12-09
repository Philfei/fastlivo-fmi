#include "core/imu.h"
#include "core/lio.h"
#include "core/voxel_map.h"

#include "core/common/lio_config.h"
#include "tools/logger.h"

#include <cmath>
#include <deque>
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
        if (line.empty() || line[0] == '#') { continue; }
        std::istringstream iss(line);
        Point p;
        double curvature = 0.0;
        if (!(iss >> p.pos[0] >> p.pos[1] >> p.pos[2] >> p.intensity)) { continue; }
        if (iss >> curvature)
        {
            // raw lidar stores curvature/time in ms; convert to seconds for time_offset
            p.time_offset = static_cast<float>(curvature);
        }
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

struct ImuConfig
{
    M3D lid_rot = M3D::Identity();
    V3D lid_offset = V3D::Zero();
    V3D cov_acc = V3D::Constant(0.1);
    V3D cov_gyr = V3D::Constant(0.1);
    V3D cov_bias_acc = V3D::Constant(0.0001);
    V3D cov_bias_gyr = V3D::Constant(0.0001);
    V3D acc_s_last = V3D::Zero();
    V3D angvel_last = V3D::Zero();
    V3D mean_acc = V3D::Zero();
    V3D mean_gyr = V3D::Zero();
    bool gravity_est_en = true;
    bool ba_bg_est_en = true;
};

bool loadImuConfig(const std::string& path, ImuConfig& cfg)
{
    std::ifstream ifs(path);
    if (!ifs.is_open()) { return false; }
    std::string key;
    while (ifs >> key)
    {
        if (key == "Lid_rot_to_IMU")
        {
            for (int r = 0; r < 3; ++r)
            {
                for (int c = 0; c < 3; ++c) { ifs >> cfg.lid_rot(r, c); }
            }
        }
        else if (key == "Lid_offset_to_IMU")
        {
            for (int i = 0; i < 3; ++i) { ifs >> cfg.lid_offset(i); }
        }
        else if (key == "cov_acc")
        {
            for (int i = 0; i < 3; ++i) { ifs >> cfg.cov_acc(i); }
        }
        else if (key == "cov_gyr")
        {
            for (int i = 0; i < 3; ++i) { ifs >> cfg.cov_gyr(i); }
        }
        else if (key == "cov_bias_acc")
        {
            for (int i = 0; i < 3; ++i) { ifs >> cfg.cov_bias_acc(i); }
        }
        else if (key == "cov_bias_gyr")
        {
            for (int i = 0; i < 3; ++i) { ifs >> cfg.cov_bias_gyr(i); }
        }
        else if (key == "ba_bg_est_en")
        {
            int v;
            ifs >> v;
            cfg.ba_bg_est_en = (v != 0);
        }
        else if (key == "gravity_est_en")
        {
            int v;
            ifs >> v;
            cfg.gravity_est_en = (v != 0);
        }
        else if (key == "acc_s_last")
        {
            for (int i = 0; i < 3; ++i) { ifs >> cfg.acc_s_last(i); }
        }
        else if (key == "angvel_last")
        {
            for (int i = 0; i < 3; ++i) { ifs >> cfg.angvel_last(i); }
        }
        else if (key == "mean_acc")
        {
            for (int i = 0; i < 3; ++i) { ifs >> cfg.mean_acc(i); }
        }
        else if (key == "mean_gyr")
        {
            for (int i = 0; i < 3; ++i) { ifs >> cfg.mean_gyr(i); }
        }
    }
    return true;
}

struct LidarMeta
{
    double lidar_frame_beg_time = 0.0;
    double lidar_frame_end_time = 0.0;
    double last_prop_end_time = 0.0;
    double first_lidar_time = 0.0;
    bool imu_time_init = false;
};

bool loadLidarMeta(const std::string& path, LidarMeta& meta)
{
    std::ifstream ifs(path);
    if (!ifs.is_open()) { return false; }
    std::string key;
    while (ifs >> key)
    {
        if (key == "lidar_frame_beg_time") { ifs >> meta.lidar_frame_beg_time; }
        else if (key == "lidar_frame_end_time") { ifs >> meta.lidar_frame_end_time; }
        else if (key == "last_prop_end_time") { ifs >> meta.last_prop_end_time; }
        else if (key == "first_lidar_time") { ifs >> meta.first_lidar_time; }
        else if (key == "imu_time_init")
        {
            int v;
            ifs >> v;
            meta.imu_time_init = (v != 0);
        }
    }
    return true;
}

bool loadImuSeq(const std::string& path, std::deque<ImuData, Eigen::aligned_allocator<ImuData>>& seq)
{
    std::ifstream ifs(path);
    if (!ifs.is_open())
    {
        std::cerr << "Failed to open imu seq: " << path << std::endl;
        return false;
    }
    seq.clear();
    std::string line;
    while (std::getline(ifs, line))
    {
        if (line.empty() || line[0] == '#') { continue; }
        std::istringstream iss(line);
        ImuData imu;
        if (!(iss >> imu.ts >> imu.acc(0) >> imu.acc(1) >> imu.acc(2) >> imu.gyr(0) >> imu.gyr(1) >> imu.gyr(2))) { continue; }
        seq.push_back(imu);
    }
    return !seq.empty();
}

bool loadLastImu(const std::string& path, ImuData& imu)
{
    std::ifstream ifs(path);
    if (!ifs.is_open()) { return false; }
    if (!(ifs >> imu.ts >> imu.acc(0) >> imu.acc(1) >> imu.acc(2) >> imu.gyr(0) >> imu.gyr(1) >> imu.gyr(2))) { return false; }
    return true;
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

double matrixDiffNorm(const M3D& a, const M3D& b)
{
    return (a - b).norm();
}

double covDiff(const MD(DIM_STATE, DIM_STATE)& a, const MD(DIM_STATE, DIM_STATE)& b)
{
    return (a - b).norm();
}

struct PlaneEntry
{
    VOXEL_LOC loc;
    bool is_plane = false;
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
            if (token == "is_plane")
            {
                iss >> entry.is_plane;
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

} // namespace

int main()
{
    fmtlog::LogLevel log_level = fmtlog::LogLevel::DBG;
    fmtlog::setLogLevel(log_level);

    const std::string imu_path = "../logs/temp/imu_prior";
    const std::string imu_result_path = "../logs/temp/imu_result";
    const std::string voxel_path = "../logs/temp/voxel_map_prior";
    const std::string voxel_result_path = "../logs/temp/voxel_map_result";
    const std::string state_result_path = "../logs/temp/state_esti_result/state_final.txt";

    ImuConfig imu_cfg;
    if (!loadImuConfig(imu_path + "/imu_config.txt", imu_cfg)) { return 1; }

    LidarMeta meta;
    if (!loadLidarMeta(imu_path + "/lidar_meta.txt", meta)) { return 1; }

    LioState state_input;
    if (!loadState(imu_path + "/state_input.txt", state_input)) { return 1; }
    LioState imu_state;
    if (!loadState(imu_result_path + "/state_result.txt", imu_state)) { return 1; }

    std::deque<ImuData, Eigen::aligned_allocator<ImuData>> imu_seq;
    if (!loadImuSeq(imu_path + "/imu_seq.txt", imu_seq)) { return 1; }

    ImuData last_imu;
    if (!loadLastImu(imu_path + "/last_imu.txt", last_imu)) { return 1; }

    PointCloud pcl_raw;
    if (!loadPointCloud(imu_path + "/pcl_proc_cur.txt", pcl_raw)) { return 1; }

    M3D extR = M3D::Identity();
    V3D extT = V3D::Zero();
    if (!loadExtrinsic(voxel_path + "/extrinsic.txt", extR, extT)) { return 1; }

    VoxelMapConfig cfg = loadVoxelConfig(voxel_path + "/state_estimation_config.txt");

    ImuProcess imu_proc;
    imu_proc.setExtrinsic(imu_cfg.lid_offset, imu_cfg.lid_rot);
    imu_proc.setAccCovScale(imu_cfg.cov_acc);
    imu_proc.setGyrCovScale(imu_cfg.cov_gyr);
    imu_proc.setAccBiasCov(imu_cfg.cov_bias_acc);
    imu_proc.setGyrBiasCov(imu_cfg.cov_bias_gyr);
    if (!imu_cfg.gravity_est_en) { imu_proc.disableGravityEst(); }
    if (!imu_cfg.ba_bg_est_en) { imu_proc.disableBiasEst(); }
    imu_proc.ApplyPrior(last_imu, imu_cfg.mean_acc, imu_cfg.mean_gyr, imu_cfg.acc_s_last, imu_cfg.angvel_last,
                        meta.last_prop_end_time, meta.first_lidar_time, meta.imu_time_init);

    SyncLidarImuData meas;
    meas.pointcloud = std::make_shared<PointCloud>(pcl_raw);
    meas.start_ts = meta.lidar_frame_beg_time;
    meas.end_ts = meta.lidar_frame_end_time;
    meas.imu = imu_seq;

    LioState state = state_input;
    PointCloudPtr undistorted;
    imu_proc.Process(meas, state, undistorted);

    // 输出处理后的 state 与 undistort 与读取的对比
    std::cout << "[IMU] Raw points: " << pcl_raw.size() << " undistorted: " << (undistorted ? undistorted->size() : 0) << std::endl;
    std::cout << "[IMU] State delta after propagation (vs input):" << std::endl;
    std::cout << "rot diff norm: " << matrixDiffNorm(state.rot, imu_state.rot) << std::endl;
    std::cout << "pos diff: " << (state.pos - imu_state.pos).transpose() << std::endl;
    std::cout << "vel diff: " << (state.vel - imu_state.vel).transpose() << std::endl;
    // 对于去畸变点云，对比从 feats_undistort_result.txt 读取的点云，输出距离最大的前5个点
    PointCloud undistorted_result;
    if (!loadPointCloud(imu_result_path + "/feats_undistort_result.txt", undistorted_result)) { return 1; }
    assert(undistorted_result.size() == undistorted->size());
    std::vector<double> point_diff(undistorted->size());
    for (size_t i = 0; i < undistorted->size(); ++i)
    {
        V3D temp;
        temp << (*undistorted)[i].pos[0] - undistorted_result[i].pos[0],
                (*undistorted)[i].pos[1] - undistorted_result[i].pos[1],
                (*undistorted)[i].pos[2] - undistorted_result[i].pos[2];
        point_diff[i] = temp.norm();
    }
    std::sort(point_diff.begin(), point_diff.end(), std::greater<double>());
    std::cout << "[Undistort] max point diff: " << point_diff[0] << std::endl;

    Odom odom;
    PointCloudPtr downsampled;
    odom.voxelgridDownsample(undistorted, downsampled, 0.1);

    auto feats_down_world = std::make_shared<PointCloud>();
    feats_down_world->reserve(downsampled ? downsampled->size() : 0);

    if (downsampled)
    {
        for (const auto& p : *downsampled)
        {
            Point pw = p;
            V3D pb(p.pos[0], p.pos[1], p.pos[2]);
            V3D pw_v = state.rot * (extR * pb + extT) + state.pos;
            pw.pos[0] = static_cast<float>(pw_v(0));
            pw.pos[1] = static_cast<float>(pw_v(1));
            pw.pos[2] = static_cast<float>(pw_v(2));
            feats_down_world->push_back(pw);
        }
    }

    std::unordered_map<VOXEL_LOC, VoxelOctoTree*> voxel_map;
    VoxelMapManager manager(cfg, voxel_map);
    manager.extR_ = extR;
    manager.extT_ = extT;
    manager.state_ = state;
    manager.feats_down_body_ = downsampled;
    manager.feats_down_world_ = feats_down_world;
    manager.feats_undistort_ = undistorted;

    manager.BuildVoxelMap();

    // 输出建立体素地图的 voxel 数量，平面数量，以及平面与读取的对比
    std::unordered_map<VOXEL_LOC, PlaneEntry> ref_planes;
    if (loadPlaneFile(voxel_result_path + "/voxel_planes.txt", ref_planes))
    {
        size_t built_roots = manager.voxel_map_.size();
        size_t file_roots = ref_planes.size();
        size_t intersection = 0;
        size_t plane_flag_match = 0;
        size_t plane_flag_mismatch = 0;
        size_t plane_built = 0;
        size_t plane_file = 0;
        for (const auto& kv : manager.voxel_map_)
        {
            const VOXEL_LOC& loc = kv.first;
            const VoxelPlane* plane = kv.second->plane_ptr_;
            if (plane->is_plane_) { plane_built++; }
            auto it = ref_planes.find(loc);
            if (it != ref_planes.end())
            {
                intersection++;
                if (it->second.is_plane) { plane_file++; }
                if (plane->is_plane_ == it->second.is_plane) { plane_flag_match++; }
                else { plane_flag_mismatch++; }
            }
        }
        std::cout << "[VoxelMap] built roots: " << built_roots << " file roots: " << file_roots
                  << " intersection: " << intersection << std::endl;
        std::cout << "[VoxelMap] built planes: " << plane_built << " file planes: " << plane_file
                  << " flag match: " << plane_flag_match << " mismatch: " << plane_flag_mismatch << std::endl;
    }

    // manager.feats_down_body_ = downsampled;
    // manager.feats_down_world_ = feats_down_world;
    // manager.feats_undistort_ = undistorted;

    LioState state_for_est = state;
    manager.StateEstimation(state_for_est);

    LioState expected_final;
    if (!loadState(state_result_path, expected_final))
    {
        cleanupVoxelMap(voxel_map);
        return 1;
    }

    std::cout << "State differences (final - expected):" << std::endl;
    std::cout << "rot diff norm: " << matrixDiffNorm(state_for_est.rot, expected_final.rot) << std::endl;
    std::cout << "out rot: \n" << state_for_est.rot << "\nexpected rot: \n" << expected_final.rot << std::endl;
    std::cout << "pos diff: " << (state_for_est.pos - expected_final.pos).transpose() << std::endl;
    std::cout << "our pos: " << state_for_est.pos.transpose() << " expected pos: " << expected_final.pos.transpose() << std::endl;
    std::cout << "vel diff: " << (state_for_est.vel - expected_final.vel).transpose() << std::endl;
    std::cout << "our vel: " << state_for_est.vel.transpose() << " expected vel: " << expected_final.vel.transpose() << std::endl;
    std::cout << "bias_g diff: " << (state_for_est.bias_g - expected_final.bias_g).transpose() << std::endl;
    std::cout << "our bias_g: " << state_for_est.bias_g.transpose() << " expected bias_g: " << expected_final.bias_g.transpose() << std::endl;
    std::cout << "bias_a diff: " << (state_for_est.bias_a - expected_final.bias_a).transpose() << std::endl;
    std::cout << "our bias_a: " << state_for_est.bias_a.transpose() << " expected bias_a: " << expected_final.bias_a.transpose() << std::endl;
    std::cout << "gravity diff: " << (state_for_est.gravity - expected_final.gravity).transpose() << std::endl;
    std::cout << "our gravity: " << state_for_est.gravity.transpose() << " expected gravity: " << expected_final.gravity.transpose() << std::endl;
    std::cout << "cov diff Frobenius norm: " << covDiff(state_for_est.cov, expected_final.cov) << std::endl;

    cleanupVoxelMap(voxel_map);
    return 0;
}
