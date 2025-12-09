#include "core/imu.h"
#include "core/common/lio_config.h"
#include "core/common/lio_state.h"

#include <Eigen/Dense>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <vector>
#include <algorithm>

namespace fs = std::filesystem;
using namespace Feyman_lio;

namespace {

bool ReadMatrix3(std::istream &is, M3D &mat) {
    double v[9];
    for (double &i : v) {
        if (!(is >> i)) return false;
    }
    mat << v[0], v[1], v[2],
           v[3], v[4], v[5],
           v[6], v[7], v[8];
    return true;
}

bool LoadState(const fs::path &path, LioState &state, MD(DIM_STATE, DIM_STATE) &cov_out) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        std::cerr << "Failed to open state file: " << path << "\n";
        return false;
    }
    std::string tag;
    while (ifs >> tag) {
        if (tag == "rot_end") {
            if (!ReadMatrix3(ifs, state.rot)) return false;
        } else if (tag == "pos_end") {
            if (!(ifs >> state.pos.x() >> state.pos.y() >> state.pos.z())) return false;
        } else if (tag == "vel_end") {
            if (!(ifs >> state.vel.x() >> state.vel.y() >> state.vel.z())) return false;
        } else if (tag == "bias_g") {
            if (!(ifs >> state.bias_g.x() >> state.bias_g.y() >> state.bias_g.z())) return false;
        } else if (tag == "bias_a") {
            if (!(ifs >> state.bias_a.x() >> state.bias_a.y() >> state.bias_a.z())) return false;
        } else if (tag == "gravity") {
            if (!(ifs >> state.gravity.x() >> state.gravity.y() >> state.gravity.z())) return false;
        } else if (tag == "inv_expo_time") {
            double dummy;
            if (!(ifs >> dummy)) return false;
        } else if (tag == "cov") {
            // Input cov is 19x19 with inv_expo_time at index 6. Skip row/col 6 to fit 18x18.
            for (int r = 0, r_out = 0; r < 19; ++r) {
                std::vector<double> row(19, 0.0);
                for (int c = 0; c < 19; ++c) {
                    if (!(ifs >> row[c])) return false;
                }
                if (r == 6) continue; // skip inv_expo_time row
                int c_out = 0;
                for (int c = 0; c < 19; ++c) {
                    if (c == 6) continue;
                    cov_out(r_out, c_out) = row[c];
                    ++c_out;
                }
                ++r_out;
            }
        }
    }
    return true;
}

bool LoadImuSeq(const fs::path &path, std::deque<ImuData> &imu_out) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        std::cerr << "Failed to open imu seq: " << path << "\n";
        return false;
    }
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        ImuData imu;
        if (!(ss >> imu.ts >> imu.acc.x() >> imu.acc.y() >> imu.acc.z()
              >> imu.gyr.x() >> imu.gyr.y() >> imu.gyr.z())) {
            continue;
        }
        imu_out.emplace_back(imu);
    }
    return !imu_out.empty();
}

bool LoadPointCloud(const fs::path &path, PointCloudPtr &cloud_out) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        std::cerr << "Failed to open point cloud: " << path << "\n";
        return false;
    }
    cloud_out = std::make_shared<PointCloud>();
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        Point p;
        double x, y, z, intensity, curvature;
        if (!(ss >> x >> y >> z >> intensity >> curvature)) continue;
        p.pos[0] = static_cast<float>(x);
        p.pos[1] = static_cast<float>(y);
        p.pos[2] = static_cast<float>(z);
        p.intensity = static_cast<float>(intensity);
        // p.time_offset = static_cast<float>(curvature / 1000.0); // curvature stores time in ms
        p.time_offset = static_cast<float>(curvature); // curvature stores time in ms
        cloud_out->push_back(p);
    }
    return !cloud_out->empty();
}

bool LoadExpectedCloud(const fs::path &path, 
            std::vector<Eigen::Vector4d, Eigen::aligned_allocator<Eigen::Vector4d>> &pts) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        std::cerr << "Failed to open expected cloud: " << path << "\n";
        return false;
    }
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        std::istringstream ss(line);
        Eigen::Vector4d p;
        if (!(ss >> p[0] >> p[1] >> p[2] >> p[3])) continue;
        pts.emplace_back(p);
    }
    return !pts.empty();
}

struct PriorConfig {
    V3D mean_acc = V3D(0, 0, -1.0);
    V3D mean_gyr = V3D::Zero();
    V3D acc_last = V3D::Zero();
    V3D angvel_last = V3D::Zero();
};

bool LoadImuConfig(const fs::path &path, ImuProcess &imu_proc, PriorConfig &prior) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        std::cerr << "Failed to open imu config: " << path << "\n";
        return false;
    }
    std::string tag;
    while (ifs >> tag) {
        if (tag == "Lid_rot_to_IMU") {
            M3D R;
            if (!ReadMatrix3(ifs, R)) return false;
            imu_proc.setExtrinsic(V3D::Zero(), R);
        } else if (tag == "Lid_offset_to_IMU") {
            V3D t;
            if (!(ifs >> t.x() >> t.y() >> t.z())) return false;
            imu_proc.setExtrinsic(t);
        } else if (tag == "cov_acc") {
            V3D v;
            if (!(ifs >> v.x() >> v.y() >> v.z())) return false;
            imu_proc.setAccCovScale(v);
        } else if (tag == "cov_gyr") {
            V3D v;
            if (!(ifs >> v.x() >> v.y() >> v.z())) return false;
            imu_proc.setGyrCovScale(v);
        } else if (tag == "cov_bias_acc") {
            V3D v;
            if (!(ifs >> v.x() >> v.y() >> v.z())) return false;
            imu_proc.setAccBiasCov(v);
        } else if (tag == "cov_bias_gyr") {
            V3D v;
            if (!(ifs >> v.x() >> v.y() >> v.z())) return false;
            imu_proc.setGyrBiasCov(v);
        } else if (tag == "acc_s_last") {
            if (!(ifs >> prior.acc_last.x() >> prior.acc_last.y() >> prior.acc_last.z())) return false;
        } else if (tag == "angvel_last") {
            if (!(ifs >> prior.angvel_last.x() >> prior.angvel_last.y() >> prior.angvel_last.z())) return false;
        } else if (tag == "mean_acc") {
            if (!(ifs >> prior.mean_acc.x() >> prior.mean_acc.y() >> prior.mean_acc.z())) return false;
        } else if (tag == "mean_gyr") {
            if (!(ifs >> prior.mean_gyr.x() >> prior.mean_gyr.y() >> prior.mean_gyr.z())) return false;
        } else {
            std::string dummy;
            std::getline(ifs, dummy);
        }
    }
    return true;
}

ImuData LoadLastImu(const fs::path &path) {
    ImuData imu;
    std::ifstream ifs(path);
    if (ifs.is_open()) {
        ifs >> imu.ts >> imu.acc.x() >> imu.acc.y() >> imu.acc.z() >> imu.gyr.x() >> imu.gyr.y() >> imu.gyr.z();
    }
    return imu;
}

bool LoadMeta(const fs::path &path, double &beg, double &end, double &last_prop_end, double &first_lidar, bool &imu_time_init) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) return false;
    std::string key;
    while (ifs >> key) {
        if (key == "lidar_frame_beg_time") {
            ifs >> beg;
        } else if (key == "lidar_frame_end_time") {
            ifs >> end;
        } else if (key == "last_prop_end_time") {
            ifs >> last_prop_end;
        } else if (key == "first_lidar_time") {
            ifs >> first_lidar;
        } else if (key == "imu_time_init") {
            int flag;
            ifs >> flag;
            imu_time_init = (flag != 0);
        } else {
            double dummy;
            ifs >> dummy;
        }
    }
    return true;
}

} // namespace

int main() {
    const fs::path prior_dir = fs::path("..") / "logs" / "temp" / "imu_prior";
    const fs::path result_dir = fs::path("..") / "logs" / "temp" / "imu_result";

    LioState state_in;
    MD(DIM_STATE, DIM_STATE) cov_in = MD(DIM_STATE, DIM_STATE)::Zero();
    if (!LoadState(prior_dir / "state_input.txt", state_in, cov_in)) {
        return -1;
    }

    LioState state_expected;
    MD(DIM_STATE, DIM_STATE) cov_expected = MD(DIM_STATE, DIM_STATE)::Zero();
    if (!LoadState(result_dir / "state_result.txt", state_expected, cov_expected)) {
        return -1;
    }

    PointCloudPtr cloud_in;
    if (!LoadPointCloud(prior_dir / "pcl_proc_cur.txt", cloud_in)) {
        return -1;
    }

    std::deque<ImuData> imu_seq;
    if (!LoadImuSeq(prior_dir / "imu_seq.txt", imu_seq)) {
        return -1;
    }

    double beg = 0.0, end = 0.0;
    double last_prop_end = 0.0, first_lidar = 0.0;
    bool imu_time_init = false;
    if (!LoadMeta(prior_dir / "lidar_meta.txt", beg, end, last_prop_end, first_lidar, imu_time_init)) {
        std::cerr << "Failed to read lidar_meta.\n";
        return -1;
    }

    ImuData last_imu = LoadLastImu(prior_dir / "last_imu.txt");

    PriorConfig prior_cfg;
    ImuProcess imu_proc;
    imu_proc.setImuInitFrameNum(1);
    LoadImuConfig(prior_dir / "imu_config.txt", imu_proc, prior_cfg);
    imu_proc.ApplyPrior(last_imu, prior_cfg.mean_acc, prior_cfg.mean_gyr, prior_cfg.acc_last, prior_cfg.angvel_last,
                        last_prop_end, first_lidar, imu_time_init);

    LioState state = state_in;
    PointCloudPtr pcl_out;

    SyncLidarImuData sync;
    sync.pointcloud = cloud_in;
    sync.imu.assign(imu_seq.begin(), imu_seq.end());
    sync.start_ts = beg;
    sync.end_ts = end;

    imu_proc.Process(sync, state, pcl_out);

    // Compare states
    M3D rot_err_mat = (state_expected.rot.transpose() * state.rot).eval();
    double rot_err = Log(rot_err_mat).norm();
    std::cout << "Rotation error (rad): " << rot_err << "\n";
    std::cout << "Position error: " << (state.pos - state_expected.pos).norm() << "\n";
    std::cout << "Velocity error: " << (state.vel - state_expected.vel).norm() << "\n";
    std::cout << "Bias_g error: " << (state.bias_g - state_expected.bias_g).norm() << "\n";
    std::cout << "Bias_a error: " << (state.bias_a - state_expected.bias_a).norm() << "\n";
    std::cout << "Gravity error: " << (state.gravity - state_expected.gravity).norm() << "\n";
    std::cout << "Cov max abs diff: " << (state.cov - cov_expected).cwiseAbs().maxCoeff() << "\n";

    // Compare undistorted points
    std::vector<Eigen::Vector4d, Eigen::aligned_allocator<Eigen::Vector4d>> expected_pts;
    if (!LoadExpectedCloud(result_dir / "feats_undistort_result.txt", expected_pts)) {
        return -1;
    }

    if (!pcl_out) {
        std::cerr << "No undistorted point cloud.\n";
        return -1;
    }

    size_t n = std::min(expected_pts.size(), pcl_out->size());
    struct DiffInfo {
        double dist;
        size_t idx;
    };
    std::vector<DiffInfo> diffs;
    diffs.reserve(n);
    double sum = 0.0, sumsq = 0.0;
    double min_d = std::numeric_limits<double>::max();
    double max_d = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const auto &p_out = (*pcl_out)[i];
        Eigen::Vector3d po(p_out.pos[0], p_out.pos[1], p_out.pos[2]);
        Eigen::Vector3d pe(expected_pts[i].x(), expected_pts[i].y(), expected_pts[i].z());
        double d = (po - pe).norm();
        sum += d;
        sumsq += d * d;
        min_d = std::min(min_d, d);
        max_d = std::max(max_d, d);
        diffs.push_back({d, i});
    }
    double mean_d = sum / static_cast<double>(n);
    double rmse = std::sqrt(sumsq / static_cast<double>(n));
    std::cout << "Point distance stats: count=" << n
              << ", min=" << min_d
              << ", max=" << max_d
              << ", mean=" << mean_d
              << ", rmse=" << rmse << "\n";
    std::sort(diffs.begin(), diffs.end(), [](const DiffInfo &a, const DiffInfo &b) { return a.dist > b.dist; });

    const size_t top_k = std::min<size_t>(10, diffs.size());
    std::cout << "Top " << top_k << " point distance errors:\n";
    for (size_t i = 0; i < top_k; ++i) {
        size_t idx = diffs[i].idx;
        const auto &p_out = (*pcl_out)[idx];
        const auto &p_exp = expected_pts[idx];
        std::cout << "#" << idx << " dist=" << diffs[i].dist
                  << " ours=(" << p_out.pos[0] << "," << p_out.pos[1] << "," << p_out.pos[2] << ")"
                  << " exp=(" << p_exp[0] << "," << p_exp[1] << "," << p_exp[2] << ")\n";
    }

    std::cout << "\nBottom " << top_k << " point distance errors:\n";
    size_t reverse_idx = n - 1;
    for (size_t i = 0; i < top_k; ++i) {
        size_t idx = diffs[reverse_idx - i].idx;
        const auto &p_out = (*pcl_out)[idx];
        const auto &p_exp = expected_pts[idx];
        std::cout << "#" << idx << " dist=" << diffs[reverse_idx - i].dist
                  << " ours=(" << p_out.pos[0] << "," << p_out.pos[1] << "," << p_out.pos[2] << ")"
                  << " exp=(" << p_exp[0] << "," << p_exp[1] << "," << p_exp[2] << ")\n";
    }

    return 0;
}
