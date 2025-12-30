#include "core/lio.h"

#include "tools/logger.h"
#include "tools/pcd_tool.h"

#include <Eigen/Geometry>
#include <chrono>
#include <filesystem>
#include <iomanip>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace Feyman_lio {
namespace {
double WallTime()
{
#ifdef _OPENMP
    return omp_get_wtime();
#else
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
#endif
}

void FillExtrinsic(const std::vector<double>& ext_r, const std::vector<double>& ext_t, M3D& R, V3D& T)
{
    if (ext_t.size() >= 3)
    {
        T << ext_t[0], ext_t[1], ext_t[2];
    }
    else
    {
        T.setZero();
    }

    if (ext_r.size() >= 9)
    {
        R << ext_r[0], ext_r[1], ext_r[2],
            ext_r[3], ext_r[4], ext_r[5],
            ext_r[6], ext_r[7], ext_r[8];
    }
    else
    {
        R.setIdentity();
    }
}
} // namespace

Odom::Odom(const LioConfig& config) : config_(config)
{
    filter_size_surf_min_ = config.filter_size_surf;
    traj_save_path_ = config.traj_save_path;

    feats_undistort_ = std::make_shared<PointCloud>();
    feats_down_body_ = std::make_shared<PointCloud>();
    feats_down_world_ = std::make_shared<PointCloud>();

    FillExtrinsic(config.extrinR, config.extrinT, extR_, extT_);

    imu_proc_.setExtrinsic(extT_, extR_);
    imu_proc_.setGyrCovScale(V3D(config.gyr_cov, config.gyr_cov, config.gyr_cov));
    imu_proc_.setAccCovScale(V3D(config.acc_cov, config.acc_cov, config.acc_cov));
    imu_proc_.setGyrBiasCov(V3D(config.b_gyr_cov, config.b_gyr_cov, config.b_gyr_cov));
    imu_proc_.setAccBiasCov(V3D(config.b_acc_cov, config.b_acc_cov, config.b_acc_cov));
    imu_proc_.setImuInitFrameNum(config.imu_init_frame);

    initVoxelConfig(config);
    voxelmap_manager_ = std::make_shared<VoxelMapManager>(voxel_config_, voxel_map_);
    voxelmap_manager_->extR_ = extR_;
    voxelmap_manager_->extT_ = extT_;

    if (!traj_save_path_.empty())
    {
        std::error_code ec;
        const std::filesystem::path traj_path(traj_save_path_);
        if (!traj_path.parent_path().empty()) { std::filesystem::create_directories(traj_path.parent_path(), ec); }
        traj_ofs_.open(traj_save_path_, std::ios::out);
        if (!traj_ofs_.is_open())
        {
            logw("Failed to open trajectory file: {}", traj_save_path_);
        }
    }
}

Odom::~Odom()
{
    clearVoxelMap();
    if (traj_ofs_.is_open()) { traj_ofs_.close(); }
}

void Odom::update(SyncLidarImuData& data)
{
    if (!voxelmap_manager_)
    {
        logw("[ LIO ] Voxel map manager not initialized, skip update.");
        return;
    }
    if (!data.pointcloud || data.pointcloud->empty())
    {
        logw("[ LIO ] Empty lidar cloud, skip.");
        return;
    }
    if (data.imu.empty())
    {
        logw("[ LIO ] Empty IMU buffer for this scan, skip.");
        return;
    }

    last_lio_update_time_ = data.end_ts;
    if (!is_first_frame_)
    {
        first_lidar_time_ = data.start_ts;
        is_first_frame_ = true;
        logi("FIRST LIDAR FRAME!");
    }

    double t0 = WallTime();
    processImu(data);
    if (!feats_undistort_ || feats_undistort_->empty()) {
        processing_time_stats_.total = 0.0;
        return;
    }
    double t1 = WallTime();

    stateEstimationAndMapping();
    double t2 = WallTime();
    processing_time_stats_.total = t2 - t0;
    logi("IMU process time: {:.3f} ms", (t1 - t0) * 1000);
    logi("State estimation and mapping total time: {:.3f} ms", (t2 - t1) * 1000);
    logi("Frontend total time: {:.3f} ms\n", (t2 - t0) * 1000);
    saveTrajectory();
}

void Odom::voxelgridDownsample(const PointCloudPtr& input_cloud, PointCloudPtr& trans_cloud, double filter_size)
{
    if (filter_size < 0.001 || !input_cloud) return;
    if (!trans_cloud) trans_cloud = std::make_shared<PointCloud>();

    const double inv = 1.0 / filter_size;

    std::unordered_map<VOXEL_LOC, Accum> feat_map;
    feat_map.reserve(input_cloud->size());
    feat_map.max_load_factor(0.7f);

    for (const Point& p : *input_cloud)
    {
        const int32_t ix = (int32_t)std::floor(p.x * inv);
        const int32_t iy = (int32_t)std::floor(p.y * inv);
        const int32_t iz = (int32_t)std::floor(p.z * inv);

        const VOXEL_LOC loc(ix, iy, iz);

        auto [it, inserted] = feat_map.try_emplace(loc, Accum{p.x, p.y, p.z, 1u});
        if (!inserted) {
            it->second.sx += p.x;
            it->second.sy += p.y;
            it->second.sz += p.z;
            it->second.n  += 1u;
        }
    }

    trans_cloud->clear();
    trans_cloud->reserve(feat_map.size());

    for (const auto& kv : feat_map) {
        const Accum& a = kv.second;
        Point out{};
        const double invn = 1.0 / (double)a.n;
        out.x = a.sx * invn;
        out.y = a.sy * invn;
        out.z = a.sz * invn;
        trans_cloud->push_back(out);
    }
}

void Odom::voxelgridDownsampleSingle(const PointCloudPtr& input_cloud, PointCloudPtr &trans_cloud, 
                                    double filter_size)
{
    if (filter_size < 0.001 || !input_cloud) return;
    if (!trans_cloud) trans_cloud = std::make_shared<PointCloud>();

    const float inv_voxel_size = 1.0f / static_cast<float>(filter_size);

    struct SimpleVoxel {
        float sum[5] = {0,0,0,0,0};
        uint32_t count = 0;
        uint32_t output_idx = 0;
    };

    auto fastFloorToInt = [](float x) noexcept -> int32_t {
        int32_t i = (int32_t)x;      // toward zero
        return i - ((float)i > x);   // fix negative non-integer
    };

    constexpr uint64_t M21  = (1ULL << 21) - 1ULL;
    constexpr int32_t  BIAS = 1 << 20;   // 1,048,576

    auto computeKey = [&](float x, float y, float z) noexcept -> uint64_t {
        const int32_t ix = fastFloorToInt(x * inv_voxel_size);
        const int32_t iy = fastFloorToInt(y * inv_voxel_size);
        const int32_t iz = fastFloorToInt(z * inv_voxel_size);

        // bias -> non-negative, then mask to 21 bits
        const uint64_t ux = (uint64_t)(ix + BIAS) & M21;
        const uint64_t uy = (uint64_t)(iy + BIAS) & M21;
        const uint64_t uz = (uint64_t)(iz + BIAS) & M21;

        return (ux << 42) | (uy << 21) | uz;
    };

    std::unordered_map<uint64_t, SimpleVoxel> feat_map;
    feat_map.reserve(input_cloud->size());
    feat_map.max_load_factor(0.8f);

    trans_cloud->clear();
    trans_cloud->reserve(input_cloud->size());

    for (const auto& p : *input_cloud) {
        const uint64_t key = computeKey(p.x, p.y, p.z);

        auto [it, inserted] = feat_map.try_emplace(key, SimpleVoxel{});

        SimpleVoxel& voxel = it->second;
        if (inserted) {
            voxel.sum[0] = p.x;
            voxel.sum[1] = p.y;
            voxel.sum[2] = p.z;
            voxel.sum[3] = p.intensity;
            voxel.sum[4] = p.time_offset;
            voxel.count = 1;
            voxel.output_idx = (uint32_t)trans_cloud->size();

            trans_cloud->push_back(p);
        } else {
            voxel.sum[0] += p.x;
            voxel.sum[1] += p.y;
            voxel.sum[2] += p.z;
            voxel.sum[3] += p.intensity;
            voxel.sum[4] += p.time_offset;
            ++voxel.count;

            Point& c = (*trans_cloud)[voxel.output_idx];
            const float inv_count = 1.0f / (float)voxel.count;
            c.x = voxel.sum[0] * inv_count;
            c.y = voxel.sum[1] * inv_count;
            c.z = voxel.sum[2] * inv_count;
            c.intensity   = voxel.sum[3] * inv_count;
            c.time_offset = voxel.sum[4] * inv_count;
        }
    }
}

void Odom::processImu(const SyncLidarImuData& data)
{
    feats_undistort_.reset();
    imu_proc_.Process(data, state_, feats_undistort_);

    if (!feats_undistort_ || feats_undistort_->empty()) { return; }

    gravityAlignment();

    state_propagat_ = state_;
    voxelmap_manager_->state_ = state_;
    voxelmap_manager_->feats_undistort_ = feats_undistort_;
    frame_end_ts_ = data.end_ts;
}

void Odom::stateEstimationAndMapping() { 
    handleLIO(); 
}

void Odom::handleLIO()
{
    if (!feats_undistort_ || feats_undistort_->empty())
    {
        processing_time_stats_.icp = 0.0;
        processing_time_stats_.map_update = 0.0;
        logw("[ LIO ] No undistorted points, skip.");
        return;
    }

    const double t0 = WallTime();
    // voxelgridDownsample(feats_undistort_, feats_down_body_, filter_size_surf_min_);
    voxelgridDownsampleSingle(feats_undistort_, feats_down_body_, filter_size_surf_min_);
    voxelmap_manager_->feats_down_body_ = feats_down_body_;

    const double t_down = WallTime();

    const int feats_down_size = feats_down_body_->size();
    voxelmap_manager_->feats_down_size_ = feats_down_size;
    if (feats_down_size == 0)
    {
        logw("[ LIO ] Downsampled cloud empty, skip this frame.");
        return;
    }

    voxelmap_manager_->TransformLidar(state_.rot, state_.pos, feats_down_body_, feats_down_world_);
    voxelmap_manager_->feats_down_world_ = feats_down_world_;

    if (!lidar_map_inited_)
    {
        const double t_build_start = WallTime();
        lidar_map_inited_ = true;
        voxelmap_manager_->BuildVoxelMap();
        const double t_build_end = WallTime();
        logi("[ LIO ] Build voxel map, voxel num: {}, plane num: {}, point num: {}, time: {:.2f} ms", 
            voxelmap_manager_->getVoxelNum(), voxelmap_manager_->getPlaneNum(), feats_down_size, (t_build_end - t_build_start) * 1000.0);
    }

    const double t1 = WallTime();
    voxelmap_manager_->StateEstimation(state_propagat_);
    state_ = voxelmap_manager_->state_;
    const double t2 = WallTime();

    PointCloudPtr world_lidar(new PointCloud());
    voxelmap_manager_->TransformLidar(state_.rot, state_.pos, feats_down_body_, world_lidar);
    for (size_t i = 0; i < world_lidar->size(); i++)
    {
        voxelmap_manager_->pv_list_[i].point_w << (*world_lidar)[i].x, (*world_lidar)[i].y, (*world_lidar)[i].z;
        M3D point_crossmat = voxelmap_manager_->cross_mat_list_[i];
        M3D var = voxelmap_manager_->body_cov_list_[i];
        var = (state_.rot * extR_) * var * (state_.rot * extR_).transpose() +
              (-point_crossmat) * state_.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose() + state_.cov.block<3, 3>(3, 3);
        voxelmap_manager_->pv_list_[i].var = var;
    }
    voxelmap_manager_->UpdateVoxelMap(voxelmap_manager_->pv_list_);

    if (voxelmap_manager_->config_setting_.map_sliding_en) { 
        voxelmap_manager_->mapSliding(); 
    }

    frame_num_++;
    const double t3 = WallTime();
    processing_time_stats_.icp = t2 - t1;
    processing_time_stats_.map_update = t3 - t2;
    logi("[ LIO ] features: raw {} -> down {} -> effective {}", 
        feats_undistort_->size(), feats_down_size, voxelmap_manager_->effct_feat_num_);
    logi("[ LIO ] downsample time: {:.2f} ms, icp time: {:.2f} ms, update map time: {:.2f} ms", 
        (t_down - t0) * 1000.0, (t2 - t1) * 1000.0, (t3 - t2) * 1000.0);

    // if save pointcloud to pcd file
    if (config_.save_pcd_en)
    {
        std::string pcd_path = config_.pcd_path + std::to_string(frame_end_ts_) + ".pcd";
        PcdTool::WritePointCloudToPcd(pcd_path, *feats_down_body_, true, true);
    }
}

void Odom::gravityAlignment()
{
    if (!gravity_align_en_ || gravity_align_finished_) { return; }

    const double g_norm = state_.gravity.norm();
    if (g_norm < 1e-6) { return; }

    V3D ez(0, 0, -1), gz(state_.gravity);
    Eigen::Quaterniond G_q_I0 = Eigen::Quaterniond::FromTwoVectors(gz, ez);
    M3D G_R_I0 = G_q_I0.toRotationMatrix();

    state_.pos = G_R_I0 * state_.pos;
    state_.rot = G_R_I0 * state_.rot;
    state_.vel = G_R_I0 * state_.vel;
    state_.gravity = G_R_I0 * state_.gravity;
    gravity_align_finished_ = true;
    logi("Gravity alignment finished: {:.4f} {:.4f} {:.4f}", state_.gravity[0], state_.gravity[1], state_.gravity[2]);
}

void Odom::transformLidar(const M3D rot, const V3D t, const PointCloudPtr& input_cloud, PointCloudPtr& trans_cloud)
{
    if (!trans_cloud) { trans_cloud = std::make_shared<PointCloud>(); }
    trans_cloud->clear();
    if (!input_cloud) { return; }
    trans_cloud->reserve(input_cloud->size());
    for (const auto& p_c : *input_cloud)
    {
        V3D p(p_c.x, p_c.y, p_c.z);
        p = (rot * (extR_ * p + extT_) + t);
        Point pi = p_c;
        pi.x = static_cast<float>(p(0));
        pi.y = static_cast<float>(p(1));
        pi.z = static_cast<float>(p(2));
        trans_cloud->push_back(pi);
    }
}

void Odom::saveTrajectory()
{
    if (!traj_ofs_.is_open()) { return; }
    Eigen::Quaterniond q(state_.rot);
    traj_ofs_ << std::fixed << std::setprecision(6) << last_lio_update_time_ << " " << state_.pos[0] << " " << state_.pos[1] << " "
              << state_.pos[2] << " " << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
}

void Odom::clearVoxelMap()
{
    for (auto& kv : voxel_map_) { delete kv.second; }
    voxel_map_.clear();
}

void Odom::initVoxelConfig(const LioConfig& config)
{
    voxel_config_.max_layer_ = config.max_layer;
    voxel_config_.max_iterations_ = config.max_iterations;
    voxel_config_.max_points_num_ = config.max_points_num;
    voxel_config_.sigma_num_ = config.sigma_num;
    voxel_config_.max_voxel_size_ = config.voxel_size;
    voxel_config_.planner_threshold_ = config.min_eigen_value;
    voxel_config_.beam_err_ = config.beam_err;
    voxel_config_.dept_err_ = config.dept_err;
    voxel_config_.layer_init_num_ = config.layer_init_num;
    if (voxel_config_.layer_init_num_.empty()) { voxel_config_.layer_init_num_.assign(voxel_config_.max_layer_ + 1, 5); }
    voxel_config_.map_sliding_en = config.map_sliding_en;
    voxel_config_.half_map_size = static_cast<int>(config.half_map_size);
    voxel_config_.sliding_thresh = config.sliding_thresh;
}


} // namespace Feyman_lio
