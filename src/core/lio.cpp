#include "core/lio.h"

#include "tools/logger.h"
#include "tools/pcd_tool.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <mutex>



namespace Feyman_lio {
namespace {
std::mutex g_full_cloud_mutex;

double WallTime()
{
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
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

double EstimateScanDuration(const PointCloud& cloud, double fallback_dt)
{
    if (cloud.empty())
    {
        return fallback_dt;
    }

    float min_offset = std::numeric_limits<float>::max();
    float max_offset = std::numeric_limits<float>::lowest();
    for (const Point& point : cloud)
    {
        min_offset = std::min(min_offset, point.time_offset);
        max_offset = std::max(max_offset, point.time_offset);
    }

    const double dt = static_cast<double>(max_offset - min_offset);
    return dt > 1e-4 ? dt : fallback_dt;
}

double ComputeMedianRange(const PointCloud& cloud)
{
    if (cloud.empty())
    {
        return 0.0;
    }

    std::vector<double> ranges;
    ranges.reserve(cloud.size());
    for (const Point& point : cloud)
    {
        const double x = static_cast<double>(point.x);
        const double y = static_cast<double>(point.y);
        const double z = static_cast<double>(point.z);
        ranges.push_back(std::sqrt(x * x + y * y + z * z));
    }

    const size_t mid = ranges.size() / 2;
    std::nth_element(ranges.begin(), ranges.begin() + static_cast<std::ptrdiff_t>(mid), ranges.end());
    return ranges[mid];
}

void BuildPointWithVarList(const PointCloudPtr& lidar_cloud,
                           const PointCloudPtr& world_cloud,
                           const LioState& state,
                           const M3D& extR,
                           const V3D& extT,
                           double dept_err,
                           double beam_err,
                           pointWithVarList& output_points)
{
    output_points.clear();
    if (!lidar_cloud || !world_cloud || lidar_cloud->size() != world_cloud->size())
    {
        return;
    }

    output_points.assign(lidar_cloud->size(), pointWithVar());
    for (size_t i = 0; i < lidar_cloud->size(); ++i)
    {
        pointWithVar& pv = output_points[i];
        pv.point_lidar << (*lidar_cloud)[i].x, (*lidar_cloud)[i].y, (*lidar_cloud)[i].z;
        pv.point_world << (*world_cloud)[i].x, (*world_cloud)[i].y, (*world_cloud)[i].z;

        V3D point_lidar = pv.point_lidar;
        M3D lidar_var;
        calcLidarCov(point_lidar, static_cast<float>(dept_err), static_cast<float>(beam_err), lidar_var);

        const V3D point_imu = extR * point_lidar + extT;
        pv.lidar_var = lidar_var;
        // pv.var = (state.rot * extR) * lidar_var * (state.rot * extR).transpose() +
        //          (-point_crossmat) * state.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose() +
        //          state.cov.block<3, 3>(3, 3);

        M3D point_crossmat;
        point_crossmat << SKEW_SYM_MATRX(point_lidar);
        M3D imu_var = extR * lidar_var * extR.transpose() + extR * point_crossmat * state.cov_extR
                    * point_crossmat.transpose() * extR.transpose() + state.cov_extT;
        point_crossmat << SKEW_SYM_MATRX(point_imu);
        pv.var = state.rot * imu_var * state.rot.transpose() + state.rot * point_crossmat * state.cov.block<3, 3>(0, 0)
                    * point_crossmat.transpose() * state.rot.transpose() + state.cov.block<3, 3>(3, 3);
    }
}

} // namespace

Odom::Odom(const LioConfig& config) : config_(config)
{
    filter_size_surf_min_ = config.filter_size_surf;
    adaptive_voxel_config_.initial_voxel_size = filter_size_surf_min_;
    adaptive_voxel_state_.current_voxel_size = filter_size_surf_min_;
    traj_save_path_ = config.traj_save_path;

    feats_undistort_ = std::make_shared<PointCloud>();
    state_update_feats_ = std::make_shared<PointCloud>();
    map_update_feats_ = std::make_shared<PointCloud>();
    feats_down_world_ = std::make_shared<PointCloud>();
    feats_full_ = std::make_shared<PointCloud>();

    FillExtrinsic(config.extrinR, config.extrinT, extR_, extT_);

    imu_proc_.setExtrinsic(extT_, extR_);
    imu_proc_.setGyrCovScale(V3D(config.gyr_cov, config.gyr_cov, config.gyr_cov));
    imu_proc_.setAccCovScale(V3D(config.acc_cov, config.acc_cov, config.acc_cov));
    imu_proc_.setGyrBiasCov(V3D(config.b_gyr_cov, config.b_gyr_cov, config.b_gyr_cov));
    imu_proc_.setAccBiasCov(V3D(config.b_acc_cov, config.b_acc_cov, config.b_acc_cov));
    imu_proc_.setImuInitFrameNum(config.imu_init_frame);
    imu_proc_.setEKF(&ekf_);
    // imu_proc_.disableGravityEst();
    // imu_proc_.disableBiasEst();

    initVoxelConfig(config);
    voxelmap_manager_ = std::make_shared<VoxelMapManager>(voxel_config_, voxel_map_);
    voxelmap_manager_->setEKF(&ekf_);
    voxelmap_manager_->extR_ = extR_;
    voxelmap_manager_->extT_ = extT_;
    ekf_.setCov(state_.cov);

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
    if (config.save_state_en)
    {
        const std::filesystem::path state_path(config.save_state_path);
        if (!state_path.parent_path().empty())
        {
            std::error_code ec;
            std::filesystem::create_directories(state_path.parent_path(), ec);
        }
        state_ofs_.open(config.save_state_path, std::ios::out);
        if (!state_ofs_.is_open())
        {
            logw("Failed to open state file: {}", config.save_state_path);
        }
        state_ofs_ << "# timestamp qx qy qz qw px py pz vx vy vz bg_x bg_y bg_z ba_x ba_y ba_z gx gy gz" << std::endl;
    }

    // std::string cov_save_path = LogSys::getFilePath(config.log_save_path) + "cov.txt";
    // cov_ofs_.open(cov_save_path, std::ios::out);
    // if (!cov_ofs_.is_open())
    // {
    //     logw("Failed to open covariance file: {}", cov_save_path);
    // }
    // cov_ofs_ << "# timestamp R_x R_y R_z t_x t_y t_z v_x v_y v_z bg_x bg_y bg_z ba_x ba_y ba_z g_x g_y g_z" << std::endl;

    if (config.save_condation_num_en)
    {
        const std::filesystem::path cond_path(config.save_condation_num_path);
        if (!cond_path.parent_path().empty())
        {
            std::error_code ec;
            std::filesystem::create_directories(cond_path.parent_path(), ec);
        }
        cond_ofs_.open(config.save_condation_num_path, std::ios::out);
        if (!cond_ofs_.is_open())
        {
            logw("Failed to open condition file: {}", config.save_condation_num_path);
        }
        cond_ofs_ << "# timestamp cond_num" << std::endl;
    }
}

Odom::~Odom()
{
    clearVoxelMap();
    if (traj_ofs_.is_open()) { traj_ofs_.close(); }
    if (state_ofs_.is_open()) { state_ofs_.close(); }
    // if (cov_ofs_.is_open()) { cov_ofs_.close(); }
    if (cond_ofs_.is_open()) { cond_ofs_.close(); }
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
    double t1 = WallTime();
    logi("IMU process time: {:.3f} ms", (t1 - t0) * 1000);
    if (!feats_undistort_ || feats_undistort_->empty()) {
        processing_time_stats_.total = 0.0;
        return;
    }

    stateEstimationAndMapping();
    double t2 = WallTime();
    processing_time_stats_.total = t2 - t0;
    logi("State estimation and mapping total time: {:.3f} ms", (t2 - t1) * 1000);
    logi("Frontend total time: {:.3f} ms\n", (t2 - t0) * 1000);
    saveTrajectory();
    // saveCov();
    if (state_ofs_.is_open())
    {
        saveState();
    }
    if (cond_ofs_.is_open())
    {
        saveConditionNum();
    }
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

void Odom::voxelgridDownsampleAdaptive(const PointCloudPtr& input_cloud,
                                       PointCloudPtr& state_cloud,
                                       PointCloudPtr& merge_cloud)
{
    if (state_cloud && merge_cloud && state_cloud == merge_cloud)
    {
        // The two outputs are used at different resolutions, so they cannot share storage.
        state_cloud = std::make_shared<PointCloud>();
        merge_cloud = std::make_shared<PointCloud>();
    }

    if (!state_cloud)
    {
        state_cloud = std::make_shared<PointCloud>();
    }
    if (!merge_cloud)
    {
        merge_cloud = std::make_shared<PointCloud>();
    }

    state_cloud->clear();
    merge_cloud->clear();
    state_update_feats_ = state_cloud;
    map_update_feats_ = merge_cloud;

    if (!input_cloud || input_cloud->empty())
    {
        return;
    }

    if (!adaptive_voxel_state_.initialized)
    {
        adaptive_voxel_state_.initialized = true;
        adaptive_voxel_state_.prev_error = 0.0;
        adaptive_voxel_state_.median_range_window.clear();
        adaptive_voxel_state_.current_voxel_size = adaptive_voxel_config_.initial_voxel_size;
        if (adaptive_voxel_state_.current_voxel_size < adaptive_voxel_config_.voxel_size_min)
        {
            adaptive_voxel_state_.current_voxel_size = adaptive_voxel_config_.voxel_size_min;
        }
        if (adaptive_voxel_state_.current_voxel_size > adaptive_voxel_config_.voxel_size_max)
        {
            adaptive_voxel_state_.current_voxel_size = adaptive_voxel_config_.voxel_size_max;
        }
    }

    PointCloudPtr temp_cloud = std::make_shared<PointCloud>();
    voxelgridDownsampleSingle(input_cloud, temp_cloud, adaptive_voxel_state_.current_voxel_size);
    if (!temp_cloud || temp_cloud->empty())
    {
        return;
    }

    const double median_range = ComputeMedianRange(*temp_cloud);
    adaptive_voxel_state_.median_range_window.push_back(median_range);
    while (adaptive_voxel_state_.median_range_window.size() > adaptive_voxel_config_.window_size)
    {
        adaptive_voxel_state_.median_range_window.pop_front();
    }

    double scale_indicator = 0.0;
    for (double value : adaptive_voxel_state_.median_range_window)
    {
        scale_indicator += value;
    }
    scale_indicator /= static_cast<double>(adaptive_voxel_state_.median_range_window.size());

    double desired_count = static_cast<double>(adaptive_voxel_config_.downsample_point_min);
    if (adaptive_voxel_config_.downsample_point_max > adaptive_voxel_config_.downsample_point_min)
    {
        if (scale_indicator >= adaptive_voxel_config_.scene_scale_thresh)
        {
            desired_count = static_cast<double>(adaptive_voxel_config_.downsample_point_max);
        }
        else
        {
            const double normalized_scale = std::clamp(scale_indicator / adaptive_voxel_config_.scene_scale_thresh, 0.0, 1.0);
            const double rho = 1.0 - std::pow(1.0 - normalized_scale, adaptive_voxel_config_.setpoint_exp);
            desired_count = static_cast<double>(adaptive_voxel_config_.downsample_point_min) +
                            static_cast<double>(adaptive_voxel_config_.downsample_point_max -
                                                adaptive_voxel_config_.downsample_point_min) * rho;
        }
    }
    const double temp_count = static_cast<double>(temp_cloud->size());
    const double error = desired_count - temp_count;
    const double scan_dt = EstimateScanDuration(*input_cloud, adaptive_voxel_config_.default_scan_dt);
    const double error_rate = (error - adaptive_voxel_state_.prev_error) / scan_dt;

    const double phi_t = std::clamp(scale_indicator / adaptive_voxel_config_.scene_scale_thresh, 0.0, 1.0);
    const double error_scale = std::max(1.0, adaptive_voxel_config_.lambda_p * desired_count);
    const double deriv_scale = std::max(1.0, adaptive_voxel_config_.lambda_d * desired_count / scan_dt);
    const double psi_p_t = std::min(std::abs(error), error_scale) / error_scale;
    const double psi_d_t = std::min(std::abs(error_rate), deriv_scale) / deriv_scale;

    const double gamma_p_t = std::sqrt(phi_t * psi_p_t);
    const double gamma_d_t = std::sqrt(phi_t * psi_d_t);
    const double kp_t = adaptive_voxel_config_.kp_min +
                        (adaptive_voxel_config_.kp_max - adaptive_voxel_config_.kp_min) * gamma_p_t;
    const double kd_t = adaptive_voxel_config_.kd_min +
                        (adaptive_voxel_config_.kd_max - adaptive_voxel_config_.kd_min) * gamma_d_t;

    const double delta_voxel = -kp_t * error - kd_t * error_rate;
    adaptive_voxel_state_.current_voxel_size = std::clamp(adaptive_voxel_state_.current_voxel_size + delta_voxel,
                                                          adaptive_voxel_config_.voxel_size_min,
                                                          adaptive_voxel_config_.voxel_size_max);
    adaptive_voxel_state_.prev_error = error;

    const double state_voxel_size = adaptive_voxel_state_.current_voxel_size;
    const double merge_voxel_size = std::max(adaptive_voxel_config_.voxel_size_min * 0.5, state_voxel_size * 0.5);

    voxelgridDownsampleSingle(input_cloud, merge_cloud, merge_voxel_size);
    voxelgridDownsampleSingle(merge_cloud, state_cloud, state_voxel_size);
    state_update_feats_ = state_cloud;
    map_update_feats_ = merge_cloud;
}

void Odom::processImu(const SyncLidarImuData& data)
{
    feats_undistort_.reset();
    imu_proc_.Process(data, state_, feats_undistort_, config_);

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
    voxelgridDownsampleAdaptive(feats_undistort_, state_update_feats_, map_update_feats_);
    // voxelgridDownsampleSingle(feats_undistort_, state_update_feats_, filter_size_surf_min_);
    // map_update_feats_ = state_update_feats_;

    voxelmap_manager_->feats_down_lidar_ = state_update_feats_;

    const double t_down = WallTime();

    const int feats_down_size = state_update_feats_->size();
    voxelmap_manager_->feats_down_size_ = feats_down_size;
    if (feats_down_size == 0)
    {
        logw("[ LIO ] Downsampled cloud empty, skip this frame.");
        return;
    }

    voxelmap_manager_->TransformLidar(state_.rot, state_.pos, map_update_feats_, feats_down_world_);
    voxelmap_manager_->feats_down_world_ = feats_down_world_;

    if (!lidar_map_inited_)
    {
        const double t_build_start = WallTime();
        pointWithVarList map_update_points;
        BuildPointWithVarList(map_update_feats_, feats_down_world_, state_, extR_, extT_,
                              voxel_config_.dept_err_, voxel_config_.beam_err_, map_update_points);
        if (map_update_points.empty())
        {
            logw("[ LIO ] Map update cloud empty, skip voxel map build.");
            return;
        }
        lidar_map_inited_ = true;
        voxelmap_manager_->BuildVoxelMap(map_update_points);
        const double t_build_end = WallTime();
        logi("[ LIO ] Build voxel map, voxel num: {}, plane num: {}, point num: {}, time: {:.2f} ms",
             voxelmap_manager_->getVoxelNum(), voxelmap_manager_->getPlaneNum(),
             static_cast<int>(map_update_points.size()), (t_build_end - t_build_start) * 1000.0);
    }

    const double t1 = WallTime();
    voxelmap_manager_->StateEstimation(state_propagat_, kappa_r_, kappa_t_);
    state_ = voxelmap_manager_->state_;
    const double t2 = WallTime();

    voxelmap_manager_->TransformLidar(state_.rot, state_.pos, map_update_feats_, feats_down_world_);
    pointWithVarList map_update_points;
    BuildPointWithVarList(map_update_feats_, feats_down_world_, state_, extR_, extT_,
                          voxel_config_.dept_err_, voxel_config_.beam_err_, map_update_points);
    if (map_update_points.empty())
    {
        logw("[ LIO ] Map update cloud empty, skip voxel map update.");
        return;
    }
    voxelmap_manager_->UpdateVoxelMap(map_update_points);
    const double t3 = WallTime();

    if (voxelmap_manager_->config_setting_.map_sliding_en) { 
        voxelmap_manager_->mapSliding(); 
    }

    frame_num_++;
    const double t4 = WallTime();
    processing_time_stats_.icp = t2 - t1;
    processing_time_stats_.map_update = t3 - t2;
    processing_time_stats_.clear_mem = t4 - t3;
    logi("[ LIO ] features: raw {} -> state {} / map {} -> effective {}",
         feats_undistort_->size(), feats_down_size,
         map_update_feats_ ? static_cast<int>(map_update_feats_->size()) : 0,
         voxelmap_manager_->effct_feat_num_);
    logi("[ LIO ] downsample time: {:.2f} ms, icp time: {:.2f} ms, update map time: {:.2f} ms, clear mem time: {:.2f} ms", 
        (t_down - t0) * 1000.0, (t2 - t1) * 1000.0, (t3 - t2) * 1000.0, (t4 - t3) * 1000.0);

    // if save pointcloud to pcd file
    if (config_.save_pcd_en)
    {
        if (config_.pcd_save_all_frame) {
            std::string pcd_path = config_.pcd_path + std::to_string(frame_end_ts_) + ".pcd";
            PcdTool::WritePointCloudToPcd(pcd_path, *map_update_feats_, true, true);
        }
        mergePointCloud(feats_full_, feats_down_world_, last_lio_update_time_);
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


void Odom::saveTrajectory()
{
    if (!traj_ofs_.is_open()) { return; }
    Quaterniond q(state_.rot);
    traj_ofs_ << std::fixed << std::setprecision(6) << last_lio_update_time_ << " " 
              << state_.pos[0] << " " << state_.pos[1] << " " << state_.pos[2] << " " 
              << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
}

void Odom::saveState()
{
    if (!state_ofs_.is_open()) { return; }
    Quaterniond q(state_.rot);
    state_ofs_ << std::fixed << std::setprecision(6) << last_lio_update_time_ << " "
                << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << " "
                << state_.pos[0] << " " << state_.pos[1] << " " << state_.pos[2] << " "
                << state_.vel[0] << " " << state_.vel[1] << " " << state_.vel[2] << " "
                << state_.bias_g[0] << " " << state_.bias_g[1] << " " << state_.bias_g[2] << " "
                << state_.bias_a[0] << " " << state_.bias_a[1] << " " << state_.bias_a[2] << " "
                << state_.gravity[0] << " " << state_.gravity[1] << " " << state_.gravity[2] << std::endl;
}

// void Odom::saveCov()
// {
//     if (!cov_ofs_.is_open()) { return; }
//     const auto& cov = state_.cov;
//     const V3D R_cov = cov.block<3, 3>(0, 0).diagonal();
//     const V3D t_cov = cov.block<3, 3>(3, 3).diagonal();
//     const V3D v_cov = cov.block<3 ,3>(6, 6).diagonal();
//     const V3D bg_cov = cov.block<3, 3>(9, 9).diagonal();
//     const V3D ba_cov = cov.block<3 ,3>(12, 12).diagonal();
//     const V3D g_cov = cov.block<3, 3>(15, 15).diagonal();
//     cov_ofs_ << std::fixed << std::setprecision(6) << last_lio_update_time_ 
//               << std::scientific << std::setprecision(4) << " "
//               << R_cov[0] << " " << R_cov[1] << " " << R_cov[2] << " "
//               << t_cov[0] << " " << t_cov[1] << " " << t_cov[2] << " "
//               << v_cov[0] << " " << v_cov[1] << " " << v_cov[2] << " "
//               << bg_cov[0] << " " << bg_cov[1] << " " << bg_cov[2] << " "
//               << ba_cov[0] << " " << ba_cov[1] << " " << ba_cov[2] << " "
//               << g_cov[0] << " " << g_cov[1] << " " << g_cov[2] << std::endl;
// }

void Odom::saveConditionNum()
{
    if (!cond_ofs_.is_open()) { return; }
    cond_ofs_ << std::fixed << std::setprecision(6) << last_lio_update_time_ << " " 
              << kappa_r_[0] << " " << kappa_r_[1] << " " << kappa_r_[2] << " " 
              << kappa_t_[0] << " " << kappa_t_[1] << " " << kappa_t_[2] << std::endl;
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
    adaptive_voxel_config_.downsample_point_min = config.downsample_point_min;
    adaptive_voxel_config_.downsample_point_max = config.downsample_point_max;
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

void Odom::saveFullPointCloud()
{
    if (!config_.save_pcd_en || !feats_full_) { return; }
    printf("Saving full point cloud map...");
    std::string pcd_path = config_.pcd_path + "full.pcd";
    std::lock_guard<std::mutex> lock(g_full_cloud_mutex);
    auto t0 = WallTime();
    PointCloudPtr full_down = std::make_shared<PointCloud>();
    size_t full_cloud_size = feats_full_->size();
    voxelgridDownsample(feats_full_, full_down, 0.1);
    // full_down = feats_full_;
    size_t downsample_cloud_size = full_down->size();
    auto t1 = WallTime();
    logi("Full map voxel grid downsample, input: {}, output: {},  {:.3f} ms", full_cloud_size, downsample_cloud_size, (t1 - t0)*1000);
    printf("Full map voxel grid downsample, input: %ld, output: %ld, time: %.3f ms\n", full_cloud_size, downsample_cloud_size, (t1 - t0)*1000);
    PcdTool::WritePointCloudToPcd(pcd_path, *full_down, true, false);
    auto t2 = WallTime();
    logi("Full point cloud map saved: {} (time: {:.3f} ms)", pcd_path, (t2 - t1)*1000);
    printf("Full point cloud map saved: %s (time: %.3f ms)\n", pcd_path.c_str(), (t2 - t1)*1000);
}

void Odom::mergePointCloud(PointCloudPtr& full_cloud, const PointCloudPtr& merge_cloud, double ts)
{
    if (!merge_cloud || merge_cloud->empty()) { return; }
    // if (ts - first_lidar_time_ < 60.0) { return; }
    PointCloudPtr merge_cloud_copy = std::make_shared<PointCloud>(*merge_cloud);
    std::thread([full_cloud, merge_cloud_copy]() {
        std::lock_guard<std::mutex> lock(g_full_cloud_mutex);
        // 直接 insert，使 vector 自动扩容
        full_cloud->insert(full_cloud->end(), merge_cloud_copy->begin(), merge_cloud_copy->end());
    }).detach();
}

void Odom::transformPointCloud(const PointCloudPtr& input_cloud, PointCloudPtr& output_cloud,
                                const M3D& R, const V3D& T)
{
    if (!input_cloud || input_cloud->empty()) { 
        output_cloud = nullptr;
        return; 
    }
    output_cloud->clear();
    for (const auto& pt : *input_cloud) {
        V3D pt_t = R * V3D(pt.x, pt.y, pt.z) + T;
        Point p;
        p.x = pt_t[0];
        p.y = pt_t[1];
        p.z = pt_t[2];
        p.intensity = pt.intensity;
        output_cloud->push_back(p);
    }
}

} // namespace Feyman_lio
