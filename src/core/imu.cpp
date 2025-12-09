#include "imu.h"

#include "tools/logger.h"

#include <algorithm>
#include <utility>

namespace Feyman_lio {

ImuProcess::ImuProcess()
    : cov_acc_(0.1, 0.1, 0.1),
      cov_gyr_(0.1, 0.1, 0.1),
      cov_bias_gyr_(0.1, 0.1, 0.1),
      cov_bias_acc_(0.1, 0.1, 0.1),
      mean_acc_(0.0, 0.0, -1.0),
      mean_gyr_(0.0, 0.0, 0.0),
      angvel_last_(V3D::Zero()),
      acc_s_last_(V3D::Zero()),
      unbiased_gyr_(V3D::Zero()),
      lid_offset_to_imu_(V3D::Zero()),
      lid_rot_to_imu_(M3D::Identity()),
      imu_mean_acc_norm_(0.0),
      first_lidar_time_(0.0),
      last_prop_end_time_(0.0),
      imu_time_init_(false),
      imu_need_init_(true),
      b_first_frame_(true),
      init_iter_num_(1),
      max_init_count_(20),
      gravity_est_en_(true),
      ba_bg_est_en_(true),
      eye3d_(M3D::Identity()),
      zero3d_(V3D::Zero()),
      has_last_imu_(false) {}

void ImuProcess::Reset()
{
    logw("[IMU] Reset ImuProcess");
    mean_acc_ = V3D(0.0, 0.0, -1.0);
    mean_gyr_.setZero();
    angvel_last_ = zero3d_;
    acc_s_last_ = zero3d_;
    imu_need_init_ = true;
    imu_time_init_ = false;
    init_iter_num_ = 1;
    imu_pose_.clear();
    pcl_wait_proc_.clear();
    has_last_imu_ = false;
    last_prop_end_time_ = 0.0;
}

void ImuProcess::Reset(double start_timestamp, const ImuData& last_imu)
{
    Reset();
    first_lidar_time_ = start_timestamp;
    last_imu_ = last_imu;
    has_last_imu_ = true;
}

void ImuProcess::disableGravityEst()
{
    logi("[IMU] Gravity estimation disabled.");
    gravity_est_en_ = false;
}

void ImuProcess::disableBiasEst()
{
    logi("[IMU] Bias estimation disabled.");
    ba_bg_est_en_ = false;
}

void ImuProcess::setExtrinsic(const MD(4, 4)& T)
{
    lid_offset_to_imu_ = T.block<3, 1>(0, 3);
    lid_rot_to_imu_ = T.block<3, 3>(0, 0);
}

void ImuProcess::setExtrinsic(const V3D& transl)
{
    lid_offset_to_imu_ = transl;
    lid_rot_to_imu_.setIdentity();
}

void ImuProcess::setExtrinsic(const V3D& transl, const M3D& rot)
{
    lid_offset_to_imu_ = transl;
    lid_rot_to_imu_ = rot;
}

void ImuProcess::setGyrCovScale(const V3D& scaler) { cov_gyr_ = scaler; }

void ImuProcess::setAccCovScale(const V3D& scaler) { cov_acc_ = scaler; }

void ImuProcess::setGyrBiasCov(const V3D& b_g) { cov_bias_gyr_ = b_g; }

void ImuProcess::setAccBiasCov(const V3D& b_a) { cov_bias_acc_ = b_a; }

void ImuProcess::setImuInitFrameNum(int num) { max_init_count_ = num; }

void ImuProcess::ApplyPrior(const ImuData& last_imu, const V3D& mean_acc, const V3D& mean_gyr,
                            const V3D& acc_last, const V3D& angvel_last, double last_prop_end_time,
                            double first_lidar_time, bool imu_time_init) {
    mean_acc_ = mean_acc;
    mean_gyr_ = mean_gyr;
    acc_s_last_ = acc_last;
    angvel_last_ = angvel_last;
    last_imu_ = last_imu;
    has_last_imu_ = true;
    imu_need_init_ = false;
    b_first_frame_ = false;
    first_lidar_time_ = first_lidar_time;
    last_prop_end_time_ = last_prop_end_time;
    imu_time_init_ = imu_time_init;
}

void ImuProcess::IMUInit(const SyncLidarImuData& meas, LioState& state, int& N)
{
    logi("[IMU] Initializing: {:.1f} %", (static_cast<double>(N) / max_init_count_) * 100.0);
    if (meas.imu.empty()) { return; }

    if (b_first_frame_) {
        Reset();
        N = 1;
        b_first_frame_ = false;
        first_lidar_time_ = meas.start_ts;
        mean_acc_ = meas.imu.front().acc;
        mean_gyr_ = meas.imu.front().gyr;
    }

    for (const auto& imu : meas.imu) {
        mean_acc_ += (imu.acc - mean_acc_) / N;
        mean_gyr_ += (imu.gyr - mean_gyr_) / N;
        ++N;
    }

    imu_mean_acc_norm_ = mean_acc_.norm();
    state.gravity = -mean_acc_ / imu_mean_acc_norm_ * G_m_s2;
    state.rot = eye3d_;
    state.bias_g = zero3d_;
    last_imu_ = meas.imu.back();
    has_last_imu_ = true;
}

void ImuProcess::UndistortPointCloud(const SyncLidarImuData& lidar_meas, LioState& state, PointCloudPtr& pcl_out)
{
    pcl_out.reset();
    if (!lidar_meas.pointcloud || lidar_meas.pointcloud->empty()) { return; }

    if (lidar_meas.imu.empty()) {
        logw("[IMU] No IMU data, skip undistortion.");
        pcl_out = std::make_shared<PointCloud>(*lidar_meas.pointcloud);
        return;
    }

    pcl_wait_proc_.assign(lidar_meas.pointcloud->begin(), lidar_meas.pointcloud->end());
    imu_pose_.clear();

    std::deque<ImuData, Eigen::aligned_allocator<ImuData>> v_imu = lidar_meas.imu;
    if (has_last_imu_) { v_imu.push_front(last_imu_); }
    if (v_imu.size() < 2) {
        logw("[IMU] Not enough IMU samples for propagation.");
        pcl_out = std::make_shared<PointCloud>(pcl_wait_proc_);
        return;
    }

    const double prop_beg_time = last_prop_end_time_ == 0.0 ? lidar_meas.start_ts : last_prop_end_time_;
    const double prop_end_time = lidar_meas.end_ts;

    V3D acc_imu = acc_s_last_;
    V3D angvel_avr = angvel_last_;
    V3D acc_avr;
    V3D vel_imu = state.vel;
    V3D pos_imu = state.pos;
    M3D R_imu = state.rot;

    // Seed IMU pose list with current state (offset 0) to handle earliest points.
    imu_pose_.push_back(Pose6D::set_pose6d(0.0, acc_imu, angvel_avr, vel_imu, pos_imu, R_imu));

    for (size_t i = 0; i + 1 < v_imu.size(); ++i) {
        const ImuData& head = v_imu[i];
        const ImuData& tail = v_imu[i + 1];
        if (tail.ts < prop_beg_time) { continue; }

        angvel_avr = 0.5 * (head.gyr + tail.gyr) - state.bias_g;
        acc_avr = 0.5 * (head.acc + tail.acc) * G_m_s2 / mean_acc_.norm() - state.bias_a;

        double dt = 0.0;
        double offs_t = 0.0;
        if (head.ts < prop_beg_time) {
            dt = tail.ts - prop_beg_time;
            offs_t = tail.ts - prop_beg_time;
        } else if (i + 2 < v_imu.size()) {
            dt = tail.ts - head.ts;
            offs_t = tail.ts - prop_beg_time;
        } else {
            dt = prop_end_time - head.ts;
            offs_t = prop_end_time - prop_beg_time;
        }
        if (dt <= 0.0) { continue; }

        M3D acc_avr_skew;
        acc_avr_skew << SKEW_SYM_MATRX(acc_avr);

        MD(DIM_STATE, DIM_STATE) F_x = MD(DIM_STATE, DIM_STATE)::Identity();
        MD(DIM_STATE, DIM_STATE) cov_w = MD(DIM_STATE, DIM_STATE)::Zero();

        F_x.block<3, 3>(0, 0) = Exp(angvel_avr, -dt);
        if (ba_bg_est_en_) { F_x.block<3, 3>(0, 9) = -eye3d_ * dt; }
        F_x.block<3, 3>(3, 6) = eye3d_ * dt;
        F_x.block<3, 3>(6, 0) = -R_imu * acc_avr_skew * dt;
        if (ba_bg_est_en_) { F_x.block<3, 3>(6, 12) = -R_imu * dt; }
        if (gravity_est_en_) { F_x.block<3, 3>(6, 15) = eye3d_ * dt; }

        cov_w.block<3, 3>(0, 0).diagonal() = cov_gyr_ * dt * dt;
        cov_w.block<3, 3>(6, 6) = R_imu * cov_acc_.asDiagonal() * R_imu.transpose() * dt * dt;
        cov_w.block<3, 3>(9, 9).diagonal() = cov_bias_gyr_ * dt * dt;
        cov_w.block<3, 3>(12, 12).diagonal() = cov_bias_acc_ * dt * dt;

        state.cov = F_x * state.cov * F_x.transpose() + cov_w;

        M3D Exp_f = Exp(angvel_avr, dt);
        R_imu = R_imu * Exp_f;
        acc_imu = R_imu * acc_avr + state.gravity;
        pos_imu = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt;
        vel_imu = vel_imu + acc_imu * dt;

        angvel_last_ = angvel_avr;
        acc_s_last_ = acc_imu;

        imu_pose_.push_back(Pose6D::set_pose6d(offs_t, acc_imu, angvel_avr, vel_imu, pos_imu, R_imu));
    }

    state.vel = vel_imu;
    state.rot = R_imu;
    state.pos = pos_imu;

    last_imu_ = v_imu.back();
    has_last_imu_ = true;
    last_prop_end_time_ = prop_end_time;

    if (pcl_wait_proc_.empty() || imu_pose_.size() < 2) {
        pcl_out = std::make_shared<PointCloud>(pcl_wait_proc_);
        imu_pose_.clear();
        return;
    }

    std::sort(pcl_wait_proc_.begin(), pcl_wait_proc_.end(), [](const Point& a, const Point& b) { return a.time_offset < b.time_offset; });
    auto it_pcl = pcl_wait_proc_.end() - 1;
    M3D extR_Ri = lid_rot_to_imu_.transpose() * state.rot.transpose();
    V3D exrR_extT = lid_rot_to_imu_.transpose() * lid_offset_to_imu_;

    for (auto it_kp = imu_pose_.end() - 1; it_kp != imu_pose_.begin(); --it_kp) {
        auto head = it_kp - 1;
        M3D R_imu_k;
        R_imu_k << MAT_FROM_ARRAY(head->rot);
        V3D acc_imu_k(VEC_FROM_ARRAY(head->acc));
        V3D vel_imu_k(VEC_FROM_ARRAY(head->vel));
        V3D pos_imu_k(VEC_FROM_ARRAY(head->pos));
        V3D angvel_avr_k(VEC_FROM_ARRAY(head->gyr));

        for (; it_pcl->time_offset / double(1000.0) > head->offset_time; --it_pcl) {
            double dt = it_pcl->time_offset / double(1000.0) - head->offset_time;
            if (dt < 0.0) { break; }

            M3D R_i = R_imu_k * Exp(angvel_avr_k, dt);
            V3D T_ei = pos_imu_k + vel_imu_k * dt + 0.5 * acc_imu_k * dt * dt - state.pos;

            V3D P_i(it_pcl->pos[0], it_pcl->pos[1], it_pcl->pos[2]);
            V3D P_compensate = (extR_Ri * (R_i * (lid_rot_to_imu_ * P_i + lid_offset_to_imu_) + T_ei) - exrR_extT);

            it_pcl->pos[0] = static_cast<float>(P_compensate(0));
            it_pcl->pos[1] = static_cast<float>(P_compensate(1));
            it_pcl->pos[2] = static_cast<float>(P_compensate(2));

            if (it_pcl == pcl_wait_proc_.begin()) { break; }
        }
        if (it_pcl == pcl_wait_proc_.begin()) { break; }
    }

    pcl_out = std::make_shared<PointCloud>(pcl_wait_proc_);
    pcl_wait_proc_.clear();
    imu_pose_.clear();
}

void ImuProcess::Process(const SyncLidarImuData& lidar_meas, LioState& state, PointCloudPtr& pcl_out)
{
    if (!lidar_meas.pointcloud) { return; }

    if (imu_need_init_) {
        if (lidar_meas.imu.empty()) { return; }

        IMUInit(lidar_meas, state, init_iter_num_);
        if (init_iter_num_ > max_init_count_) {
            imu_need_init_ = false;
            logi("[IMU] Init done. Gravity: {:.4f} {:.4f} {:.4f} | norm: {:.4f}", state.gravity[0], state.gravity[1],
                 state.gravity[2], mean_acc_.norm());
            logi("[IMU] Cov acc: {:.6f} {:.6f} {:.6f} | Cov gyr: {:.6f} {:.6f} {:.6f}", cov_acc_[0], cov_acc_[1],
                 cov_acc_[2], cov_gyr_[0], cov_gyr_[1], cov_gyr_[2]);
            logi("[IMU] Bias cov acc: {:.6f} {:.6f} {:.6f} | Bias cov gyr: {:.6f} {:.6f} {:.6f}", cov_bias_acc_[0],
                 cov_bias_acc_[1], cov_bias_acc_[2], cov_bias_gyr_[0], cov_bias_gyr_[1], cov_bias_gyr_[2]);
        }
        return;
    }

    UndistortPointCloud(lidar_meas, state, pcl_out);
}

} // namespace Feyman_lio
