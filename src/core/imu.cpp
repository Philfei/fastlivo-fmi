#include "imu.h"

#include "ekf.h"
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
      lid_offset_to_imu_(V3D::Zero()),
      lid_rot_to_imu_(M3D::Identity()),
      dtheta0(V3D::Zero()),
      dvel0(V3D::Zero()),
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

void ImuProcess::setEKF(EKF* ekf)
{
    ekf_ = ekf;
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
    state.bias_a = zero3d_;
    // state.bias_g = mean_gyr_;
    // state.bias_a = mean_acc_ + state.gravity;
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

    if (ekf_ != nullptr) { ekf_->setCov(state.cov); }

    V3D acc_imu = acc_s_last_;
    V3D angvel_avr = angvel_last_;
    V3D acc_avr;
    V3D vel_imu = state.vel;
    V3D pos_imu = state.pos;
    M3D R_imu = state.rot;

    imu_pose_.push_back(Pose6D::set_pose6d(0.0, acc_imu, angvel_avr, vel_imu, pos_imu, R_imu));

    for (size_t i = 0; i + 1 < v_imu.size(); ++i) {
        const ImuData& head = v_imu[i];
        const ImuData& tail = v_imu[i + 1];
        if (tail.ts < prop_beg_time) { continue; }

        angvel_avr = 0.5 * (head.gyr + tail.gyr) - state.bias_g;
        acc_avr = 0.5 * (head.acc + tail.acc) * G_m_s2 / imu_mean_acc_norm_ - state.bias_a;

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

        if (ekf_ != nullptr)
        {
            ekf_->predict(F_x, cov_w);
            state.cov = ekf_->getCov();
        }
        else
        {
            state.cov = F_x * state.cov * F_x.transpose() + cov_w;
        }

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

    std::sort(pcl_wait_proc_.begin(), pcl_wait_proc_.end(), [](const Point& a, const Point& b) 
            { return a.time_offset < b.time_offset; });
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

            V3D P_i(it_pcl->x, it_pcl->y, it_pcl->z);
            V3D P_compensate = (extR_Ri * (R_i * (lid_rot_to_imu_ * P_i + lid_offset_to_imu_) + T_ei) - exrR_extT);

            it_pcl->x = static_cast<float>(P_compensate(0));
            it_pcl->y = static_cast<float>(P_compensate(1));
            it_pcl->z = static_cast<float>(P_compensate(2));

            if (it_pcl == pcl_wait_proc_.begin()) { break; }
        }
        if (it_pcl == pcl_wait_proc_.begin()) { break; }
    }

    pcl_out = std::make_shared<PointCloud>(pcl_wait_proc_);
    pcl_wait_proc_.clear();
    imu_pose_.clear();
}

void ImuProcess::UndistortPointCloud2(const SyncLidarImuData& lidar_meas, LioState& state, PointCloudPtr& pcl_out)
{
    pcl_out.reset();
    if (!lidar_meas.pointcloud || lidar_meas.pointcloud->empty()) { return; }

    if (lidar_meas.imu.empty()) {
        logw("[IMU] No IMU data, skip undistortion.");
        pcl_out = std::make_shared<PointCloud>(*lidar_meas.pointcloud);
        return;
    }

    pcl_wait_proc_.assign(lidar_meas.pointcloud->begin(), lidar_meas.pointcloud->end());
    imu_pose_with_integral_.clear();

    std::deque<ImuData, Eigen::aligned_allocator<ImuData>> v_imu = lidar_meas.imu;
    if (has_last_imu_) { v_imu.push_front(last_imu_); }
    if (v_imu.size() < 2) {
        logw("[IMU] Not enough IMU samples for propagation.");
        pcl_out = std::make_shared<PointCloud>(pcl_wait_proc_);
        return;
    }

    const double prop_beg_time = last_prop_end_time_ == 0.0 ? lidar_meas.start_ts : last_prop_end_time_;
    const double prop_end_time = lidar_meas.end_ts;

    if (ekf_ != nullptr) { ekf_->setCov(state.cov); }

    V3D acc_imu = acc_s_last_;
    V3D angvel = angvel_last_;
    V3D vel_imu = state.vel;
    V3D pos_imu = state.pos;
    M3D R_imu = state.rot;

    imu_pose_with_integral_.push_back(Pose6DWithIntegral::set_pose6d(
        0.0, acc_imu, angvel, dtheta0, dvel0, vel_imu, pos_imu, R_imu));

    for (size_t i = 0; i < v_imu.size(); ++i) {
        const ImuData& imu = v_imu[i];
        if (imu.ts < prop_beg_time) { continue; }

        angvel = imu.gyr - state.bias_g;
        acc_imu = imu.acc - state.bias_a;
        // acc_imu = imu.acc * G_m_s2 / imu_mean_acc_norm_ - state.bias_a;

        double dt = 0.0;
        double offs_t = 0.0;
        if (i == 0) {
            dt = imu.ts - prop_beg_time;
            offs_t = imu.ts - prop_beg_time;
        }
        else if (i == v_imu.size() - 1) {
            dt = prop_end_time - v_imu[i - 1].ts;
            offs_t = prop_end_time - prop_beg_time;
        }
        else {
            dt = imu.ts - v_imu[i - 1].ts;
            offs_t = imu.ts - prop_beg_time;
        }

        if (dt <= 0.0) { continue; }

        M3D acc_skew;
        acc_skew << SKEW_SYM_MATRX(acc_imu);

        MD(DIM_STATE, DIM_STATE) F_x = MD(DIM_STATE, DIM_STATE)::Identity();
        MD(DIM_STATE, DIM_STATE) cov_w = MD(DIM_STATE, DIM_STATE)::Zero();

        F_x.block<3, 3>(0, 0) = Exp(angvel, -dt);
        if (ba_bg_est_en_) { F_x.block<3, 3>(0, 9) = -eye3d_ * dt; }
        F_x.block<3, 3>(3, 6) = eye3d_ * dt;
        F_x.block<3, 3>(6, 0) = -R_imu * acc_skew * dt;
        if (ba_bg_est_en_) { 
            F_x.block<3, 3>(6, 12) = -R_imu * dt;
            F_x.block<3 ,3>(9, 9) *= (1 - dt/100);
            F_x.block<3, 3>(12, 12) *= (1 - dt/100);
        }
        if (gravity_est_en_) { F_x.block<3, 3>(6, 15) = eye3d_ * dt; }

        cov_w.block<3, 3>(0, 0).diagonal() = cov_gyr_ * dt;
        cov_w.block<3, 3>(6, 6).diagonal() = cov_acc_ * dt;
        // 这里无需考虑一阶高斯-马尔科夫过程中的相关性，因为在配置文件的零偏不稳定性输入中已经计算过了
        cov_w.block<3, 3>(9, 9).diagonal() = cov_bias_gyr_ * dt;
        cov_w.block<3, 3>(12, 12).diagonal() = cov_bias_acc_ * dt;

        if (ekf_ != nullptr)
        {
            ekf_->predict(F_x, cov_w);
            state.cov = ekf_->getCov();
        }
        else
        {
            state.cov = F_x * state.cov * F_x.transpose() + cov_w;
        }

        V3D dtheta1 = angvel * dt;
        V3D dvel1 = acc_imu * dt;
        V3D dvfb = dvel1 + dtheta1.cross(dvel1) / 2.0 + (dtheta0.cross(dvel1) + dvel0.cross(dtheta1)) / 12.0;
        V3D theta_temp = dtheta1 + dtheta0.cross(dtheta1) / 12.0;

        V3D vel_new = vel_imu + R_imu * dvfb + state.gravity * dt;
        pos_imu = pos_imu + (vel_imu + vel_new) * dt / 2.0;
        vel_imu = vel_new;
        R_imu = R_imu * Exp(theta_temp, 1.0);

        imu_pose_with_integral_.push_back(Pose6DWithIntegral::set_pose6d(
            offs_t, acc_imu, angvel, dtheta0, dvel0, vel_imu, pos_imu, R_imu));
    
        dtheta0 = dtheta1;
        dvel0 = dvel1;
        angvel_last_ = angvel;
        acc_s_last_ = acc_imu;
    }

    state.vel = vel_imu;
    state.rot = R_imu;
    state.pos = pos_imu;

    last_imu_ = v_imu.back();
    has_last_imu_ = true;
    last_prop_end_time_ = prop_end_time;

    if (pcl_wait_proc_.empty() || imu_pose_with_integral_.size() < 2) {
        pcl_out = std::make_shared<PointCloud>(pcl_wait_proc_);
        imu_pose_with_integral_.clear();
        return;
    }

    std::sort(pcl_wait_proc_.begin(), pcl_wait_proc_.end(), [](const Point& a, const Point& b) 
            { return a.time_offset < b.time_offset; });
    auto it_pcl = pcl_wait_proc_.end() - 1;
    M3D extR_Ri = lid_rot_to_imu_.transpose() * state.rot.transpose();
    V3D exrR_extT = lid_rot_to_imu_.transpose() * lid_offset_to_imu_;

    for (auto it_kp = imu_pose_with_integral_.end() - 1; it_kp != imu_pose_with_integral_.begin(); --it_kp) {
        auto head = it_kp - 1;
        M3D R_imu_k;
        R_imu_k << MAT_FROM_ARRAY(head->rot);
        V3D vel_imu_k(VEC_FROM_ARRAY(head->vel));
        V3D pos_imu_k(VEC_FROM_ARRAY(head->pos));

        V3D dtheta0_k(VEC_FROM_ARRAY(it_kp->dtheta0));
        V3D dvel0_k(VEC_FROM_ARRAY(it_kp->dvel0));
        V3D acc_imu_k(VEC_FROM_ARRAY(it_kp->acc));
        V3D angvel_k(VEC_FROM_ARRAY(it_kp->gyr));

        for (; it_pcl->time_offset / double(1000.0) > head->offset_time; --it_pcl) {
            double dt = it_pcl->time_offset / double(1000.0) - head->offset_time;
            if (dt < 0.0) { break; }

            V3D dtheta1 = angvel_k * dt;
            V3D dvel1 = acc_imu_k * dt;
            V3D dvfb = dvel1 + dtheta1.cross(dvel1) / 2.0 + (dtheta0_k.cross(dvel1) + dvel0_k.cross(dtheta1)) / 12.0;
            V3D theta_temp = dtheta1 + dtheta0_k.cross(dtheta1) / 12.0;
            V3D vel_imu_k1 = vel_imu_k + R_imu_k * dvfb + state.gravity * dt;

            M3D R_i = R_imu_k * Exp(theta_temp, 1.0);
            V3D T_ei = pos_imu_k + (vel_imu_k + vel_imu_k1) * dt / 2.0 - state.pos;

            V3D P_i(it_pcl->x, it_pcl->y, it_pcl->z);
            V3D P_compensate = (extR_Ri * (R_i * (lid_rot_to_imu_ * P_i + lid_offset_to_imu_) + T_ei) - exrR_extT);

            it_pcl->x = static_cast<float>(P_compensate(0));
            it_pcl->y = static_cast<float>(P_compensate(1));
            it_pcl->z = static_cast<float>(P_compensate(2));

            if (it_pcl == pcl_wait_proc_.begin()) { break; }
        }
        if (it_pcl == pcl_wait_proc_.begin()) { break; }
    }

    pcl_out = std::make_shared<PointCloud>(pcl_wait_proc_);
    pcl_wait_proc_.clear();
    imu_pose_with_integral_.clear();
}

void ImuProcess::Process(const SyncLidarImuData& lidar_meas, LioState& state, PointCloudPtr& pcl_out, const LioConfig& config)
{
    if (!lidar_meas.pointcloud) { return; }

    if (imu_need_init_ && config.init_from_prior) {
        Quaterniond init_quat(config.init_quat[3], config.init_quat[0], config.init_quat[1], config.init_quat[2]);
        V3D init_pos = V3D(config.init_pos[0], config.init_pos[1], config.init_pos[2]);
        V3D init_ba = V3D(config.init_ba[0], config.init_ba[1], config.init_ba[2]);
        V3D init_bg = V3D(config.init_bg[0], config.init_bg[1], config.init_bg[2]);
        V3D gravity = V3D(0, 0, -G_m_s2);
        ImuData last_imu = lidar_meas.imu.back();
        V3D mean_acc;
        V3D mean_gyr;
        for (const ImuData& imu : lidar_meas.imu) {
            mean_acc += imu.acc;
            mean_gyr += imu.gyr;
        }
        mean_acc /= (double)lidar_meas.imu.size();
        mean_gyr /= (double)lidar_meas.imu.size();
        initFromPrior(state, init_quat.toRotationMatrix(), init_pos, init_ba, init_bg, 
                      gravity, last_imu, lidar_meas.start_ts, mean_acc, mean_gyr);
        pcl_out = std::make_shared<PointCloud>(*lidar_meas.pointcloud);
        return;
    }

    if (imu_need_init_) {
        if (lidar_meas.imu.empty()) { return; }

        IMUInit(lidar_meas, state, init_iter_num_);
        if (init_iter_num_ > max_init_count_) {
            // V3D init_ba = V3D(config.init_ba[0], config.init_ba[1], config.init_ba[2]);
            // V3D init_bg = V3D(config.init_bg[0], config.init_bg[1], config.init_bg[2]);
            // state.gravity = -(mean_acc_ - init_ba).normalized() * G_m_s2;
            // state.bias_a = init_ba;
            // state.bias_g = init_bg;
            imu_need_init_ = false;
            logi("[IMU] IMu Static Init success.");
            logi("[IMU] Gravity: {:.4f} {:.4f} {:.4f} | norm: {:.4f}", state.gravity[0], state.gravity[1],
                 state.gravity[2], imu_mean_acc_norm_);
            logi("[IMU] Cov acc: {:.6f} {:.6f} {:.6f} | Cov gyr: {:.6f} {:.6f} {:.6f}", cov_acc_[0], cov_acc_[1],
                 cov_acc_[2], cov_gyr_[0], cov_gyr_[1], cov_gyr_[2]);
            logi("[IMU] Bias cov acc: {:.6f} {:.6f} {:.6f} | Bias cov gyr: {:.6f} {:.6f} {:.6f}", cov_bias_acc_[0],
                 cov_bias_acc_[1], cov_bias_acc_[2], cov_bias_gyr_[0], cov_bias_gyr_[1], cov_bias_gyr_[2]);
            logi("[IMU] imu reading: {:.6f} {:.6f} {:.6f} | {:.6f} {:.6f} {:.6f}",
                last_imu_.acc[0], last_imu_.acc[1], last_imu_.acc[2], last_imu_.gyr[0], last_imu_.gyr[1], last_imu_.gyr[2]);
        }
        return;
    }

    // orig func
    // UndistortPointCloud(lidar_meas, state, pcl_out);

    // adjust func to integrate imu and compensate the motion distortion
    UndistortPointCloud2(lidar_meas, state, pcl_out);
}

void ImuProcess::initFromPrior(LioState& state, const M3D& rot, const V3D& pos, const V3D& ba, 
                               const V3D& bg, const V3D& gravity, const ImuData& last_imu, 
                               double first_lidar_time, const V3D& mean_acc, const V3D& mean_gyr)
{
    logi("[IMU] IMU Init from prior.");
    imu_need_init_ = false;
    state.rot = rot;
    state.pos = pos;
    state.bias_a = ba;
    state.bias_g = bg;
    state.gravity = gravity;
    has_last_imu_ = true;
    last_imu_ = last_imu;
    first_lidar_time_ = first_lidar_time;
    mean_acc_ = mean_acc;
    mean_gyr_ = mean_gyr;
    // init imu mean acc norm
    imu_mean_acc_norm_ = mean_acc.norm();

    logi("[IMU] Init done. Gravity: {:.4f} {:.4f} {:.4f} | norm: {:.4f}", state.gravity[0], state.gravity[1],
            state.gravity[2], imu_mean_acc_norm_);
    logi("[IMU] Cov acc: {:.6f} {:.6f} {:.6f} | Cov gyr: {:.6f} {:.6f} {:.6f}", cov_acc_[0], cov_acc_[1],
            cov_acc_[2], cov_gyr_[0], cov_gyr_[1], cov_gyr_[2]);
    logi("[IMU] Bias cov acc: {:.6f} {:.6f} {:.6f} | Bias cov gyr: {:.6f} {:.6f} {:.6f}", cov_bias_acc_[0],
            cov_bias_acc_[1], cov_bias_acc_[2], cov_bias_gyr_[0], cov_bias_gyr_[1], cov_bias_gyr_[2]);
    logi("[IMU] imu reading: {:.6f} {:.6f} {:.6f} | {:.6f} {:.6f} {:.6f}",
        last_imu_.acc[0], last_imu_.acc[1], last_imu_.acc[2], last_imu_.gyr[0], last_imu_.gyr[1], last_imu_.gyr[2]);
        
}

} // namespace Feyman_lio
