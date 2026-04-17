#ifndef IMU_H_
#define IMU_H_

#include "common/data_types.h"
#include "common/lio_state.h"
#include "common/lio_types.h"
#include "common/lio_config.h"
#include "core/math.hpp"

#include <deque>
#include <vector>

namespace Feyman_lio {

class EKF;

class ImuProcess {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    ImuProcess();
    ~ImuProcess() = default;

    void Reset();
    void Reset(double start_timestamp, const ImuData& last_imu);

    void setExtrinsic(const MD(4, 4)& T);
    void setExtrinsic(const V3D& transl);
    void setExtrinsic(const V3D& transl, const M3D& rot);
    void setGyrCovScale(const V3D& scaler);
    void setAccCovScale(const V3D& scaler);
    void setGyrBiasCov(const V3D& b_g);
    void setAccBiasCov(const V3D& b_a);
    void setImuInitFrameNum(int num);
    void disableGravityEst();
    void disableBiasEst();
    void setEKF(EKF* ekf);
    void ApplyPrior(const ImuData& last_imu, const V3D& mean_acc, const V3D& mean_gyr,
                    const V3D& acc_last, const V3D& angvel_last, double last_prop_end_time,
                    double first_lidar_time, bool imu_time_init);
    
    void initFromPrior(LioState& state, const M3D& rot, const V3D& pos, const V3D& ba, const V3D& bg,
                       const V3D& gravity, const ImuData& last_imu, double first_lidar_time,
                       const V3D& mean_acc, const V3D& mean_gyr);

    void Process(const SyncLidarImuData& lidar_meas, LioState& state, PointCloudPtr& pcl_out, const LioConfig& config);

    double imuMeanAccNorm() const { return imu_mean_acc_norm_; }

private:
    void IMUInit(const SyncLidarImuData& meas, LioState& state, int& N);
    // using acc = (last_acc + cur_acc) / 2, gyr = (last_gyr + cur_gyr) / 2
    void UndistortPointCloud(const SyncLidarImuData& lidar_meas, LioState& state, PointCloudPtr& pcl_out);
    void UndistortPointCloud2(const SyncLidarImuData& lidar_meas, LioState& state, PointCloudPtr& pcl_out);


private:
    V3D cov_acc_;
    V3D cov_gyr_;
    V3D cov_bias_gyr_;
    V3D cov_bias_acc_;

    V3D dtheta0;
    V3D dvel0;
    V3D mean_acc_;
    V3D mean_gyr_;
    V3D angvel_last_;
    V3D acc_s_last_;
    V3D lid_offset_to_imu_;
    M3D lid_rot_to_imu_;

    double imu_mean_acc_norm_;
    double first_lidar_time_;
    double last_prop_end_time_;
    bool imu_time_init_;
    bool imu_need_init_;
    bool b_first_frame_;
    int init_iter_num_;
    int max_init_count_;
    bool gravity_est_en_;
    bool ba_bg_est_en_;

    const M3D eye3d_;
    const V3D zero3d_;

    PointCloud pcl_wait_proc_;
    std::vector<Pose6D> imu_pose_;
    std::vector<Pose6DWithIntegral> imu_pose_with_integral_;
    ImuData last_imu_;
    bool has_last_imu_;
    EKF* ekf_{nullptr};
};

} // namespace Feyman_lio

#endif
