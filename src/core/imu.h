#ifndef IMU_H_
#define IMU_H_

#include "common/data_types.h"
#include "common/lio_state.h"
#include "common/lio_types.h"
#include "core/math.hpp"

#include <deque>
#include <vector>

namespace Feyman_lio {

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
    void ApplyPrior(const ImuData& last_imu, const V3D& mean_acc, const V3D& mean_gyr,
                    const V3D& acc_last, const V3D& angvel_last, double last_prop_end_time,
                    double first_lidar_time, bool imu_time_init);

    void Process(const SyncLidarImuData& lidar_meas, LioState& state, PointCloudPtr& pcl_out);

    double imuMeanAccNorm() const { return imu_mean_acc_norm_; }
    const V3D& unbiasedGyr() const { return unbiased_gyr_; }

private:
    void IMUInit(const SyncLidarImuData& meas, LioState& state, int& N);
    void UndistortPointCloud(const SyncLidarImuData& lidar_meas, LioState& state, PointCloudPtr& pcl_out);

private:
    V3D cov_acc_;
    V3D cov_gyr_;
    V3D cov_bias_gyr_;
    V3D cov_bias_acc_;

    V3D mean_acc_;
    V3D mean_gyr_;
    V3D angvel_last_;
    V3D acc_s_last_;
    V3D unbiased_gyr_;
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
    ImuData last_imu_;
    bool has_last_imu_;
};

} // namespace Feyman_lio

#endif
