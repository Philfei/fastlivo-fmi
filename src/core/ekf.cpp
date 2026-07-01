#include "ekf.h"

namespace Feyman_lio {

EKF::EKF()
{
    cov_ = MD(DIM_STATE, DIM_STATE)::Identity() * INIT_COV;
    cov_.block<9, 9>(9, 9) = MD(9, 9)::Identity() * 0.00001;
}

void EKF::setCov(const MD(DIM_STATE, DIM_STATE)& cov) {
    cov_ = cov;
}

const MD(DIM_STATE, DIM_STATE)& EKF::getCov() const {
    return cov_;
}

void EKF::predict(const MD(DIM_STATE, DIM_STATE)& Fx, const MD(DIM_STATE, DIM_STATE)& Q)
{
    cov_ = Fx * cov_ * Fx.transpose() + Q;
}

EKF::UpdateResult EKF::solveUpdate(const M6D& HTH, const VD(6)& HTz, const VD(DIM_STATE)& state_delta) const
{
    UpdateResult result;

    const MD(DIM_STATE, DIM_STATE) identity = MD(DIM_STATE, DIM_STATE)::Identity();
    MD(DIM_STATE, DIM_STATE) system = cov_.ldlt().solve(identity);
    system.block<6, 6>(0, 0) += HTH;

    Eigen::Matrix<double, DIM_STATE, 6> system_rhs = Eigen::Matrix<double, DIM_STATE, 6>::Zero();
    system_rhs.block<6, 6>(0, 0).setIdentity();
    const Eigen::Matrix<double, DIM_STATE, 6> K_1_first6 = system.ldlt().solve(system_rhs);

    result.gain_projection.block<DIM_STATE, 6>(0, 0) = K_1_first6 * HTH;
    result.solution =
        K_1_first6 * HTz
        + state_delta
        - result.gain_projection.block<DIM_STATE, 6>(0, 0) * state_delta.block<6, 1>(0, 0);
    result.posterior_cov =
        (identity - result.gain_projection) * cov_;

    return result;
}

void EKF::commitPosterior(const MD(DIM_STATE, DIM_STATE)& posterior_cov)
{
    cov_ = posterior_cov;
}

}
