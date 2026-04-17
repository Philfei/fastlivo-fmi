#ifndef EKF_H_
#define EKF_H_

#include "common/eigen_types.h"
#include "common/lio_state.h"

namespace Feyman_lio {

class EKF {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    struct UpdateResult {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        VD(DIM_STATE) solution = VD(DIM_STATE)::Zero();
        MD(DIM_STATE, DIM_STATE) gain_projection = MD(DIM_STATE, DIM_STATE)::Zero();
        MD(DIM_STATE, DIM_STATE) posterior_cov = MD(DIM_STATE, DIM_STATE)::Zero();
    };

    EKF();
    ~EKF() = default;

    void setCov(const MD(DIM_STATE, DIM_STATE)& cov);
    const MD(DIM_STATE, DIM_STATE)& getCov() const;

    void predict(const MD(DIM_STATE, DIM_STATE)& Fx, const MD(DIM_STATE, DIM_STATE)& Q);
    UpdateResult solveUpdate(const M6D& HTH, const VD(6)& HTz, const VD(DIM_STATE)& state_delta) const;
    void commitPosterior(const MD(DIM_STATE, DIM_STATE)& posterior_cov);
private:
    MD(DIM_STATE, DIM_STATE) cov_;
};
};

#endif
