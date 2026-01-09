#ifndef EKF_H_
#define EKF_H_

#include "common/eigen_types.h"
#include "common/lio_state.h"

namespace Feyman_lio {

class EKF {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    EKF() {}
    ~EKF() {}

    void setCov(const MD(DIM_STATE, DIM_STATE)& cov);
    void setQ(const MD(DIM_NOISE, DIM_NOISE)& Q);
    void setG(const MD(DIM_STATE, DIM_NOISE)& G);
    MD(DIM_STATE, DIM_STATE) getCov() const;

    void predict(double dt, MD(DIM_STATE, DIM_STATE) Fx);
private:
    MD(DIM_STATE, DIM_STATE) cov;
    MD(DIM_STATE, DIM_NOISE) G;
    MD(DIM_NOISE, DIM_NOISE) Q;
};



};

#endif