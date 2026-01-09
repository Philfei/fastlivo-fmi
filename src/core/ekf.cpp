#include "ekf.h"

namespace Feyman_lio {

void EKF::setCov(const MD(DIM_STATE, DIM_STATE)& cov) {
    this->cov = cov;
}

void EKF::setQ(const MD(DIM_NOISE, DIM_NOISE)& Q) {
    this->Q = Q;
}

void EKF::setG(const MD(DIM_STATE, DIM_NOISE)& G) {
    this->G = G;
}

MD(DIM_STATE, DIM_STATE) EKF::getCov() const {
    return this->cov;
}

void EKF::predict(double dt, MD(DIM_STATE, DIM_STATE) Fx) {
    MD(DIM_STATE, DIM_STATE) phi;
    phi.setIdentity();
    phi += Fx * dt;

    this->cov = phi * this->cov * phi.transpose() + this->G * this->Q * this->G.transpose();
}


}