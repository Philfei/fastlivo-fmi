#ifndef LIO_STATE_H_
#define LIO_STATE_H_

#include "eigen_types.h"
#include "core/math.hpp"

namespace Feyman_lio {

#define G_m_s2 (9.80)
#define DIM_STATE (18)
#define DIM_NOISE (12)
#define INIT_COV (0.01)

struct LioState {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    LioState() {
        this->rot = M3D::Identity();
        this->pos = V3D::Zero();
        this->vel = V3D::Zero();
        this->bias_g = V3D::Zero();
        this->bias_a = V3D::Zero();
        this->gravity = V3D::Zero();
        this->cov = MD(DIM_STATE, DIM_STATE)::Identity() * INIT_COV;
        this->cov.block<9, 9>(9, 9) = MD(9, 9)::Identity() * 0.00001;
        this->cov_extR = M3D::Identity() *  1e-6;
        this->cov_extT = M3D::Identity() *  1e-6;
    }

    LioState(const LioState& other) {
        this->rot = other.rot;
        this->pos = other.pos;
        this->vel = other.vel;
        this->bias_g = other.bias_g;
        this->bias_a = other.bias_a;
        this->gravity = other.gravity;
        this->cov = other.cov;
    }

    LioState& operator=(const LioState& other) {
        if (this == &other) {
            return *this;
        }
        this->rot = other.rot;
        this->pos = other.pos;
        this->vel = other.vel;
        this->bias_g = other.bias_g;
        this->bias_a = other.bias_a;
        this->gravity = other.gravity;
        this->cov = other.cov;
        return *this;
    }

    LioState operator+(const MD(DIM_STATE, 1)& delta) const {
        LioState a;
        a.rot = this->rot * Exp(delta(0, 0), delta(1, 0), delta(2, 0));
        a.pos = this->pos + delta.block<3, 1>(3, 0);
        a.vel = this->vel + delta.block<3, 1>(6, 0);
        a.bias_g = this->bias_g + delta.block<3, 1>(9, 0);
        a.bias_a = this->bias_a + delta.block<3, 1>(12, 0);
        a.gravity = this->gravity + delta.block<3, 1>(15, 0);

        a.cov = this->cov;
        return a;
    }

    LioState& operator+=(const MD(DIM_STATE, 1)& delta) {
        this->rot = this->rot * Exp(delta(0, 0), delta(1, 0), delta(2, 0));
        this->pos += delta.block<3, 1>(3, 0);
        this->vel += delta.block<3, 1>(6, 0);
        this->bias_g += delta.block<3, 1>(9, 0);
        this->bias_a += delta.block<3, 1>(12, 0);
        this->gravity += delta.block<3, 1>(15, 0);
        return *this;
    }

    MD(DIM_STATE, 1) operator-(const LioState& other) {
        MD(DIM_STATE, 1) a;
        M3D rotd(other.rot.transpose() * this->rot);
        a.block<3, 1>(0, 0) = Log(rotd);
        a.block<3, 1>(3, 0) = this->pos - other.pos;
        a.block<3, 1>(6, 0) = this->vel - other.vel;
        a.block<3, 1>(9, 0) = this->bias_g - other.bias_g;
        a.block<3, 1>(12, 0) = this->bias_a - other.bias_a;
        a.block<3, 1>(15, 0) = this->gravity - other.gravity;
        return a;
    }

    M3D rot;
    V3D pos;
    V3D vel;
    V3D bias_g;
    V3D bias_a;
    V3D gravity;
    MD(DIM_STATE, DIM_STATE) cov;
    M3D cov_extR;
    M3D cov_extT;
};

}

#endif
