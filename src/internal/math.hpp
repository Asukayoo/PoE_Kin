#pragma once
#include "common.hpp"

namespace poe {

inline M3d skew(const V3d& w) {
    M3d w_hat = M3d::Zero();
    w_hat(0, 1) = -w(2);
    w_hat(0, 2) = w(1);
    w_hat(1, 0) = w(2);
    w_hat(1, 2) = -w(0);
    w_hat(2, 0) = -w(1);
    w_hat(2, 1) = w(0);
    return w_hat;
}

inline M3d so3toSO3(const V3d& w, double theta) {
    M3d R = M3d::Identity();
    if (theta < 1e-12) {
        return R;
    }
    M3d w_hat = skew(w);
    // w 为单位旋转轴 ω
    R = R + w_hat * sin(theta) + w_hat * w_hat * (1 - cos(theta));
    return R;
}

inline M4d se3toSE3(const V6d& xi, double theta) {
    M4d T = M4d::Identity();
    if (theta < 1e-12) {
        return T;
    }
    const V3d w = xi.head<3>();
    const V3d v = xi.tail<3>();
    T.block<3, 3>(0, 0) = so3toSO3(w, theta);
    if (w.squaredNorm() < 1e-24) {
        T.block<3, 1>(0, 3) = v * theta;
    } else {
        const M3d w_hat = skew(w);
        // p = G(θ)v, G = Iθ + (1-cosθ)[ω]× + (θ-sinθ)[ω]×²
        const M3d G = M3d::Identity() * theta + w_hat * (1 - cos(theta)) +
                      w_hat * w_hat * (theta - sin(theta));
        T.block<3, 1>(0, 3) = G * v;
    }
    return T;
}

inline M4d SE3_inv(const M4d& T) {
    M4d T_inv = M4d::Identity();
    T_inv.block<3, 3>(0, 0) = T.block<3, 3>(0, 0).transpose();
    T_inv.block<3, 1>(0, 3) = -T.block<3, 3>(0, 0).transpose() * T.block<3, 1>(0, 3);
    return T_inv;
}

inline M4d SE3_mul(const M4d& T1, const M4d& T2) {
    M4d T = M4d::Identity();
    T.block<3, 3>(0, 0) = T1.block<3, 3>(0, 0) * T2.block<3, 3>(0, 0);
    T.block<3, 1>(0, 3) = T1.block<3, 3>(0, 0) * T2.block<3, 1>(0, 3) + T1.block<3, 1>(0, 3);
    return T;
}

inline M6d Ad(const M4d& T) {
    const M3d R = T.block<3, 3>(0, 0);
    const V3d p = T.block<3, 1>(0, 3);
    M6d Ad_T = M6d::Zero();
    Ad_T.block<3, 3>(0, 0) = R;
    Ad_T.block<3, 3>(3, 3) = R;
    Ad_T.block<3, 3>(3, 0) = skew(p) * R;
    return Ad_T;
}

inline M6d Ad_inv(const M4d& T) {
    return Ad(SE3_inv(T));
}

inline M6d Ad_mul(const M6d& Ad1, const M6d& Ad2) {
    return Ad1 * Ad2;
}

}