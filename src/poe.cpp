#include "poe.hpp"
#include "internal/math.hpp"

#include <stdexcept>

namespace poe {

PoE_Kin::PoE_Kin(const std::vector<V3d> p, const std::vector<V3d> w, const M4d& M) {
    int dof = p.size();
    if (dof != w.size()) {
        throw std::invalid_argument("p and w must have the same size");
    }
    poe_.p = p;
    poe_.w = w;
    poe_.M = M;
    poe_.dof = dof;
    poe_.v.resize(dof);
    poe_.S.resize(dof);
    for (int i = 0; i < dof; ++i) {
        poe_.v[i] = -w[i].cross(p[i]);
        poe_.S[i].head<3>() = poe_.w[i];
        poe_.S[i].tail<3>() = poe_.v[i];
    }
}

PoE_Kin::~PoE_Kin() = default;

M4d PoE_Kin::FK(const VXd& q) {
    if (q.size() != poe_.dof) {
        throw std::invalid_argument("q must have the same size as dof");
    }
    M4d T = M4d::Identity();
    for (int i = 0; i < poe_.dof; ++i) {
        T = SE3_mul(T, se3toSE3(poe_.S[i], q[i]));
    }
    T = SE3_mul(T, poe_.M);
    return T;
}

MXd PoE_Kin::Jacob(const VXd& q) {
    if (q.size() != poe_.dof) {
        throw std::invalid_argument("q must have the same size as dof");
    }
    MXd J = MXd::Zero(6, poe_.dof);
    M4d T = M4d::Identity();
    for (int i = 0; i < poe_.dof; ++i) {
        J.col(i) = Ad(T) * poe_.S[i];
        T = SE3_mul(T, se3toSE3(poe_.S[i], q[i]));
    }
    return J;
}

}  // namespace poe