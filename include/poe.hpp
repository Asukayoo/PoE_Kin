#pragma once
#include "common.hpp"
#include <vector>

namespace poe {

class PoE_Kin {
public:
    PoE_Kin(const std::vector<V3d> p, const std::vector<V3d> w, const M4d& M);
    ~PoE_Kin();
    M4d FK(const VXd& q);
    MXd Jacob(const VXd& q);

private:
    PoEParams poe_;
};

}  // namespace poe
