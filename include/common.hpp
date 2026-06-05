#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <vector>

namespace poe {
#define POW2(x) ((x) * (x)) 

constexpr double kPI = 3.14159265358979323846;
constexpr double k2PI = 2 * kPI;
constexpr double kHalfPI = kPI / 2;
constexpr double D2R = kPI / 180;
constexpr double R2D = 180 / kPI;

using V2d = Eigen::Vector2d;
using V3d = Eigen::Vector3d;
using V4d = Eigen::Vector4d;
using V5d = Eigen::Matrix<double, 5, 1>;
using V6d = Eigen::Matrix<double, 6, 1>;
using V7d = Eigen::Matrix<double, 7, 1>;
using Quatd = Eigen::Quaterniond;
using M2d = Eigen::Matrix2d;
using M3d = Eigen::Matrix3d;
using M4d = Eigen::Matrix4d;
using M6d = Eigen::Matrix<double, 6, 6>;
using VXd = Eigen::VectorXd;
using MXd = Eigen::MatrixXd;
struct PoEParams {
    std::vector<V3d> p;
    std::vector<V3d> w;
    std::vector<V3d> v;
    std::vector<V6d> S;
    M4d M;
    int dof;
};
}