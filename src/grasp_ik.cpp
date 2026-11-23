#include "puma/grasp_ik.hpp"
#include <Eigen/Cholesky>

#include <array>
#include <random>

#include "puma/dh.hpp"
#include "puma/jacobian.hpp"
#include "puma/kinematics.hpp"

namespace puma {
namespace {

// Cross-product matrix: skew(r) * w equals r x w.
Eigen::Matrix3d skew(const Eigen::Vector3d& r) {
    Eigen::Matrix3d S;
    S << 0.0, -r.z(), r.y(),
         r.z(), 0.0, -r.x(),
         -r.y(), r.x(), 0.0;
    return S;
}

// Linear Jacobian of the touch point, 3 x 6. The geometric Jacobian is taken at the flange
// origin pe. A point at offset r = p - pe moves as v_p = v_e + w x r = v_e - skew(r) * w.
Eigen::Matrix<double, 3, 6> touchJacobian(const JointVector& q, const Eigen::Vector3d& touch_local) {
    const Transform T = forward(q);
    const Eigen::Vector3d pe = T.block<3, 1>(0, 3);
    const Eigen::Vector3d p = T.block<3, 3>(0, 0) * touch_local + pe;
    const Jacobian J = geometricJacobian(q);
    return J.block<3, 6>(0, 0) - skew(p - pe) * J.block<3, 6>(3, 0);
}

void clampToLimits(JointVector& q) {
    for (int i = 0; i < 6; ++i)
        q(i) = std::clamp(q(i), PUMA560_DH[i].qmin, PUMA560_DH[i].qmax);
}

// One damped least-squares run from a given start. Joints stay within limits.
std::optional<JointVector> iterate(const Eigen::Vector3d& target, JointVector q,
                                   const Eigen::Vector3d& touch_local, const NumericIKOptions& opts) {
    clampToLimits(q);

    for (int it = 0; it < opts.max_iterations; ++it) {
        const Eigen::Vector3d e = target - touchPoint(q, touch_local);
        if (e.norm() < opts.tolerance) return q;

        const Eigen::Matrix<double, 3, 6> J = touchJacobian(q, touch_local);
        const Eigen::Matrix3d A =
            J * J.transpose() + opts.damping * opts.damping * Eigen::Matrix3d::Identity();
        Eigen::Matrix<double, 6, 1> dq = J.transpose() * A.ldlt().solve(e);

        const double n = dq.norm();
        if (n > opts.max_step) dq *= opts.max_step / n;

        q += dq;
        clampToLimits(q);
    }
    return std::nullopt;
}

}  // namespace

Eigen::Vector3d touchPoint(const JointVector& q, const Eigen::Vector3d& touch_local) {
    const Transform T = forward(q);
    return T.block<3, 3>(0, 0) * touch_local + T.block<3, 1>(0, 3);
}

std::optional<JointVector> solvePositionIK(const Eigen::Vector3d& target, const JointVector& seed,
                                           const Eigen::Vector3d& touch_local,
                                           const NumericIKOptions& opts) {
    if (auto sol = iterate(target, seed, touch_local, opts)) return sol;

    std::mt19937 rng(opts.rng_seed);
    std::array<std::uniform_real_distribution<double>, 6> dists;
    for (int i = 0; i < 6; ++i)
        dists[i] = std::uniform_real_distribution<double>(PUMA560_DH[i].qmin,
                                                          PUMA560_DH[i].qmax);

    for (int r = 0; r < opts.restarts; ++r) {
        JointVector start;
        for (int i = 0; i < 6; ++i) start(i) = dists[i](rng);
        if (auto sol = iterate(target, start, touch_local, opts)) return sol;
    }
    return std::nullopt;
}

}  // namespace puma
