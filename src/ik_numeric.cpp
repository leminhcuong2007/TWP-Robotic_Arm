#include "puma/ik_numeric.hpp"

#include <algorithm>
#include <cmath>
#include <random>

#include <Eigen/Geometry>  // AngleAxis for the rotation error

#include "puma/dh.hpp"
#include "puma/jacobian.hpp"
#include "puma/kinematics.hpp"

namespace puma {
namespace {

// 6D error: position difference, and rotation error as an axis-angle vector.
Eigen::Matrix<double, 6, 1> poseError(const Transform& target, const Transform& current) {
    Eigen::Matrix<double, 6, 1> e;
    e.head<3>() = target.block<3, 1>(0, 3) - current.block<3, 1>(0, 3);

    const Eigen::Matrix3d Rerr = target.block<3, 3>(0, 0) * current.block<3, 3>(0, 0).transpose();
    const Eigen::AngleAxisd aa(Rerr);
    e.tail<3>() = aa.angle() * aa.axis();
    return e;
}

void clampToLimits(JointVector& q) {
    for (int i = 0; i < 6; ++i)
        q(i) = std::clamp(q(i), PUMA560_DH[i].qmin, PUMA560_DH[i].qmax);
}

// One damped least-squares run from a given start. Joints stay within limits.
std::optional<JointVector> iterate(const Transform& target, JointVector q,
                                   const NumericIKOptions& opts) {
    clampToLimits(q);

    for (int it = 0; it < opts.max_iterations; ++it) {
        const Transform T = forward(q);
        const Eigen::Matrix<double, 6, 1> e = poseError(target, T);

        if (e.norm() < opts.tolerance) return q;

        const Jacobian J = geometricJacobian(q);
        const Eigen::Matrix<double, 6, 6> A =
            J * J.transpose() +
            opts.damping * opts.damping * Eigen::Matrix<double, 6, 6>::Identity();
        Eigen::Matrix<double, 6, 1> dq = J.transpose() * A.ldlt().solve(e);

        const double n = dq.norm();
        if (n > opts.max_step) dq *= opts.max_step / n;

        q += dq;
        clampToLimits(q);
    }
    return std::nullopt;
}

}  // namespace

std::optional<JointVector> solveNumericIK(const Transform& target,
                                          const JointVector& seed,
                                          const NumericIKOptions& opts) {
    if (auto sol = iterate(target, seed, opts)) return sol;

    std::mt19937 rng(opts.rng_seed);
    std::array<std::uniform_real_distribution<double>, 6> dists;
    for (int i = 0; i < 6; ++i)
        dists[i] = std::uniform_real_distribution<double>(PUMA560_DH[i].qmin,
                                                          PUMA560_DH[i].qmax);

    for (int r = 0; r < opts.restarts; ++r) {
        JointVector start;
        for (int i = 0; i < 6; ++i) start(i) = dists[i](rng);
        if (auto sol = iterate(target, start, opts)) return sol;
    }
    return std::nullopt;
}

}  // namespace puma
