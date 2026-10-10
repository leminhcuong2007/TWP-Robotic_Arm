#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

#include "puma/dh.hpp"
#include "puma/jacobian.hpp"
#include "puma/kinematics.hpp"

namespace {

// Rotation difference to angular velocity: skew part of dR * R^T.
Eigen::Vector3d rotationToOmega(const Eigen::Matrix3d& dR, const Eigen::Matrix3d& R) {
    const Eigen::Matrix3d W = dR * R.transpose();
    return Eigen::Vector3d(W(2, 1), W(0, 2), W(1, 0));
}

}  // namespace

int main() {
    const double h = 1e-6;
    const double tol = 1e-5;
    const int N = 2000;

    std::mt19937 rng(0);
    std::array<std::uniform_real_distribution<double>, 6> dists;
    for (int i = 0; i < 6; ++i)
        dists[i] = std::uniform_real_distribution<double>(puma::PUMA560_DH[i].qmin,
                                                          puma::PUMA560_DH[i].qmax);

    double max_err = 0.0;

    for (int n = 0; n < N; ++n) {
        puma::JointVector q;
        for (int i = 0; i < 6; ++i) q(i) = dists[i](rng);

        const puma::Jacobian J = puma::geometricJacobian(q);
        const Eigen::Matrix4d T0 = puma::forward(q);

        for (int j = 0; j < 6; ++j) {
            puma::JointVector qp = q, qm = q;
            qp(j) += h;
            qm(j) -= h;

            const Eigen::Matrix4d Tp = puma::forward(qp);
            const Eigen::Matrix4d Tm = puma::forward(qm);

            const Eigen::Vector3d dp = (Tp.block<3, 1>(0, 3) - Tm.block<3, 1>(0, 3)) / (2 * h);
            const Eigen::Vector3d w = rotationToOmega(
                (Tp.block<3, 3>(0, 0) - Tm.block<3, 3>(0, 0)) / (2 * h), T0.block<3, 3>(0, 0));

            for (int r = 0; r < 3; ++r) {
                max_err = std::max(max_err, std::fabs(dp(r) - J(r, j)));
                max_err = std::max(max_err, std::fabs(w(r) - J(r + 3, j)));
            }
        }
    }

    std::printf("configurations: %d\n", N);
    std::printf("max error:      %.3e (tolerance %.0e)\n", max_err, tol);

    return max_err < tol ? 0 : 1;
}