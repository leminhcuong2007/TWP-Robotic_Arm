#include <cmath>
#include <cstdio>
#include <random>

#include "puma/dh.hpp"
#include "puma/ik_numeric.hpp"
#include "puma/kinematics.hpp"

int main() {
    const int N = 1000;
    const double pose_tol = 1e-6;

    std::mt19937 rng(1);
    std::array<std::uniform_real_distribution<double>, 6> dists;
    for (int i = 0; i < 6; ++i)
        dists[i] = std::uniform_real_distribution<double>(puma::PUMA560_DH[i].qmin,
                                                          puma::PUMA560_DH[i].qmax);

    int solved = 0, bad = 0;
    double max_pose_err = 0.0;

    for (int n = 0; n < N; ++n) {
        // Target: FK of a random configuration, so it's reachable.
        puma::JointVector q_true;
        for (int i = 0; i < 6; ++i) q_true(i) = dists[i](rng);
        const Eigen::Matrix4d target = puma::forward(q_true);

        // Seed: a different random configuration, to test real convergence.
        puma::JointVector seed;
        for (int i = 0; i < 6; ++i) seed(i) = dists[i](rng);

        auto result = puma::solveNumericIK(target, seed);
        if (!result) continue;  // counted below

        ++solved;
        const double err = (puma::forward(*result) - target).cwiseAbs().maxCoeff();
        max_pose_err = std::max(max_pose_err, err);
        if (err > pose_tol) ++bad;
    }

    const double rate = 100.0 * solved / N;
    std::printf("targets:           %d\n", N);
    std::printf("solved:            %d (%.1f%%)\n", solved, rate);
    std::printf("max pose error:    %.3e (tolerance %.0e)\n", max_pose_err, pose_tol);
    std::printf("solutions off:     %d\n", bad);

    return (rate >= 95.0 && bad == 0) ? 0 : 1;
}