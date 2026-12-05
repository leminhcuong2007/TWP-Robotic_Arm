// tests/test_ik_fitted.cpp
// Analytic IK round trip for the fitted model in dh.hpp.
// Criteria fixed before the run (date: [fill in]):
//   targets: 5000 random joint vectors within limits, seed 7
//   target frame: DH frame 6 (forwardAllFrames(q)[6]), not the tool-mapped end frame
//   pass per target: at least one solution with pose error <= 1e-6 and joints matching q (mod 2pi)
//   pass overall: every target passes
#include <array>
#include <cmath>
#include <cstdio>
#include <random>

#include "puma/dh.hpp"
#include "puma/ik_analytic.hpp"
#include "puma/kinematics.hpp"

namespace {
double wrapPi(double a) {
    const double two_pi = 2.0 * puma::detail::kPi;
    a = std::fmod(a + puma::detail::kPi, two_pi);
    if (a < 0.0) a += two_pi;
    return a - puma::detail::kPi;
}
}  // namespace

int main() {
    const int N = 5000;
    const double tol = 1e-6;

    std::mt19937 rng(7);
    std::array<std::uniform_real_distribution<double>, 6> dists;
    for (int i = 0; i < 6; ++i)
        dists[i] = std::uniform_real_distribution<double>(puma::PUMA560_DH[i].qmin,
                                                          puma::PUMA560_DH[i].qmax);

    int no_solution = 0, not_recovered = 0, targets_passed = 0;
    std::size_t total_solutions = 0;
    double max_pose_err = 0.0;

    for (int n = 0; n < N; ++n) {
        puma::JointVector q;
        for (int i = 0; i < 6; ++i) q(i) = dists[i](rng);
        const Eigen::Matrix4d target = puma::forwardAllFrames(q)[6];

        const auto sols = puma::solveAnalyticIK(target);
        if (sols.empty()) { ++no_solution; continue; }
        total_solutions += sols.size();

        bool recovered = false;
        for (const auto& s : sols) {
            const Eigen::Matrix4d T = puma::forwardAllFrames(s)[6];
            const double err = (T - target).cwiseAbs().maxCoeff();
            max_pose_err = std::max(max_pose_err, err);
            bool same = true;
            for (int i = 0; i < 6 && same; ++i)
                if (std::fabs(wrapPi(s(i) - q(i))) > tol) same = false;
            if (err <= tol && same) recovered = true;
        }
        if (recovered) ++targets_passed;
        else ++not_recovered;
    }

    std::printf("targets:            %d\n", N);
    std::printf("no solution:        %d\n", no_solution);
    std::printf("q not recovered:    %d\n", not_recovered);
    std::printf("targets passed:     %d / %d\n", targets_passed, N);
    std::printf("max pose error:     %.3e (tolerance %.0e)\n", max_pose_err, tol);
    std::printf("solutions per target (avg): %.2f\n",
                N - no_solution > 0 ? double(total_solutions) / (N - no_solution) : 0.0);

    const bool pass = targets_passed == N;
    std::printf("%s\n", pass ? "ALL PASS" : "FAILURES");
    return pass ? 0 : 1;
}