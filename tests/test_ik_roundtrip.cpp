#include <algorithm>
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
    for (int i = 0; i < 6; ++i) {
        dists[i] = std::uniform_real_distribution<double>(puma::PUMA560_DH[i].qmin,
                                                          puma::PUMA560_DH[i].qmax);
    }

    int no_solution = 0, bad_fk = 0, missing_q = 0;
    std::size_t total = 0, max_count = 0;

    for (int n = 0; n < N; ++n) {
        puma::JointVector q;
        for (int i = 0; i < 6; ++i) q(i) = dists[i](rng);
        const Eigen::Matrix4d target = puma::forward(q);

        const auto sols = puma::solveAnalyticIK(target);
        if (sols.empty()) {
            ++no_solution;
            continue;
        }
        total += sols.size();
        max_count = std::max(max_count, sols.size());

        bool found = false;
        for (const auto& s : sols) {
            if (!s.allFinite() || (puma::forward(s) - target).cwiseAbs().maxCoeff() > tol) {
                ++bad_fk;
            }
            bool same = true;
            for (int i = 0; i < 6 && same; ++i) {
                if (std::fabs(wrapPi(s(i) - q(i))) > tol) same = false;
            }
            found = found || same;
        }
        if (!found) ++missing_q;
    }

    // Wrist singularity (theta5 = 0): joints 4 and 6 are coupled, so check FK only.
    puma::JointVector qs;
    qs << 0.3, 0.5, -0.7, 0.2, 0.0, 0.4;
    const Eigen::Matrix4d ts = puma::forward(qs);
    const auto ss = puma::solveAnalyticIK(ts);
    bool singular_ok = !ss.empty();
    for (const auto& s : ss) {
        if (!s.allFinite() || (puma::forward(s) - ts).cwiseAbs().maxCoeff() > tol) {
            singular_ok = false;
        }
    }

    const int solved = N - no_solution;
    std::printf("targets:              %d\n", N);
    std::printf("no solution found:    %d\n", no_solution);
    std::printf("solutions failing FK: %d\n", bad_fk);
    std::printf("q not recovered:      %d\n", missing_q);
    if (solved > 0) {
        std::printf("avg solutions/target: %.2f (max %zu)\n",
                    static_cast<double>(total) / solved, max_count);
    }
    std::printf("singular target:      %zu solutions, %s\n", ss.size(),
                singular_ok ? "all valid" : "FAILED");

    const bool pass = no_solution == 0 && bad_fk == 0 && missing_q == 0 && singular_ok;
    return pass ? 0 : 1;
}
