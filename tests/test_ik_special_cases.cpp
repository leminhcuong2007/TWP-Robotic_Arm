#include <cmath>
#include <cstdio>
#include <limits>

#include "puma/dh.hpp"
#include "puma/ik_analytic.hpp"
#include "puma/kinematics.hpp"

namespace {

int g_failed = 0;

void check(bool ok, const char* name, const char* detail = "") {
    std::printf("[%s] %s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) ++g_failed;
}

// Every solution must be finite and reproduce the target pose.
bool allValid(const std::vector<puma::JointVector>& sols, const Eigen::Matrix4d& target) {
    for (const auto& s : sols) {
        if (!s.allFinite()) return false;
        if ((puma::forward(s) - target).cwiseAbs().maxCoeff() > 1e-6) return false;
    }
    return true;
}

Eigen::Matrix4d poseAt(double x, double y, double z) {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T(0, 3) = x;
    T(1, 3) = y;
    T(2, 3) = z;
    return T;
}

}  // namespace

int main() {
    // 1. Target far beyond the arm's reach: no solutions.
    {
        auto sols = puma::solveAnalyticIK(poseAt(3.0, 0.0, 0.0));
        check(sols.empty(), "far_out_of_reach_returns_empty");
    }

    // 2. Target just beyond reach (about 1.5 m from the base): no solutions.
    {
        auto sols = puma::solveAnalyticIK(poseAt(1.5, 0.0, puma::PUMA560_DH[0].d));
        check(sols.empty(), "beyond_max_reach_returns_empty");
    }

    // 3. Target inside the base's inner dead zone (|d3| > radius): no solutions.
    {
        auto sols = puma::solveAnalyticIK(poseAt(0.01, 0.0, puma::PUMA560_DH[0].d));
        check(sols.empty() || allValid(sols, poseAt(0.01, 0.0, puma::PUMA560_DH[0].d)),
              "inner_dead_zone_no_garbage");
    }

    // 4. Non-finite targets: empty result, no NaN, no crash.
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();
        check(puma::solveAnalyticIK(poseAt(nan, 0.0, 0.5)).empty(), "nan_target_returns_empty");
        check(puma::solveAnalyticIK(poseAt(inf, 0.0, 0.5)).empty(), "inf_target_returns_empty");
    }

    // 5. Exact wrist singularity (theta5 = 0): solutions exist and are valid.
    {
        puma::JointVector q;
        q << 0.3, 0.5, -0.7, 0.2, 0.0, 0.4;
        const auto T = puma::forward(q);
        auto sols = puma::solveAnalyticIK(T);
        check(!sols.empty() && allValid(sols, T), "wrist_singularity_valid");
    }

    // 6. Near-singular (theta5 = 1e-10): same guarantees, no blow-up.
    {
        puma::JointVector q;
        q << 0.3, 0.5, -0.7, 0.2, 1e-10, 0.4;
        const auto T = puma::forward(q);
        auto sols = puma::solveAnalyticIK(T);
        check(!sols.empty() && allValid(sols, T), "near_wrist_singularity_valid");
    }

    // 7. Joint-limit corners: each joint at its min and max, others at zero.
    {
        int bad = 0;
        for (int i = 0; i < 6; ++i) {
            for (double lim : {puma::PUMA560_DH[i].qmin, puma::PUMA560_DH[i].qmax}) {
                puma::JointVector q = puma::JointVector::Zero();
                q(i) = lim;
                const auto T = puma::forward(q);
                auto sols = puma::solveAnalyticIK(T);
                if (sols.empty() || !allValid(sols, T)) ++bad;
            }
        }
        check(bad == 0, "joint_limit_corners_valid", bad ? "(some failed)" : "");
    }

    // 8. Every returned solution respects the joint limits.
    {
        bool ok = true;
        for (int n = 0; n < 500 && ok; ++n) {
            puma::JointVector q = puma::JointVector::Zero();
            q(1) = 0.1 * n / 500.0;
            q(3) = 0.01 * n;
            for (const auto& s : puma::solveAnalyticIK(puma::forward(q))) {
                for (int i = 0; i < 6; ++i) {
                    if (s(i) < puma::PUMA560_DH[i].qmin - 1e-9 ||
                        s(i) > puma::PUMA560_DH[i].qmax + 1e-9) ok = false;
                }
            }
        }
        check(ok, "solutions_respect_joint_limits");
    }

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}
