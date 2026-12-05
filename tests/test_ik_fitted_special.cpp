// Analytic IK singularities and limits, fitted model (include/puma/dh.hpp).
// Criteria fixed before the run (date: [fill in]):
//   target frame: DH frame 6 (forwardAllFrames(q)[6])
//   per case, pass if ALL hold:
//     - every returned solution is finite (no NaN/Inf)
//     - every returned solution has pose error <= 1e-6 against the target
//     - if the case is unreachable, the returned list is empty
//   case list is fixed in this file and is not changed after the run.
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

#include "puma/dh.hpp"
#include "puma/ik_analytic.hpp"
#include "puma/kinematics.hpp"

namespace {

struct Case {
    std::string name;
    puma::JointVector q;   // generating joint vector (ignored when unreachable)
    bool unreachable;
    bool nan_target;
};

bool allValid(const std::vector<puma::JointVector>& sols, const Eigen::Matrix4d& target) {
    for (const auto& s : sols) {
        if (!s.allFinite()) return false;
        const Eigen::Matrix4d T = puma::forwardAllFrames(s)[6];
        if ((T - target).cwiseAbs().maxCoeff() > 1e-6) return false;
    }
    return true;
}

}  // namespace

int main() {
    std::vector<Case> cases;

    // Interior configurations: wrist, elbow, shoulder variants (5 cases).
    puma::JointVector c;
    c << 0.3, 0.5, -0.7, 0.2, 0.4, 0.1;
    cases.push_back({"generic_A", c, false, false});
    c << 0.3, 0.5, -0.7, 0.2, 0.0, 0.4;
    cases.push_back({"wrist_singular_q5_0", c, false, false});
    c << 0.3, 0.5, -0.7, 0.2, 1e-10, 0.4;
    cases.push_back({"near_singular_q5_1e-10", c, false, false});
    c << -0.6, -0.4, 0.9, -0.5, -0.3, 0.7;
    cases.push_back({"generic_B_left_shoulder", c, false, false});
    c << 0.9, 1.0, -1.2, 0.1, 0.8, -0.2;
    cases.push_back({"generic_C_elbow_variant", c, false, false});

    // Joint-limit corners: each joint at its min and max, others at zero (12 cases).
    for (int i = 0; i < 6; ++i) {
        for (int end = 0; end < 2; ++end) {
            puma::JointVector q = puma::JointVector::Zero();
            q(i) = (end == 0) ? puma::PUMA560_DH[i].qmin : puma::PUMA560_DH[i].qmax;
            const std::string name = "limit_corner_j" + std::to_string(i + 1) +
                                     (end == 0 ? "_min" : "_max");
            cases.push_back({name, q, false, false});
        }
    }

    // Unreachable and invalid targets (2 cases).
    cases.push_back({"unreachable_3m", puma::JointVector::Zero(), true, false});
    cases.push_back({"nan_target", puma::JointVector::Zero(), true, true});

    int passed = 0;
    for (const Case& cs : cases) {
        Eigen::Matrix4d target = Eigen::Matrix4d::Identity();
        if (cs.unreachable) {
            target(0, 3) = cs.nan_target ? std::numeric_limits<double>::quiet_NaN() : 3.0;
        } else {
            target = puma::forwardAllFrames(cs.q)[6];
        }

        const auto sols = puma::solveAnalyticIK(target);
        const bool ok = cs.unreachable ? sols.empty()
                                       : (!sols.empty() && allValid(sols, target));
        if (ok) ++passed;
        std::printf("[%s] %-28s solutions=%zu\n", ok ? "PASS" : "FAIL",
                    cs.name.c_str(), sols.size());
    }

    const int total = static_cast<int>(cases.size());
    std::printf("\ncases passed: %d / %d\n", passed, total);
    std::printf("%s\n", passed == total ? "ALL PASS" : "FAILURES");
    return passed == total ? 0 : 1;
}