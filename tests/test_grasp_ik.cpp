#include <array>
#include <cstdio>
#include <random>

#include "puma/dh.hpp"
#include "puma/grasp_ik.hpp"
#include "puma/kinematics.hpp"

namespace {

int g_failed = 0;

void check(bool ok, const char* name) {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++g_failed;
}

}  // namespace

int main() {
    using namespace puma;

    // 1. The touch point lies on joint 6's axis, so q6 does not move it.
    JointVector a = JointVector::Zero();
    JointVector b = a;
    b(5) = 1.3;
    const double q6_shift = (touchPoint(a) - touchPoint(b)).norm();
    std::printf("touch point shift under q6 = 1.3 rad: %.3e m\n", q6_shift);
    check(q6_shift < 1e-12, "q6_does_not_move_touch_point");

    // 2. Reachable touch points: sample joints inside the limits, take their touch point as the
    //    target, and solve from a random seed. The solution must reproduce the target.
    std::mt19937 rng(7);
    std::array<std::uniform_real_distribution<double>, 6> dists;
    for (int i = 0; i < 6; ++i)
        dists[i] = std::uniform_real_distribution<double>(PUMA560_DH[i].qmin, PUMA560_DH[i].qmax);

    const int N = 300;
    int solved = 0, bad = 0;
    for (int n = 0; n < N; ++n) {
        JointVector qt;
        for (int i = 0; i < 6; ++i) qt(i) = dists[i](rng);
        const Eigen::Vector3d target = touchPoint(qt);

        JointVector seed;
        for (int i = 0; i < 6; ++i) seed(i) = dists[i](rng);

        const std::optional<JointVector> sol = solvePositionIK(target, seed);
        if (!sol) continue;
        ++solved;
        if ((touchPoint(*sol) - target).norm() > 1e-6) ++bad;
    }
    const double rate = 100.0 * solved / N;
    std::printf("reachable touch points solved: %d / %d (%.1f%%), bad solutions: %d\n",
                solved, N, rate, bad);
    check(rate >= 95.0, "reachable_targets_solved_95pct");
    check(bad == 0, "solutions_reach_target");

    // 3. A target 3 m away is unreachable.
    const std::optional<JointVector> far =
        solvePositionIK(Eigen::Vector3d(3.0, 0.0, 0.0), JointVector::Zero());
    check(!far.has_value(), "unreachable_target_rejected");

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}