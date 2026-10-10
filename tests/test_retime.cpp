#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

#include "puma/collision/capsule_checker.hpp"
#include "puma/kinematics.hpp"
#include "puma/planning/retime.hpp"
#include "puma/types.hpp"

namespace {

int g_failed = 0;

void check(bool ok, const char* name) {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++g_failed;
}

}  // namespace

int main() {
    using namespace puma;

    JointVector a, b, c;
    a << 0.0, 0.5, -0.5, 0.0, 0.0, 0.0;
    b << 0.3, 0.8, -0.9, 0.2, 0.3, 0.1;
    c << 0.6, 1.0, -1.2, 0.4, 0.2, 0.2;

    const std::size_t N = 101;  // samples per segment; b is at index N-1 = 100
    const RetimeResult r = retimeWaypoints({a, b, c}, N);
    check(r.ok, "retime_ok_in_free_space");
    if (!r.ok) {
        std::printf("\nFAILURES (1 failed)\n");
        return 1;
    }

    // 1. Endpoints exact.
    check((r.q.front() - a).norm() < 1e-12 && (r.q.back() - c).norm() < 1e-12,
          "endpoints_exact");

    // 2. The waypoint is hit exactly, at the expected index.
    check((r.q[N - 1] - b).norm() < 1e-12, "waypoint_hit_exactly");

    // 3. Near rest at the waypoint: the step on either side is tiny next to a mid-segment step.
    const double mid_step = (r.q[51] - r.q[50]).cwiseAbs().maxCoeff();
    const double after_b = (r.q[N] - r.q[N - 1]).cwiseAbs().maxCoeff();
    const double before_b = (r.q[N - 1] - r.q[N - 2]).cwiseAbs().maxCoeff();
    check(after_b < 0.05 * mid_step && before_b < 0.05 * mid_step, "at_rest_at_waypoint");

    // 4. Peak speed of the quintic is 1.875 * segment size / (N-1). No step may exceed it.
    const double dmax = std::max((b - a).cwiseAbs().maxCoeff(), (c - b).cwiseAbs().maxCoeff());
    const double bound = 1.875 * dmax / static_cast<double>(N - 1) + 1e-12;
    double worst = 0.0;
    for (std::size_t i = 1; i < r.q.size(); ++i) {
        worst = std::max(worst, (r.q[i] - r.q[i - 1]).cwiseAbs().maxCoeff());
    }
    check(worst <= bound, "step_within_quintic_peak_speed");

    // 5. A waypoint inside an obstacle is rejected.
    const Vec3 c_flange = forward(c).block<3, 1>(0, 3);
    CapsuleChecker blocked({Sphere{c_flange, 0.05}});
    const RetimeResult hit = retimeWaypoints({a, b, c}, N, blocked);
    check(!hit.ok && std::string(hit.reason) == "collision", "blocked_waypoint_rejected");

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}
