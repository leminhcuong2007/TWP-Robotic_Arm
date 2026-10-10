#include <cstdio>
#include <vector>

#include "puma/collision/capsule_checker.hpp"
#include "puma/kinematics.hpp"
#include "puma/planning/smoothing.hpp"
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

    // Straight line from a to b, with an alternating zigzag added to every
    // interior sample. Free space, so the zigzag is pure waste.
    JointVector a, b;
    a << 0.0, 0.5, -0.5, 0.0, 0.0, 0.0;
    b << 0.5, 1.0, -1.0, 0.3, 0.4, 0.2;
    std::vector<JointVector> zig;
    const int n = 40;
    for (int k = 0; k <= n; ++k) {
        const double s = static_cast<double>(k) / n;
        JointVector q = a + (b - a) * s;
        if (k > 0 && k < n) q(0) += (k % 2 == 0 ? 0.08 : -0.08);
        zig.push_back(q);
    }

    CapsuleChecker none({});
    const double before = pathLength(zig);
    const std::vector<JointVector> smooth = smoothPath(zig, none);
    const double after = pathLength(smooth);

    std::printf("length before: %.4f rad, after: %.4f rad\n", before, after);
    check(after < before, "smoothed_path_shorter");

    // Endpoints are preserved exactly.
    check((smooth.front() - a).norm() < 1e-12 && (smooth.back() - b).norm() < 1e-12,
          "endpoints_preserved");

    // Every sample collision-free, and steps no larger than the edge spacing.
    bool free_ok = true, step_ok = true;
    SmoothOptions o;
    for (std::size_t i = 0; i < smooth.size(); ++i) {
        if (none.collidingLink(smooth[i]) >= 0) free_ok = false;
        if (i > 0 && (smooth[i] - smooth[i - 1]).cwiseAbs().maxCoeff() > o.edge_step + 1e-9)
            step_ok = false;
    }
    check(free_ok, "all_samples_free");
    check(step_ok, "steps_within_edge_spacing");

    // With a sphere that blocks the zigzag's detours but not the straight line,
    // the shortcut must not cut through the obstacle.
    const Eigen::Matrix4d Ta = forward(a);
    const Eigen::Matrix4d Tb = forward(b);
    const Vec3 mid = 0.5 * (Ta.block<3, 1>(0, 3) + Tb.block<3, 1>(0, 3));
    CapsuleChecker blocked({Sphere{mid + Vec3(0.0, 0.0, 0.25), 0.05}});
    std::vector<JointVector> safe;
    safe.push_back(a);
    safe.push_back(b);
    const std::vector<JointVector> out = smoothPath(safe, blocked);
    bool clear = true;
    for (const JointVector& q : out) {
        if (blocked.collidingLink(q) >= 0) clear = false;
    }
    check(clear, "smoothing_keeps_path_clear");

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}
