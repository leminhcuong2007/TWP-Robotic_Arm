#include <cmath>
#include <cstdio>
#include <vector>

#include "puma/collision/collision_checker.hpp"
#include "puma/kinematics.hpp"
#include "puma/trajectory.hpp"

namespace {

int g_failed = 0;

void check(bool ok, const char* name) {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++g_failed;
}

// Collides when the end-effector is within r of center. Test-only stand-in for Phase 2.
class SphereChecker final : public puma::CollisionChecker {
public:
    SphereChecker(Eigen::Vector3d center, double r) : c_(center), r_(r) {}
    bool inCollision(const puma::JointVector& q) const override {
        return (puma::forward(q).block<3, 1>(0, 3) - c_).norm() < r_;
    }
private:
    Eigen::Vector3d c_;
    double r_;
};

bool isContinuous(const std::vector<puma::JointVector>& q, double max_step) {
    for (std::size_t i = 1; i < q.size(); ++i) {
        if ((q[i] - q[i - 1]).cwiseAbs().maxCoeff() > max_step) return false;
    }
    return true;
}

}  // namespace

int main() {
    puma::JointVector qa, qb;
    qa << 0.2, 0.5, -0.6, 0.3, 0.4, 0.1;
    qb << 0.25, 0.55, -0.5, 0.35, 0.3, 0.15;
    const Eigen::Matrix4d Ta = puma::forward(qa);
    const Eigen::Matrix4d Tb = puma::forward(qb);

    // Quintic joint path
    const auto qp = puma::quinticJointPath(qa, qb, 101);
    check(qp.ok && (qp.q.front() - qa).norm() < 1e-12 && (qp.q.back() - qb).norm() < 1e-12,
          "quintic_endpoints_exact");
    check(qp.ok && (qp.q[1] - qp.q[0]).norm() < 0.01 * (qp.q[51] - qp.q[50]).norm(),
          "quintic_zero_velocity_at_start");

    // Cartesian line, no obstacles
    const puma::CartesianOptions opts;
    const auto line = puma::cartesianLine(qa, Tb, opts);
    check(line.ok, "cartesian_line_found");
    check(line.ok && isContinuous(line.q, opts.max_joint_step), "cartesian_line_continuous");
    check(line.ok && (puma::forward(line.q.back()) - Tb).cwiseAbs().maxCoeff() < 1e-6,
          "cartesian_endpoint_matches_target");

    // Obstacle on the line's midpoint: must fail partway, not at the start
    const Eigen::Vector3d mid = 0.5 * (Ta.block<3, 1>(0, 3) + Tb.block<3, 1>(0, 3));
    const SphereChecker blocked(mid, 0.01);
    const auto hit = puma::cartesianLine(qa, Tb, opts, blocked);
    check(!hit.ok && hit.fail_step > 0, "obstacle_on_line_rejected");

    // Same line with the obstacle far away: accepted
    const SphereChecker far(Eigen::Vector3d(5.0, 5.0, 5.0), 0.1);
    check(puma::cartesianLine(qa, Tb, opts, far).ok, "far_obstacle_accepted");

    // Target outside reach: rejected
    Eigen::Matrix4d unreachable = Eigen::Matrix4d::Identity();
    unreachable(0, 3) = 3.0;
    check(!puma::cartesianLine(qa, unreachable, opts).ok, "unreachable_target_rejected");

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}
