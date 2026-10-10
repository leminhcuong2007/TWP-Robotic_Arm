#include <cstdio>
#include <string>

#include "puma/collision/capsule_checker.hpp"
#include "puma/kinematics.hpp"
#include "puma/trajectory.hpp"

namespace {

int g_failed = 0;

void check(bool ok, const char* name) {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++g_failed;
}

// Find a point along the Cartesian line (30% to 70%) where a sphere of the
// given radius leaves the start pose clear. The arm's own links can sit
// close to the midpoint, so a fixed midpoint can block the start itself.
puma::Vec3 findBlockingPoint(const puma::JointVector& start,
                             const puma::Vec3& p0, const puma::Vec3& p1,
                             double radius, double& s_out) {
    for (double s = 0.30; s <= 0.70 + 1e-9; s += 0.02) {
        const puma::Vec3 c = p0 + s * (p1 - p0);
        puma::CapsuleChecker probe({puma::Sphere{c, radius}});
        if (!probe.inCollision(start)) {
            s_out = s;
            return c;
        }
    }
    s_out = 0.5;
    return p0 + 0.5 * (p1 - p0);
}

}  // namespace

int main() {
    using namespace puma;

    JointVector home;
    home << 0.0, 1.5707963267948966, -1.5707963267948966, 0.0, 0.0, 0.0;
    JointVector pick;
    pick << 0.2, 1.0, -0.8, 0.3, 0.5, 0.1;

    const Transform T_home = forward(home);
    const Transform T_pick = forward(pick);
    const Vec3 p0 = T_home.block<3, 1>(0, 3);
    const Vec3 p1 = T_pick.block<3, 1>(0, 3);

    CartesianOptions opts;
    opts.steps = 201;

    // 1. The line is free when there are no obstacles.
    CapsuleChecker none({});
    check(cartesianLine(home, T_pick, opts, none).ok, "free_line_accepted");

    // Choose the blocking point, and report where it is.
    double s = 0.0;
    const Vec3 block_center = findBlockingPoint(home, p0, p1, 0.05, s);
    std::printf("blocking point at s = %.2f of the line\n", s);
    check(!CapsuleChecker({Sphere{block_center, 0.05}}).inCollision(home),
          "start_clear_of_blocking_sphere");

    // 2. A sphere on the line rejects it, at a sample after the start.
    CapsuleChecker blocked({Sphere{block_center, 0.05}});
    const TrajectoryResult hit = cartesianLine(home, T_pick, opts, blocked);
    check(!hit.ok && std::string(hit.reason) == "collision", "sphere_on_line_rejected");

    // 3. The result names the link, and the failure happens after the start.
    check(hit.collided_link >= 0 && hit.collided_link < 6, "collided_link_reported");
    check(hit.fail_step > 0, "fails_after_start");

    // 4. The same line with the obstacle moved far away is accepted.
    CapsuleChecker moved({Sphere{Vec3(5.0, 5.0, 5.0), 0.05}});
    check(cartesianLine(home, T_pick, opts, moved).ok, "moved_obstacle_accepted");

    // 5. A box on the line also rejects it.
    Box box;
    box.center = block_center;
    box.half_extents = Vec3(0.05, 0.05, 0.05);
    CapsuleChecker boxed({box});
    const TrajectoryResult box_hit = cartesianLine(home, T_pick, opts, boxed);
    check(!box_hit.ok && box_hit.fail_step > 0, "box_on_line_rejected");

    // 6. Quintic joint move: an obstacle at the goal rejects the endpoint.
    CapsuleChecker goal({Sphere{p1, 0.05}});
    const TrajectoryResult joint_hit = quinticJointPath(home, pick, 101, goal);
    check(!joint_hit.ok && joint_hit.collided_link >= 0, "quintic_goal_in_obstacle_rejected");

    // 7. Quintic move with no obstacles is accepted.
    check(quinticJointPath(home, pick, 101).ok, "quintic_free_accepted");

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}
