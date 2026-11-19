#include <cstdio>
#include <string>

#include <Eigen/SVD>

#include "puma/collision/capsule_checker.hpp"
#include "puma/jacobian.hpp"
#include "puma/kinematics.hpp"
#include "puma/trajectory.hpp"

namespace {

int g_failed = 0;

void check(bool ok, const char* name) {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++g_failed;
}

// Smallest singular value of the geometric Jacobian. Values near zero mean a singular pose,
// where the solver can take a large jump in joint space to reach a nearby Cartesian point.
double minSingularValue(const puma::JointVector& q) {
    Eigen::JacobiSVD<puma::Jacobian> svd(puma::geometricJacobian(q));
    return svd.singularValues()(5);  // Eigen sorts singular values in decreasing order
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

// Same search for a box of the given half-size. A box is bigger than a sphere with the same
// half-size, so the sphere's blocking point can already touch the start pose. This search
// keeps the start clear of the box itself.
puma::Vec3 findBoxBlockingPoint(const puma::JointVector& start,
                                const puma::Vec3& p0, const puma::Vec3& p1,
                                double half, double& s_out) {
    for (double s = 0.30; s <= 0.70 + 1e-9; s += 0.02) {
        const puma::Vec3 c = p0 + s * (p1 - p0);
        puma::Box b;
        b.center = c;
        b.half_extents = puma::Vec3(half, half, half);
        puma::CapsuleChecker probe({b});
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

    // Start pose. It was q5 = 0, which is a wrist singularity of the measured arm: joints 4 and 6
    // turn about the same axis, and the solver takes a large null-space jump from there.
    // q5 = 0.3 keeps the start away from it.
    JointVector home;
    home << 0.0, 1.5707963267948966, -1.5707963267948966, 0.0, 0.3, 0.0;
    JointVector pick;
    pick << 0.2, 1.0, -0.8, 0.3, 0.5, 0.1;

    // 0. Both endpoints must be away from singularity. A failure here means the line tests
    //    below cannot tell obstacle rejection from singularity rejection.
    const double smin_home = minSingularValue(home);
    const double smin_pick = minSingularValue(pick);
    std::printf("smallest singular value: home %g, pick %g\n", smin_home, smin_pick);
    check(smin_home > 1e-2, "home_not_singular");
    check(smin_pick > 1e-2, "pick_not_singular");

    const Transform T_home = forward(home);
    const Transform T_pick = forward(pick);
    const Vec3 p0 = T_home.block<3, 1>(0, 3);
    const Vec3 p1 = T_pick.block<3, 1>(0, 3);

    CartesianOptions opts;
    opts.steps = 201;

    // 1. The line is free when there are no obstacles.
    CapsuleChecker none({});
    const TrajectoryResult free_line = cartesianLine(home, T_pick, opts, none);
    check(free_line.ok, "free_line_accepted");
    std::printf("free line: ok=%d reason=%s fail_step=%zu\n",
                free_line.ok ? 1 : 0, free_line.reason, free_line.fail_step);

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

    // 5. A box on the line also rejects it, at a sample after the start.
    double s_box = 0.0;
    const Vec3 box_center = findBoxBlockingPoint(home, p0, p1, 0.05, s_box);
    std::printf("box blocking point at s = %.2f of the line\n", s_box);
    Box box;
    box.center = box_center;
    box.half_extents = Vec3(0.05, 0.05, 0.05);
    CapsuleChecker boxed({box});
    const TrajectoryResult box_hit = cartesianLine(home, T_pick, opts, boxed);
    std::printf("box line: ok=%d reason=%s fail_step=%zu\n",
                box_hit.ok ? 1 : 0, box_hit.reason, box_hit.fail_step);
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