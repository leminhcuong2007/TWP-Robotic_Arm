// CapsuleChecker clearance, fitted model (include/puma/dh.hpp).
// Obstacles are placed by a stated offset from the link 2 axis at q = 0. Expected gaps are
// hand-computed from that offset and the capsule radius, not read from the code under test.
// Criteria fixed before the run (date: [fill in]):
//   numeric cases: |clearance - expected| < 1e-9 m, and the collision flag matches the sign.
//   boolean cases: the stated property holds.
#include <Eigen/Geometry>  // Vector3d::cross()
#include <cmath>
#include <cstdio>
#include <vector>

#include "puma/collision/capsule_checker.hpp"
#include "puma/collision/link_model.hpp"
#include "puma/kinematics.hpp"

namespace {

int g_failed = 0;

void check(bool ok, const char* name, double got, double expected) {
    std::printf("[%s] %-32s got %.12f expected %.12f\n",
                ok ? "PASS" : "FAIL", name, got, expected);
    if (!ok) ++g_failed;
}

void checkBool(bool ok, const char* name) {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++g_failed;
}

}  // namespace

int main() {
    using namespace puma;

    const JointVector q = JointVector::Zero();
    const Capsule link = linkCapsules(q)[1];  // link 2
    std::printf("link radius: %.6f\n", link.radius);
    const Vec3 mid = 0.5 * (link.a + link.b);
    Vec3 u = (link.b - link.a).normalized().cross(Vec3::UnitZ());
    if (u.norm() < 1e-9) u = (link.b - link.a).normalized().cross(Vec3::UnitX());
    u.normalize();  // perpendicular to the link axis
    std::printf("mid: %.4f %.4f %.4f\n", mid(0), mid(1), mid(2));
    std::printf("u:   %.4f %.4f %.4f\n", u(0), u(1), u(2));

    const double rs = 0.05;  // sphere radius (m)
    // Sphere centre at distance (link.radius + rs + gap) from the axis, so the gap is exact.
    auto sphereAt = [&](double gap) {
        return Sphere{mid + (link.radius + rs + gap) * u, rs};
    };
    std::printf("sphere centre at gap 0: %.4f %.4f %.4f\n",
                sphereAt(0.0).center(0), sphereAt(0.0).center(1), sphereAt(0.0).center(2));
    std::printf("dist centre to link 2 axis: %.6f (expected 0.110000)\n",
                pointSegmentDistance(sphereAt(0.0).center, link.a, link.b));
    // 1. Penetration by 30 mm.
    {
        CapsuleChecker c({sphereAt(-0.03)});
        check(std::fabs(c.clearance(q) + 0.03) < 1e-9, "sphere_penetrating_m30mm",
              c.clearance(q), -0.03);
        checkBool(c.inCollision(q), "sphere_penetrating_in_collision");
        checkBool(c.collidingLink(q) == 1, "sphere_penetrating_reports_link_2");
        std::printf("box: clearance %.17g inCollision %d\n", c.clearance(q), (int)c.inCollision(q));
    }
    // 2. Free by 10 mm.
    {
        CapsuleChecker c({sphereAt(0.01)});
        check(std::fabs(c.clearance(q) - 0.01) < 1e-9, "sphere_free_p10mm",
              c.clearance(q), 0.01);
        checkBool(!c.inCollision(q), "sphere_free_not_in_collision");
    }
    // 3. Touching.
    {
        CapsuleChecker c({sphereAt(0.0)});
        check(std::fabs(c.clearance(q)) < 1e-9, "sphere_touching", c.clearance(q), 0.0);
    }
    // 4. Box containing the whole link segment: gap = -link radius.
    {
        Box box;
        box.center = mid;
        box.half_extents = Vec3::Constant(1.0);
        CapsuleChecker c({box});
        check(std::fabs(c.clearance(q) + link.radius) < 1e-9, "box_contains_link",
              c.clearance(q), -link.radius);
        checkBool(c.inCollision(q), "box_contains_link_in_collision");
    }
    // 5. Two obstacles: the minimum gap is reported.
    {
        CapsuleChecker c({sphereAt(0.01), sphereAt(-0.03)});
        check(std::fabs(c.clearance(q) + 0.03) < 1e-9, "min_over_two_obstacles",
              c.clearance(q), -0.03);
    }
    // 6. No obstacles: +infinity, never in collision.
    {
        CapsuleChecker c({});
        checkBool(std::isinf(c.clearance(q)) && !c.inCollision(q), "no_obstacles_free_inf");
    }
    // 7. A closer sphere has a smaller clearance.
    {
        CapsuleChecker farC({sphereAt(0.05)});
        CapsuleChecker nearC({sphereAt(0.01)});
        checkBool(nearC.clearance(q) < farC.clearance(q), "clearance_decreases_on_approach");
    }

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);

    return g_failed == 0 ? 0 : 1;
}