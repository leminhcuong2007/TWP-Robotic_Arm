#include <cmath>
#include <cstdio>

#include "puma/collision/capsule_checker.hpp"
#include "puma/dh.hpp"
#include "puma/kinematics.hpp"

namespace {

int g_failed = 0;

void check(bool ok, const char* name, double got = 0.0, double expected = 0.0) {
    std::printf("[%s] %-34s got %.9f expected %.9f\n",
                ok ? "PASS" : "FAIL", name, got, expected);
    if (!ok) ++g_failed;
}

}  // namespace

int main() {
    using namespace puma;
    const puma::JointVector zero = puma::JointVector::Zero();
    const double h = PUMA560_DH[0].d;  // height of the shoulder above the base, 0.67183 m

    // Sphere sitting on link 2's centerline at x = 0.2.
    // Gap = 0 (distance to axis) - 0.06 (link 2 radius) - 0.05 (sphere radius) = -0.11.
    {
        CapsuleChecker c({Sphere{Vec3(0.2, 0.0, h), 0.05}});
        const double g = c.clearance(zero);
        check(std::fabs(g - (-0.11)) < 1e-9, "sphere_on_link2_penetrates", g, -0.11);
        check(c.inCollision(zero), "sphere_on_link2_in_collision");
    }

    // Sphere 0.01 m outside link 2's surface: gap = 0.01, free.
    {
        CapsuleChecker c({Sphere{Vec3(0.2, 0.0, h + 0.06 + 0.05 + 0.01), 0.05}});
        const double g = c.clearance(zero);
        check(std::fabs(g - 0.01) < 1e-9, "sphere_0p01_clear", g, 0.01);
        check(!c.inCollision(zero), "sphere_0p01_clear_not_collision");
    }

    // Far sphere: clearance is large and positive.
    {
        CapsuleChecker c({Sphere{Vec3(2.0, 2.0, 2.0), 0.1}});
        check(c.clearance(zero) > 1.0 && !c.inCollision(zero), "far_sphere_free");
    }

    // Box centered on link 2: link passes through it, gap = -0.06.
    {
        Box b;
        b.center = Vec3(0.2, 0.0, h);
        b.half_extents = Vec3(0.05, 0.05, 0.05);
        CapsuleChecker c({b});
        const double g = c.clearance(zero);
        check(std::fabs(g - (-0.06)) < 1e-9, "box_on_link2_penetrates", g, -0.06);
        check(c.inCollision(zero), "box_on_link2_in_collision");
    }

    // Rotated box whose corner is 0.01 m from link 2's surface along y.
    // Axis-aligned box spans y in [0.07, 0.17]; link surface at y = 0.06 -> gap 0.01.
    {
        Box b;
        b.center = Vec3(0.2, 0.12, h);
        b.half_extents = Vec3(0.05, 0.05, 0.05);
        CapsuleChecker c({b});
        const double g = c.clearance(zero);
        check(std::fabs(g - 0.01) < 1e-9, "box_0p01_clear", g, 0.01);
        check(!c.inCollision(zero), "box_0p01_clear_not_collision");
    }

    // No obstacles: clearance is +inf and nothing collides.
    {
        CapsuleChecker c({});
        check(std::isinf(c.clearance(zero)) && !c.inCollision(zero), "no_obstacles_free");
    }

    // Clearance decreases as the sphere moves onto the link.
    {
        CapsuleChecker far({Sphere{Vec3(0.2, 0.3, h), 0.05}});
        CapsuleChecker near({Sphere{Vec3(0.2, 0.15, h), 0.05}});
        check(near.clearance(zero) < far.clearance(zero), "clearance_monotone");
    }

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}
