#include <cmath>
#include <cstdio>
#include <vector>

#include "puma/collision/capsule_checker.hpp"
#include "puma/collision/measured_parts.hpp"
#include "puma/types.hpp"

namespace {

int g_failed = 0;

void check(bool ok, const char* name, double got, double expected) {
    std::printf("[%s] %-36s got %.9f expected %.9f\n", ok ? "PASS" : "FAIL", name, got, expected);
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

    // The hull approximates the link, and the penetration depth is sampled, so the
    // tolerance is 1e-3 m rather than an exact match.
    constexpr double kTol = 1e-3;

    // Link 2 is measured pieces 3 to 5 (link index 1). Piece 4 is its middle section.
    const std::vector<Vec3> centroids = measuredPieceCentroids(q);
    const Vec3 inside = centroids[4];  // centroid of the points, so inside the hull
    const double rs = 0.05;            // sphere radius (m)

    // 1. A sphere centred inside link 2 penetrates by at least its own radius.
    {
        CapsuleChecker c({Sphere{inside, rs}});
        const double g = c.clearance(q);
        check(g < -rs + kTol, "sphere_inside_link2_penetrates", g, -rs);
        checkBool(c.inCollision(q), "sphere_inside_link2_in_collision");
        checkBool(c.collidingLink(q) == 1, "sphere_inside_link2_reports_link_2");
    }

    // 2. A sphere far from the arm is clear and reports no collision.
    {
        CapsuleChecker c({Sphere{Vec3(1.0, 1.0, 1.0), rs}});
        checkBool(c.clearance(q) > 0.0, "sphere_far_clearance_positive");
        checkBool(!c.inCollision(q), "sphere_far_not_in_collision");
        checkBool(c.collidingLink(q) == -1, "sphere_far_no_colliding_link");
    }

    // 3. A small box centred inside link 2 penetrates.
    {
        Box box;
        box.center = inside;
        box.half_extents = Vec3::Constant(0.01);
        CapsuleChecker c({box});
        const double g = c.clearance(q);
        check(g < -0.01 + kTol, "box_inside_link2_penetrates", g, -0.01);
        checkBool(c.inCollision(q), "box_inside_link2_in_collision");
    }

    // 4. No obstacles: nothing collides, clearance is +infinity.
    {
        CapsuleChecker c({});
        checkBool(!c.inCollision(q), "no_obstacles_not_in_collision");
        checkBool(std::isinf(c.clearance(q)) && c.clearance(q) > 0.0, "no_obstacles_clearance_inf");
    }

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}