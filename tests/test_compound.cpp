#include <cmath>
#include <cstdio>

#include "puma/collision/compound_obstacle.hpp"

namespace {

using puma::ConvexShape;
using puma::Vec3;

int g_failed = 0;

void check(bool ok, const char* name) {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++g_failed;
}

ConvexShape box(const Vec3& c, const Vec3& h) {
    puma::Box b;
    b.center = c;
    b.half_extents = h;
    return ConvexShape::makeBox(b);
}

// Table: top (piece 0) and four legs (pieces 1 to 4). Units: meters.
puma::CompoundObstacle table() {
    return puma::makeCompound("table", {
        box(Vec3(0.5, 0.0, 0.7), Vec3(0.4, 0.3, 0.02)),     // top
        box(Vec3(0.1, -0.25, 0.35), Vec3(0.02, 0.02, 0.35)),  // leg
        box(Vec3(0.9, -0.25, 0.35), Vec3(0.02, 0.02, 0.35)),  // leg
        box(Vec3(0.1, 0.25, 0.35), Vec3(0.02, 0.02, 0.35)),   // leg
        box(Vec3(0.9, 0.25, 0.35), Vec3(0.02, 0.02, 0.35)),   // leg
    });
}

}  // namespace

int main() {
    // 1. Piece count and name are kept.
    const puma::CompoundObstacle t = table();
    check(t.name == "table" && t.pieces.size() == 5, "table_has_five_pieces");

    // 2. A link touching only the second leg (piece 2 at x=0.9, y=-0.25). It misses the top.
    const ConvexShape leg_link = box(Vec3(0.9, -0.25, 0.2), Vec3(0.05, 0.05, 0.05));
    check(puma::compoundIntersect(leg_link, t), "link_hits_leg_only");
    check(!puma::convexIntersect(leg_link, t.pieces[0]), "same_link_misses_top");

    // 3. A link above the table top: clear. Distance is the vertical gap, 0.9 - 0.72 = 0.18.
    const ConvexShape above = box(Vec3(0.5, 0.0, 1.0), Vec3(0.1, 0.1, 0.1));
    check(!puma::compoundIntersect(above, t), "link_above_top_is_clear");
    check(std::fabs(puma::compoundDistance(above, t) - 0.18) < 1e-6,
          "link_above_top_distance_0p18");

    // 4. Compound with a gap: two spheres, and a link bridging the gap.
    // Sphere A reaches x = 0.1, sphere B reaches x = 0.9, the link spans x in [0.4, 0.6].
    const puma::CompoundObstacle gap = puma::makeCompound("two_balls", {
        ConvexShape::makeSphere(Vec3(0.0, 0.0, 0.0), 0.1),
        ConvexShape::makeSphere(Vec3(1.0, 0.0, 0.0), 0.1),
    });
    const ConvexShape bridge = box(Vec3(0.5, 0.0, 0.0), Vec3(0.1, 0.05, 0.05));
    check(puma::convexIntersect(bridge, gap.hull), "gap_hull_reports_contact");
    check(!puma::compoundIntersect(bridge, gap), "gap_exact_pieces_are_clear");
    check(std::fabs(puma::compoundDistance(bridge, gap) - 0.3) < 1e-6, "gap_distance_0p3");

    // 5. Caught by the second piece only. Piece 0 is a sphere far away at the origin,
    // piece 1 is a box at (3,0,0). The link sphere at (3,0,0.3) overlaps only piece 1.
    const puma::CompoundObstacle second = puma::makeCompound("second_piece", {
        ConvexShape::makeSphere(Vec3(0.0, 0.0, 0.0), 0.1),
        box(Vec3(3.0, 0.0, 0.0), Vec3(0.5, 0.5, 0.5)),
    });
    const ConvexShape link_sphere = ConvexShape::makeSphere(Vec3(3.0, 0.0, 0.3), 0.1);
    check(puma::compoundIntersect(link_sphere, second), "caught_by_second_piece");
    check(!puma::convexIntersect(link_sphere, second.pieces[0]), "first_piece_alone_misses");

    // 6. Far away: the hull rejects it, and the answer is clear with no distance to any piece.
    const ConvexShape far = box(Vec3(5.0, 5.0, 5.0), Vec3(0.1, 0.1, 0.1));
    check(!puma::compoundIntersect(far, t), "far_link_rejected_by_hull");

    // 7. Scene: a link touching the second obstacle is reported, the bridge link is not.
    const std::vector<puma::CompoundObstacle> scene = {gap, t};
    check(puma::sceneIntersect(leg_link, scene), "scene_hits_table_leg");
    check(!puma::sceneIntersect(bridge, scene), "scene_bridge_is_clear");

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}
