#include <cmath>
#include <cstdio>

#include "puma/collision/convex_shape.hpp"

namespace {

using puma::ConvexShape;
using puma::Vec3;

int g_failed = 0;

// Checks the result, and that swapping the arguments gives the same answer.
void expect(const ConvexShape& a, const ConvexShape& b, bool want, const char* name) {
    const bool got = puma::convexIntersect(a, b);
    const bool symmetric = (puma::convexIntersect(b, a) == got);
    const bool ok = (got == want) && symmetric;
    std::printf("[%s] %s%s\n", ok ? "PASS" : "FAIL", name, symmetric ? "" : " (asymmetric)");
    if (!ok) ++g_failed;
}

// Box centered at c, rotated by yaw about z, with half-extents h.
puma::Box yawBox(const Vec3& c, double yaw, const Vec3& h) {
    puma::Box b;
    b.center = c;
    const double cs = std::cos(yaw);
    const double sn = std::sin(yaw);
    b.axes << cs, -sn, 0.0,
              sn,  cs, 0.0,
              0.0, 0.0, 1.0;
    b.half_extents = h;
    return b;
}

ConvexShape tetra(const Vec3& offset) {
    return ConvexShape::makeHull({offset + Vec3(0, 0, 0), offset + Vec3(1, 0, 0),
                                  offset + Vec3(0, 1, 0), offset + Vec3(0, 0, 1)});
}

}  // namespace

int main() {
    const double pi = 3.14159265358979323846;
    const Vec3 origin = Vec3::Zero();
    const Vec3 unit_half(1, 1, 1);

    // Sphere vs sphere: distance between centers vs sum of radii (2).
    expect(ConvexShape::makeSphere(origin, 1.0), ConvexShape::makeSphere(Vec3(1.5, 0, 0), 1.0),
           true, "spheres_overlap_1p5");
    expect(ConvexShape::makeSphere(origin, 1.0), ConvexShape::makeSphere(Vec3(1.999, 0, 0), 1.0),
           true, "spheres_overlap_1p999");
    expect(ConvexShape::makeSphere(origin, 1.0), ConvexShape::makeSphere(Vec3(2.001, 0, 0), 1.0),
           false, "spheres_apart_2p001");
    expect(ConvexShape::makeSphere(origin, 1.0), ConvexShape::makeSphere(Vec3(2.5, 0, 0), 1.0),
           false, "spheres_apart_2p5");

    // Box vs sphere: box face at x = 1. Sphere reaches x = 1.3 - 0.4 = 0.9, inside.
    const ConvexShape unit_box = ConvexShape::makeBox(yawBox(origin, 0.0, unit_half));
    expect(unit_box, ConvexShape::makeSphere(Vec3(1.3, 0, 0), 0.4), true, "box_sphere_reaches_face");
    // Sphere reaches x = 1.5 - 0.4 = 1.1, outside the face at x = 1.
    expect(unit_box, ConvexShape::makeSphere(Vec3(1.5, 0, 0), 0.4), false, "box_sphere_short_of_face");

    // Box vs box: faces at x = 1 and x = 0.9 + ... second box spans x in [0.9, 2.9] for center 1.9.
    expect(unit_box, ConvexShape::makeBox(yawBox(Vec3(1.9, 0, 0), 0.0, unit_half)), true,
           "box_box_overlap_0p1");
    expect(unit_box, ConvexShape::makeBox(yawBox(Vec3(2.1, 0, 0), 0.0, unit_half)), false,
           "box_box_apart_0p1");

    // Box rotated 45 degrees about z: corner on the +x axis at sqrt(2) = 1.41421.
    const ConvexShape rot = ConvexShape::makeBox(yawBox(origin, pi / 4.0, unit_half));
    expect(rot, ConvexShape::makeSphere(Vec3(1.45, 0, 0), 0.1), true, "rotated_box_corner_hit");
    expect(rot, ConvexShape::makeSphere(Vec3(1.6, 0, 0), 0.1), false, "rotated_box_corner_miss");

    // Capsule vs sphere: segment on the x axis, radius 0.1.
    // Center (1, 0.15, 0) is 0.15 from the axis, less than 0.1 + 0.1 = 0.2: overlap.
    const ConvexShape capsule = ConvexShape::makeCapsule(origin, Vec3(2, 0, 0), 0.1);
    expect(capsule, ConvexShape::makeSphere(Vec3(1, 0.15, 0), 0.1), true, "capsule_sphere_overlap");
    expect(capsule, ConvexShape::makeSphere(Vec3(1, 0.25, 0), 0.1), false, "capsule_sphere_apart");

    // Tetrahedron with vertices at the origin and the unit axis points.
    const ConvexShape tet = tetra(origin);
    expect(tet, ConvexShape::makeSphere(Vec3(0.2, 0.2, 0.2), 0.01), true, "hull_contains_sphere");
    // Nearest point of the tetrahedron to (-0.05,-0.05,-0.05) is the origin, 0.0866 away.
    expect(tet, ConvexShape::makeSphere(Vec3(-0.05, -0.05, -0.05), 0.1), true, "hull_vertex_hit");
    expect(tet, ConvexShape::makeSphere(Vec3(-0.05, -0.05, -0.05), 0.05), false, "hull_vertex_miss");

    // Two tetrahedra: overlapping, and far apart.
    expect(tet, tetra(Vec3(0.3, 0.3, 0.3)), true, "hulls_overlap");
    expect(tet, tetra(Vec3(2, 2, 2)), false, "hulls_apart");

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}
