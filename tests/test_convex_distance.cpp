#include <cmath>
#include <cstdio>

#include "puma/collision/convex_shape.hpp"

namespace {

using puma::ConvexShape;
using puma::Vec3;

int g_failed = 0;

void expectDistance(const ConvexShape& a, const ConvexShape& b, double want, const char* name) {
    const double got = puma::convexDistance(a, b);
    const double back = puma::convexDistance(b, a);
    const bool ok = std::fabs(got - want) < 1e-6 && std::fabs(back - got) < 1e-9;
    std::printf("[%s] %-26s got %.9f expected %.9f%s\n", ok ? "PASS" : "FAIL", name, got, want,
                ok ? "" : " (asymmetric or wrong)");
    if (!ok) ++g_failed;
}

puma::Box axisBox(const Vec3& c, const Vec3& h) {
    puma::Box b;
    b.center = c;
    b.half_extents = h;
    return b;
}

ConvexShape tetra(const Vec3& o) {
    return ConvexShape::makeHull({o, o + Vec3(1, 0, 0), o + Vec3(0, 1, 0), o + Vec3(0, 0, 1)});
}

}  // namespace

int main() {
    const double s2 = std::sqrt(2.0);
    const Vec3 zero = Vec3::Zero();

    // Spheres: centers 3 apart, radii 1 each, gap 1.
    expectDistance(ConvexShape::makeSphere(zero, 1.0), ConvexShape::makeSphere(Vec3(3, 0, 0), 1.0),
                   1.0, "spheres_gap_1");

    // Box and point-sized sphere: box face at x = 1, point at x = 3, gap 2.
    expectDistance(ConvexShape::makeBox(axisBox(zero, Vec3(1, 1, 1))),
                   ConvexShape::makeSphere(Vec3(3, 0, 0), 0.0), 2.0, "box_point_gap_2");

    // Boxes along x: centers 2.5 apart, half-widths 1 each, gap 0.5.
    expectDistance(ConvexShape::makeBox(axisBox(zero, Vec3(1, 1, 1))),
                   ConvexShape::makeBox(axisBox(Vec3(2.5, 0, 0), Vec3(1, 1, 1))), 0.5,
                   "boxes_face_gap_0p5");

    // Boxes diagonal: nearest corners (1,1,0) and (2,2,0), distance sqrt(2).
    expectDistance(ConvexShape::makeBox(axisBox(zero, Vec3(1, 1, 1))),
                   ConvexShape::makeBox(axisBox(Vec3(3, 3, 0), Vec3(1, 1, 1))), s2,
                   "boxes_corner_sqrt2");

    // Capsule on the x axis (radius 0.1) and sphere (radius 0.1) 0.5 away from the axis: gap 0.3.
    expectDistance(ConvexShape::makeCapsule(zero, Vec3(2, 0, 0), 0.1),
                   ConvexShape::makeSphere(Vec3(1, 0.5, 0), 0.1), 0.3, "capsule_sphere_gap_0p3");

    // Overlapping box and sphere: distance zero.
    expectDistance(ConvexShape::makeBox(axisBox(zero, Vec3(1, 1, 1))),
                   ConvexShape::makeSphere(Vec3(1.3, 0, 0), 0.4), 0.0, "box_sphere_overlap_0");

    // Tetrahedron and a point-sized sphere in the negative octant: nearest point is the origin,
    // at sqrt(3)*0.05 = 0.0866025, so the gap to a sphere of radius 0.01 is 0.0766025.
    expectDistance(tetra(zero), ConvexShape::makeSphere(Vec3(-0.05, -0.05, -0.05), 0.01),
                   std::sqrt(3.0) * 0.05 - 0.01, "hull_point_gap");

    // Two tetrahedra: the face x+y+z=1 of the first is 5/sqrt(3) from the vertex (2,2,2).
    expectDistance(tetra(zero), tetra(Vec3(2, 2, 2)), 5.0 / std::sqrt(3.0), "hulls_apart");

    // Overlapping tetrahedra: distance zero.
    expectDistance(tetra(zero), tetra(Vec3(0.3, 0.3, 0.3)), 0.0, "hulls_overlap_0");

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}
