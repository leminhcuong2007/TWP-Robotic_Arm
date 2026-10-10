#include <cmath>
#include <cstdio>

#include <Eigen/Geometry>

#include "puma/collision/geometry.hpp"

namespace {

int g_failed = 0;

void check(const char* name, double got, double expected) {
    const bool ok = std::fabs(got - expected) < 1e-9;
    std::printf("[%s] %-32s got %.12f expected %.12f\n",
                ok ? "PASS" : "FAIL", name, got, expected);
    if (!ok) ++g_failed;
}

// Box with the given rotation about z (radians), centered at the origin.
puma::Box boxZ(double angle, puma::Vec3 half) {
    puma::Box b;
    b.center = puma::Vec3::Zero();
    b.axes = Eigen::AngleAxisd(angle, puma::Vec3::UnitZ()).toRotationMatrix();
    b.half_extents = half;
    return b;
}

}  // namespace

int main() {
    using namespace puma;
    const double s2 = std::sqrt(2.0);

    // Point to segment
    check("point_mid_segment",
          pointSegmentDistance({0, 1, 0}, {-1, 0, 0}, {1, 0, 0}), 1.0);
    // Closest point is the endpoint (1,0,0): sqrt((3-1)^2 + 4^2) = sqrt(20)
    check("point_beyond_endpoint",
          pointSegmentDistance({3, 0, 4}, {0, 0, 0}, {1, 0, 0}), std::sqrt(20.0));
    // Degenerate segment: a point, distance from (0,3,4) is 5
    check("point_degenerate_segment",
          pointSegmentDistance({0, 3, 4}, {0, 0, 0}, {0, 0, 0}), 5.0);

    // Segment to segment
    // Skew lines: x-axis at z=0, y-axis at z=2: distance 2
    check("seg_skew",
          segmentSegmentDistance({-1, 0, 0}, {1, 0, 0}, {0, -1, 2}, {0, 1, 2}), 2.0);
    // Crossing segments: distance 0
    check("seg_crossing",
          segmentSegmentDistance({-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}), 0.0);
    // Parallel, overlapping projections, offset by 2 in y: distance 2
    check("seg_parallel_overlap",
          segmentSegmentDistance({0, 0, 0}, {1, 0, 0}, {0.5, 2, 0}, {3, 2, 0}), 2.0);
    // Parallel, no overlap, endpoints (1,0,0) and (2,0,1): sqrt(2)
    check("seg_parallel_gap",
          segmentSegmentDistance({0, 0, 0}, {1, 0, 0}, {2, 0, 1}, {3, 0, 1}), s2);
    // Segment to a point-like segment (0,3,4), closest on x-axis is origin: 5
    check("seg_vs_point",
          segmentSegmentDistance({0, 0, 0}, {1, 0, 0}, {0, 3, 4}, {0, 3, 4}), 5.0);
    // Endpoint contact at distance 1: (1,0,0) to (1,1,0)
    check("seg_endpoint_to_endpoint",
          segmentSegmentDistance({0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {1, 2, 0}), 1.0);

    // Point to box (axis-aligned, half extents 1)
    const Box unit = boxZ(0.0, {1, 1, 1});
    check("point_box_outside_face", pointBoxDistance({3, 0, 0}, unit), 2.0);
    check("point_box_inside", pointBoxDistance({0.2, -0.3, 0.1}, unit), 0.0);

    // Box rotated 45 deg about z: the corner points along +x at sqrt(2).
    // Point at (2,0,0) is 2 - sqrt(2) from that corner.
    const Box rot = boxZ(3.14159265358979323846 / 4.0, {1, 1, 1});
    check("point_box_rotated_corner", pointBoxDistance({2, 0, 0}, rot), 2.0 - s2);

    // Segment to box
    check("seg_box_outside",
          segmentBoxDistance({2, 0, 0}, {3, 0, 0}, unit), 1.0);
    check("seg_box_through",
          segmentBoxDistance({-2, 0, 0}, {2, 0, 0}, unit), 0.0);
    // Segment y=2, x from 0 to 2. Nearest point is (0,2,0), which is 1 above the top face.
    check("seg_box_grazing_edge",
          segmentBoxDistance({2, 2, 0}, {0, 2, 0}, unit), 1.0);
    // Rotated box: the segment starts at (2,0,0), so the nearest point is the corner.
    check("seg_box_rotated_corner",
          segmentBoxDistance({2, 0, 0}, {3, 0, 0}, rot), 2.0 - s2);

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}
