#include "puma/collision/geometry.hpp"

#include <algorithm>
#include <cmath>

namespace puma {

double pointSegmentDistance(const Vec3& p, const Vec3& a, const Vec3& b) {
    const Vec3 ab = b - a;
    const double len2 = ab.squaredNorm();
    double t = (len2 > 0.0) ? (p - a).dot(ab) / len2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    return (p - (a + t * ab)).norm();
}

// Closest points between two segments (Ericson, Real-Time Collision Detection, 5.1.9).
double segmentSegmentDistance(const Vec3& p1, const Vec3& q1,
                              const Vec3& p2, const Vec3& q2) {
    const Vec3 d1 = q1 - p1;
    const Vec3 d2 = q2 - p2;
    const Vec3 r = p1 - p2;
    const double a = d1.squaredNorm();
    const double e = d2.squaredNorm();
    const double f = d2.dot(r);
    const double eps = 1e-12;

    double s = 0.0, t = 0.0;
    if (a <= eps && e <= eps) {
        // Both segments are points.
    } else if (a <= eps) {
        // First segment is a point.
        t = std::clamp(f / e, 0.0, 1.0);
    } else {
        const double c = d1.dot(r);
        if (e <= eps) {
            // Second segment is a point.
            s = std::clamp(-c / a, 0.0, 1.0);
        } else {
            const double b = d1.dot(d2);
            const double denom = a * e - b * b;  // zero when parallel
            s = (denom > eps) ? std::clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
            t = (b * s + f) / e;
            if (t < 0.0) {
                t = 0.0;
                s = std::clamp(-c / a, 0.0, 1.0);
            } else if (t > 1.0) {
                t = 1.0;
                s = std::clamp((b - c) / a, 0.0, 1.0);
            }
        }
    }
    return ((p1 + s * d1) - (p2 + t * d2)).norm();
}

double pointBoxDistance(const Vec3& p, const Box& box) {
    // Work in the box frame, where the box is axis-aligned.
    const Vec3 local = box.axes.transpose() * (p - box.center);
    const Vec3 clamped = local.cwiseMax(-box.half_extents).cwiseMin(box.half_extents);
    return (local - clamped).norm();
}

double segmentBoxDistance(const Vec3& a, const Vec3& b, const Box& box) {
    // Distance to a convex set, sampled along a line, is convex in the line parameter.
    // A ternary search over the parameter therefore finds the minimum.
    auto f = [&](double s) { return pointBoxDistance(a + s * (b - a), box); };

    double lo = 0.0, hi = 1.0;
    for (int it = 0; it < 200; ++it) {
        const double m1 = lo + (hi - lo) / 3.0;
        const double m2 = hi - (hi - lo) / 3.0;
        if (f(m1) < f(m2)) {
            hi = m2;
        } else {
            lo = m1;
        }
    }
    return std::min({f(0.0), f(1.0), f(0.5 * (lo + hi))});
}

}  // namespace puma
