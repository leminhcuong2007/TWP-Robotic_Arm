// GJK symmetry, boundary consistency, and randomized pairs.
// Criteria fixed before the run (date: [fill in]):
//   200 random pairs, seed 11, shapes drawn from sphere, capsule, oriented box, tetrahedral hull.
//   Symmetry: max |dist(A,B) - dist(B,A)| <= 1e-9 m.
//   Intersection symmetry: convexIntersect(A,B) == convexIntersect(B,A) for every pair.
//   Boundary: intersecting pairs have dist <= 1e-9 m; separated pairs have dist > 1e-9 m.
//   Contact: two unit spheres with centres 2 m apart have dist within 1e-6 m of 0.
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "puma/collision/convex_shape.hpp"

using puma::ConvexShape;
using puma::Vec3;

namespace {

ConvexShape randomShape(std::mt19937& rng) {
    std::uniform_real_distribution<double> u(-1.0, 1.0), size(0.05, 0.5), ang(0.0, 6.283185307179586);
    std::uniform_real_distribution<double> kind(0.0, 4.0);
    const Vec3 c(u(rng), u(rng), u(rng));
    const int k = static_cast<int>(kind(rng));
    switch (k) {
        case 0:
            return ConvexShape::makeSphere(c, size(rng));
        case 1: {
            const Vec3 d(u(rng), u(rng), u(rng));
            return ConvexShape::makeCapsule(c, c + 0.5 * d, size(rng));
        }
        case 2: {
            puma::Box b;
            b.center = c;
            const double t = ang(rng);
            b.axes << std::cos(t), -std::sin(t), 0.0,
                      std::sin(t),  std::cos(t), 0.0,
                      0.0,          0.0,         1.0;
            b.half_extents = Vec3(size(rng), size(rng), size(rng));
            return ConvexShape::makeBox(b);
        }
        default: {
            std::vector<Vec3> p;
            for (int i = 0; i < 4; ++i) p.push_back(c + 0.3 * Vec3(u(rng), u(rng), u(rng)));
            return ConvexShape::makeHull(p);
        }
    }
}

}  // namespace

int main() {
    std::mt19937 rng(11);
    const int N = 200;
    double max_sym = 0.0;
    int intersect_mismatch = 0, boundary_mismatch = 0;

    for (int n = 0; n < N; ++n) {
        const ConvexShape A = randomShape(rng);
        const ConvexShape B = randomShape(rng);
        const double dab = puma::convexDistance(A, B);
        const double dba = puma::convexDistance(B, A);
        const bool iab = puma::convexIntersect(A, B);
        const bool iba = puma::convexIntersect(B, A);

        max_sym = std::fmax(max_sym, std::fabs(dab - dba));
        if (iab != iba) ++intersect_mismatch;
        const bool boundary_bad = iab ? (dab > 1e-9) : (dab <= 1e-9);
        if (boundary_bad) ++boundary_mismatch;
    }

    // Contact: unit spheres, centres 2 m apart, exactly touching.
    const ConvexShape s1 = ConvexShape::makeSphere(Vec3(0, 0, 0), 1.0);
    const ConvexShape s2 = ConvexShape::makeSphere(Vec3(2, 0, 0), 1.0);
    const double contact = puma::convexDistance(s1, s2);
    const bool contact_ok = std::fabs(contact) < 1e-6;

    std::printf("random pairs: %d\n", N);
    std::printf("max |dist(A,B) - dist(B,A)|: %.3e m (tolerance 1e-09)\n", max_sym);
    std::printf("intersection mismatches: %d / %d\n", intersect_mismatch, N);
    std::printf("boundary mismatches: %d / %d\n", boundary_mismatch, N);
    std::printf("contact pair distance: %.3e m (tolerance 1e-06)\n", contact);

    const bool pass = max_sym < 1e-9 && intersect_mismatch == 0 &&
                      boundary_mismatch == 0 && contact_ok;
    std::printf("%s\n", pass ? "ALL PASS" : "FAILURES");
    return pass ? 0 : 1;
}