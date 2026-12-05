// Segment-to-sphere gap cases.
// Gap formula (as used by CapsuleChecker::gapToSphere):
//   gap = pointSegmentDistance(c, a, b) - r_capsule - r_sphere
// Expected values are hand-computed in the comments and fixed before the run.
// Criteria fixed before the run (date: [fill in]):
//   pass per case: |gap - expected| < 1e-9 m
//   reported: max |gap - expected| over all cases
#include <cmath>
#include <cstdio>

#include "puma/collision/geometry.hpp"

using puma::Vec3;

namespace {

struct Case {
    const char* name;
    Vec3 a, b;       // capsule core segment endpoints (m)
    double r_cap;    // capsule radius (m)
    Vec3 c;          // sphere centre (m)
    double r_sph;    // sphere radius (m)
    double expected; // analytical gap (m)
};

}  // namespace

int main() {
    const double sqrt20 = std::sqrt(20.0);

    const Case cases[] = {
        // Closest point strictly inside the segment: distance 2, gap 2 - 0.1 - 0.5 = 1.4
        {"sphere_above_segment_interior", Vec3(-1, 0, 0), Vec3(1, 0, 0), 0.1,
         Vec3(0, 2, 0), 0.5, 1.4},
        // Closest point clamped to endpoint (1,0,0): distance sqrt(20), gap sqrt(20) - 0.5
        {"sphere_clamped_to_endpoint", Vec3(0, 0, 0), Vec3(1, 0, 0), 0.0,
         Vec3(3, 0, 4), 0.5, sqrt20 - 0.5},
        // Clamped to endpoint (1,0,0) at distance 9: gap 9 - 0.1 - 0.5 = 8.4
        {"sphere_far_along_axis", Vec3(0, 0, 0), Vec3(1, 0, 0), 0.1,
         Vec3(10, 0, 0), 0.5, 8.4},
        // Distance 0.3 < 0.1 + 0.5: penetration, gap 0.3 - 0.1 - 0.5 = -0.3
        {"sphere_penetrating", Vec3(-1, 0, 0), Vec3(1, 0, 0), 0.1,
         Vec3(0, 0.3, 0), 0.5, -0.3},
        // Distance exactly 0.6 = 0.1 + 0.5: touching, gap 0
        {"sphere_touching", Vec3(-1, 0, 0), Vec3(1, 0, 0), 0.1,
         Vec3(0, 0.6, 0), 0.5, 0.0},
        // Zero-length segment (point): distance 2, gap 2 - 0 - 0.5 = 1.5
        {"degenerate_segment_vs_sphere", Vec3(0, 0, 0), Vec3(0, 0, 0), 0.0,
         Vec3(0, 0, 2), 0.5, 1.5},
        // Centre on the segment: distance 0, gap 0 - 0.1 - 0.25 = -0.35
        {"sphere_centre_on_segment", Vec3(0, 0, 0), Vec3(1, 0, 0), 0.1,
         Vec3(0.5, 0, 0), 0.25, -0.35},
    };

    const int n = static_cast<int>(sizeof(cases) / sizeof(cases[0]));
    int passed = 0;
    double max_err = 0.0;

    for (const Case& cs : cases) {
        const double dist = puma::pointSegmentDistance(cs.c, cs.a, cs.b);
        const double gap = dist - cs.r_cap - cs.r_sph;
        const double err = std::fabs(gap - cs.expected);
        const bool ok = err < 1e-9;
        if (ok) ++passed;
        if (err > max_err) max_err = err;
        std::printf("[%s] %-32s got %.12f expected %.12f\n",
                    ok ? "PASS" : "FAIL", cs.name, gap, cs.expected);
    }

    std::printf("\nmax |got - expected|: %.3e m (tolerance 1e-09)\n", max_err);
    std::printf("cases passed: %d / %d\n", passed, n);
    std::printf("%s\n", passed == n ? "ALL PASS" : "FAILURES");
    return passed == n ? 0 : 1;
}