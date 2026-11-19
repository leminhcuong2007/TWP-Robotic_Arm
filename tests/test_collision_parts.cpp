#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "puma/collision/capsule_checker.hpp"
#include "puma/collision/measured_parts.hpp"
#include "puma/types.hpp"

namespace {

int g_failed = 0;

void check(bool ok, const char* name) {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++g_failed;
}

}  // namespace

int main() {
    using namespace puma;

    // 1. Part centroids at kCheckQ match the Python model (parts.py) to 1e-9.
    JointVector qc;
    for (int i = 0; i < 6; ++i) qc(i) = kCheckQ[static_cast<std::size_t>(i)];
    const std::vector<Vec3> c = measuredPieceCentroids(qc);
    double worst = 0.0;
    for (std::size_t i = 0; i < kPartPieces.size(); ++i)
        for (int k = 0; k < 3; ++k)
            worst = std::max(worst, std::fabs(c[i](k) - kCheckCentroids[3 * i + static_cast<std::size_t>(k)]));
    std::printf("max centroid deviation: %.3e\n", worst);
    check(c.size() == kPartPieces.size() && worst < 1e-9, "centroids_match_python");

    // 2. At zero, a sphere on the hand (the last part) touches link index 5.
    const JointVector zero = JointVector::Zero();
    const Vec3 hand = measuredPieceCentroids(zero).back();
    CapsuleChecker on_hand({Sphere{hand, 0.01}});
    check(on_hand.inCollision(zero) && on_hand.collidingLink(zero) == 5, "hand_obstacle_hits_link6");

    // 3. A far obstacle is clear, with positive clearance.
    CapsuleChecker far({Sphere{Vec3(5.0, 5.0, 5.0), 0.05}});
    check(!far.inCollision(zero) && far.clearance(zero) > 1.0, "far_obstacle_clear");

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}