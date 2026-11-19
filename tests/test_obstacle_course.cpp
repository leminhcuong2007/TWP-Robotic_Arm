#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <vector>

#include "puma/collision/capsule_checker.hpp"
#include "puma/kinematics.hpp"
#include "puma/planning/retime.hpp"
#include "puma/planning/rrt_connect.hpp"
#include "puma/planning/smoothing.hpp"
#include "puma/types.hpp"

namespace {

int g_failed = 0;

void check(bool ok, const char* name) {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++g_failed;
}

// Point at fraction t of the straight joint-space segment from a to b.
puma::JointVector along(const puma::JointVector& a, const puma::JointVector& b, double t) {
    return a + t * (b - a);
}

// True if the straight joint-space segment touches an obstacle at any of `steps` samples.
bool segmentBlocked(const puma::CapsuleChecker& scene, const puma::JointVector& a,
                    const puma::JointVector& b, int steps) {
    for (int i = 0; i <= steps; ++i)
        if (scene.inCollision(along(a, b, static_cast<double>(i) / steps))) return true;
    return false;
}

// Place a sphere on a measured part, at a configuration on the straight segment. The part's
// centroid lies inside its own hull, so the sphere touches that part at that configuration.
// The sphere must leave both endpoints clear, or the test would not be about avoidance.
bool placeObstacle(const puma::JointVector& home, const puma::JointVector& pick, double radius,
                   puma::Vec3& centre_out, double& s_out) {
    for (double s = 0.30; s <= 0.70 + 1e-9; s += 0.05) {
        const std::vector<puma::Vec3> centres = puma::measuredPieceCentroids(along(home, pick, s));
        for (const puma::Vec3& c : centres) {
            const puma::CapsuleChecker probe({puma::Sphere{c, radius}});
            if (!probe.inCollision(home) && !probe.inCollision(pick)) {
                centre_out = c;
                s_out = s;
                return true;
            }
        }
    }
    return false;
}

}  // namespace

int main() {
    using namespace puma;

    JointVector home, pick;
    home << 0.0, 1.5707963267948966, -1.5707963267948966, 0.0, 0.0, 0.0;
    pick << 0.2, 1.0, -0.8, 0.3, 0.5, 0.1;

    // 0. Build the scene from the measured arm, so it touches the straight joint path.
    Vec3 centre;
    double s_mid = 0.0;
    const bool placed = placeObstacle(home, pick, 0.05, centre, s_mid);
    check(placed, "obstacle_placed_on_segment");
    if (!placed) {
        std::printf("\nFAILURES: no part gives a clear start and goal\n");
        return 1;
    }
    std::printf("obstacle centre (m): %.4f %.4f %.4f, at s = %.2f of the segment\n",
                centre.x(), centre.y(), centre.z(), s_mid);
    CapsuleChecker scene({Sphere{centre, 0.05}});

    // 1. Preconditions. The endpoints are free, and the straight edge is blocked. A blocked
    //    edge forces the planner to search. If it is not blocked, the test proves nothing.
    check(!scene.inCollision(home) && !scene.inCollision(pick), "endpoints_free");
    check(segmentBlocked(scene, home, pick, 400), "direct_edge_blocked");

    // 2. Plan with several seeds. Each path must come from a search, and every sample must be
    //    collision-free and end at the goal.
    const int seeds = 10;
    int solved = 0;
    bool all_searched = true, all_free = true, all_end = true;
    double worst_clearance = std::numeric_limits<double>::infinity();

    for (int s = 1; s <= seeds; ++s) {
        PlanOptions po;
        po.seed = static_cast<std::uint32_t>(s);
        po.max_iterations = 20000;
        const PlanResult plan = planRRTConnect(home, pick, scene, po);
        if (!plan.ok) {
            std::printf("seed %2d: planner failed (%s)\n", s, plan.reason);
            continue;
        }
        ++solved;
        const bool searched = plan.iterations > 0;

        const std::vector<JointVector> waypoints = shortcutPath(plan.path, scene);
        const RetimeResult rt = retimeWaypoints(waypoints, 100, scene);
        if (!rt.ok) {
            std::printf("seed %2d: retime failed (%s)\n", s, rt.reason);
            all_free = false;
            continue;
        }

        bool free_ok = true;
        double min_clear = std::numeric_limits<double>::infinity();
        for (const JointVector& q : rt.q) {
            if (scene.inCollision(q)) free_ok = false;
            min_clear = std::min(min_clear, scene.clearance(q));
        }
        const bool ends_ok = (rt.q.back() - pick).norm() < 1e-9;

        all_searched = all_searched && searched;
        all_free = all_free && free_ok;
        all_end = all_end && ends_ok;
        worst_clearance = std::min(worst_clearance, min_clear);

        std::printf("seed %2d: iterations %5zu, plan %4zu, retimed %5zu, min clearance %.4f m [%s]\n",
                    s, plan.iterations, plan.path.size(), rt.q.size(), min_clear,
                    (searched && free_ok && ends_ok) ? "ok" : "BAD");
    }

    std::printf("\nsolved: %d / %d seeds, worst clearance on any path: %.4f m\n",
                solved, seeds, worst_clearance);
    check(solved >= 9, "solved_most_seeds");
    check(all_searched, "planner_searched");
    check(all_free, "paths_collision_free");
    check(all_end, "paths_end_at_goal");

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}