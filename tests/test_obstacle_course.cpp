#include <algorithm>
#include <cstdio>
#include <vector>

#include "puma/collision/capsule_checker.hpp"
#include "puma/kinematics.hpp"
#include "puma/planning/retime.hpp"
#include "puma/planning/rrt_connect.hpp"
#include "puma/planning/smoothing.hpp"
#include "puma/types.hpp"

int main() {
    using namespace puma;

    JointVector home, pick;
    home << 0.0, 1.5707963267948966, -1.5707963267948966, 0.0, 0.0, 0.0;
    pick << 0.2, 1.0, -0.8, 0.3, 0.5, 0.1;

    // Obstacles sit between the two flange positions, so the straight joint
    // path is not the answer and the planner must find a detour.
    const Vec3 p0 = forward(home).block<3, 1>(0, 3);
    const Vec3 p1 = forward(pick).block<3, 1>(0, 3);
    const Vec3 mid = 0.5 * (p0 + p1);

    Box box;
    box.center = mid + Vec3(0.0, 0.15, 0.0);
    box.half_extents = Vec3(0.05, 0.05, 0.05);
    CapsuleChecker scene({Sphere{mid + Vec3(0.0, -0.05, 0.10), 0.05}, box});

    // Precondition: the start and goal are free, so failures are the planner's fault.
    const bool endpoints_free = !scene.inCollision(home) && !scene.inCollision(pick);
    std::printf("[%s] endpoints_free\n", endpoints_free ? "PASS" : "FAIL");
    if (!endpoints_free) {
        std::printf("\nFAILURES: move the obstacles in this test\n");
        return 1;
    }

    const int seeds = 10;
    int solved = 0, bad_retime = 0;
    std::size_t total_samples = 0;

    for (int s = 1; s <= seeds; ++s) {
        PlanOptions po;
        po.seed = static_cast<std::uint32_t>(s);
        po.max_iterations = 20000;
        const PlanResult plan = planRRTConnect(home, pick, scene, po);
        if (!plan.ok) {
            std::printf("seed %2d: planner failed (%s)\n", s, plan.reason);
            continue;
        }

        // Retime the shortcut vertices. Each segment is a chord the smoother validated.
        const std::vector<JointVector> waypoints = shortcutPath(plan.path, scene);

        const RetimeResult rt = retimeWaypoints(waypoints, 100, scene);
        if (!rt.ok) {
            ++bad_retime;
            std::printf("seed %2d: retime failed (%s)\n", s, rt.reason);
            continue;
        }

        // Independent check: every retimed sample is free, and the path ends at the goal.
        bool free_ok = true;
        for (const JointVector& q : rt.q) {
            if (scene.collidingLink(q) >= 0) free_ok = false;
        }
        const bool ends_ok = (rt.q.back() - pick).norm() < 1e-9;
        if (!free_ok || !ends_ok) ++bad_retime;

        ++solved;
        total_samples += rt.q.size();
        std::printf("seed %2d: plan %4zu samples, retimed %5zu samples, iterations %5zu [%s]\n",
                    s, plan.path.size(), rt.q.size(), plan.iterations,
                    (free_ok && ends_ok) ? "ok" : "BAD");
    }

    const bool pass = solved >= 9 && bad_retime == 0;
    std::printf("\nsolved: %d / %d seeds, bad outputs: %d\n", solved, seeds, bad_retime);
    if (solved > 0)
        std::printf("average retimed length: %.0f samples\n",
                    static_cast<double>(total_samples) / solved);
    std::printf("%s\n", pass ? "ALL PASS" : "FAILURES");
    return pass ? 0 : 1;
}
