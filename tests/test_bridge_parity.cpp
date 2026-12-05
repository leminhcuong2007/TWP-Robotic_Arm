// Bridge parity: native CapsuleChecker::clearance on fixed poses and the boss scene.
// Counterpart: tests/python/bridge_parity.py, which must use the same poses and obstacles.
// Obstacle values are copied from scenes/boss_scene.yaml (one sphere, one axis-aligned box).
// Output: one line per pose, "index clearance", clearance printed with 17 significant digits.
// Date of criteria fixed: [fill in]
#include <cstdio>
#include <vector>

#include "puma/collision/capsule_checker.hpp"
#include "puma/types.hpp"

int main() {
    using namespace puma;

    std::vector<Obstacle> obs;

    Sphere s;
    s.center = Vec3(0.10709284990502874, -0.18192463329515268, 1.5989164534835187);
    s.radius = 0.05;
    obs.push_back(s);

    Box b;
    b.center = Vec3(0.10709284990502874, 0.01807536670484733, 1.4989164534835187);
    b.axes = Eigen::Matrix3d::Identity();  // no rotation in the scene file
    b.half_extents = Vec3(0.05, 0.05, 0.05);
    obs.push_back(b);

    const CapsuleChecker checker(obs);

    const double poses[5][6] = {
        {0.0,              1.5707963267948966, -1.5707963267948966, 0.0,              0.0,              0.0},  // home
        {0.2,              1.0,                -0.8,                 0.3,              0.5,              0.1},  // pick
        {0.0,              0.7853981633974483,  3.141592653589793,   0.0,              0.7853981633974483, 0.0},  // nominal
        {0.6,              0.4,                -0.5,                 0.3,              0.2,              1.0},
        {-0.8,             1.1,                -0.9,                -0.4,              0.5,             -2.0},
    };

    for (int i = 0; i < 5; ++i) {
        JointVector q;
        for (int j = 0; j < 6; ++j) q(j) = poses[i][j];
        std::printf("%d %.17g\n", i, checker.clearance(q));
    }
    return 0;
}