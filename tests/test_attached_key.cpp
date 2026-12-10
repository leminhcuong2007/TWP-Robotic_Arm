#include <array>
#include <cstdio>
#include <random>
#include <vector>

#include "puma/attached_key.hpp"
#include "puma/collision/capsule_checker.hpp"
#include "puma/dh.hpp"
#include "puma/kinematics.hpp"

namespace {

int g_failed = 0;

void check(bool ok, const char* name) {
    std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++g_failed;
}

}  // namespace

int main() {
    using namespace puma;

    JointVector zero = JointVector::Zero();
    JointVector p1;
    p1 << 0.6, 0.4, -0.5, 0.3, 0.2, 1.0;
    JointVector p2;
    p2 << -0.8, 1.1, -0.9, -0.4, 0.5, -2.0;
    const std::vector<JointVector> poses = {zero, p1, p2};

    // 1. The key tip follows the hand: a probe at the tip collides only when the key is held.
    //    The probe is far from the rest of the arm, so only the key can touch it.
    bool tip_free = true, tip_hit = true, tip_link = true;
    for (const JointVector& q : poses) {
        const Eigen::Vector3d tip = keyTipPoint(q);
        const std::vector<Obstacle> probe = {Sphere{tip, 0.0005}};
        const GraspChecker free_key(probe, false);
        const GraspChecker held_key(probe, true);
        std::printf("pose %d free clearance %.6f colliding_link %d\n",
            (int)(&q - &poses[0]), free_key.clearance(q), free_key.collidingLink(q));
        if (free_key.inCollision(q)) tip_free = false;
        if (!held_key.inCollision(q)) tip_hit = false;
        if (held_key.collidingLink(q) != 5) tip_link = false;
    }
    check(tip_free, "tip_probe_clear_when_not_held");
    check(tip_hit, "tip_probe_hit_when_held");
    check(tip_link, "key_collision_reports_link_5");

    // 2. The key moves with the arm: the tip is in a different place at each pose.
    const double moved = (keyTipPoint(zero) - keyTipPoint(p1)).norm();
    std::printf("tip displacement zero -> p1: %.4f m\n", moved);
    check(moved > 0.01, "tip_moves_with_arm");

    // 3. A held key does not hit a far obstacle.
    const GraspChecker far_held({Sphere{Vec3(5.0, 5.0, 5.0), 0.05}}, true);
    check(!far_held.inCollision(zero), "far_obstacle_clear_when_held");

    // 4. With the key free, GraspChecker agrees with CapsuleChecker on random configurations.
    std::mt19937 rng(11);
    std::array<std::uniform_real_distribution<double>, 6> dists;
    for (int i = 0; i < 6; ++i)
        dists[i] = std::uniform_real_distribution<double>(PUMA560_DH[i].qmin, PUMA560_DH[i].qmax);

    const std::vector<Obstacle> scene = {Sphere{Vec3(0.55, 0.20, 0.20), 0.05},
                                         Box{Vec3(0.30, -0.25, 0.45), Eigen::Matrix3d::Identity(),
                                             Vec3(0.04, 0.04, 0.04)}};
    const CapsuleChecker arm(scene);
    const GraspChecker grasp(scene, false);
    int mismatch = 0;
    for (int n = 0; n < 200; ++n) {
        JointVector q;
        for (int i = 0; i < 6; ++i) q(i) = dists[i](rng);
        if (arm.inCollision(q) != grasp.inCollision(q)) ++mismatch;
    }
    std::printf("mismatches with the key free: %d / 200\n", mismatch);
    check(mismatch == 0, "free_key_matches_capsule_checker");

    std::printf("\n%s (%d failed)\n", g_failed == 0 ? "ALL PASS" : "FAILURES", g_failed);
    return g_failed == 0 ? 0 : 1;
}
