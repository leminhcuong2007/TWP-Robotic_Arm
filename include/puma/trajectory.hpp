#pragma once

#include <cstddef>
#include <vector>

#include "puma/collision/collision_checker.hpp"
#include "puma/types.hpp"

namespace puma {

struct CartesianOptions {
    std::size_t steps = 200;      // samples, including both endpoints
    double max_joint_step = 0.2;  // largest allowed joint change between samples (rad)
};

struct TrajectoryResult {
    bool ok = false;
    std::vector<JointVector> q;   // samples, filled only when ok
    std::size_t fail_step = 0;    // index of the first failing sample
    const char* reason = "";      // "collision", "unreachable", "branch jump", ...
    int collided_link = -1;       // link (0..5) that collided, or -1
    int branch_switches = 0;      // samples whose IK branch label differs from the previous one
};

// Joint-space move with quintic time scaling: zero velocity and acceleration at both ends.
TrajectoryResult quinticJointPath(const JointVector& q0, const JointVector& q1,
                                  std::size_t steps,
                                  const CollisionChecker& checker = NullChecker{});

// Straight Cartesian line from FK(q0) to target, solved with numerical IK, seeded from the previous sample.
TrajectoryResult cartesianLine(const JointVector& q0, const Transform& target,
                               const CartesianOptions& opts = {},
                               const CollisionChecker& checker = NullChecker{});

}  // namespace puma
