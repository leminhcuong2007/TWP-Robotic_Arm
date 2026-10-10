#pragma once

#include <cstddef>
#include <vector>

#include "puma/collision/collision_checker.hpp"
#include "puma/types.hpp"

namespace puma {

struct RetimeResult {
    bool ok = false;
    std::vector<JointVector> q;  // samples, filled only when ok
    const char* reason = "";
};

// Quintic move through each waypoint in turn. Every segment starts and ends at rest,
// so the arm slows to a stop at each waypoint. Each sample is checked for collision.
RetimeResult retimeWaypoints(const std::vector<JointVector>& waypoints,
                             std::size_t steps_per_segment,
                             const CollisionChecker& checker = NullChecker{});

}  // namespace puma
