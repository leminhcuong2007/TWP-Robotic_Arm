#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "puma/collision/collision_checker.hpp"
#include "puma/types.hpp"

namespace puma {

struct PlanOptions {
    std::size_t max_iterations = 5000;  // random samples before giving up
    double step = 0.1;                  // max joint change per tree extension (rad, inf-norm)
    double edge_step = 0.02;            // collision-check spacing along each edge (rad, inf-norm)
    std::uint32_t seed = 1;             // fixed seed, so runs are reproducible
};

struct PlanResult {
    bool ok = false;
    std::vector<JointVector> path;  // start..goal, every sample collision-free, only when ok
    std::size_t iterations = 0;
    const char* reason = "";
};

// Joint-space RRT-Connect. Returns a path where consecutive samples are at most
// opts.edge_step apart (inf-norm) and every sample is collision-free.
PlanResult planRRTConnect(const JointVector& start, const JointVector& goal,
                          const CollisionChecker& checker, const PlanOptions& opts = {});

}  // namespace puma
