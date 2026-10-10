#pragma once

#include <cstdint>
#include <optional>

#include "puma/types.hpp"

namespace puma {

struct NumericIKOptions {
    int max_iterations = 200;
    double tolerance = 1e-9;   // convergence threshold on the 6D error norm
    double damping = 1e-2;     // lambda in damped least squares
    double max_step = 0.2;     // largest joint change per iteration (rad)
    int restarts = 50;         // extra random starts if the seed fails
    std::uint32_t rng_seed = 42;  // fixed seed, so results are reproducible
};

// Tries the seed first, then random restarts within the joint limits.
// Joints are clamped to their limits at every iteration.
// Returns the first converged solution, or std::nullopt. Never throws.
std::optional<JointVector> solveNumericIK(const Transform& target,
                                          const JointVector& seed,
                                          const NumericIKOptions& opts = {});

}  // namespace puma
