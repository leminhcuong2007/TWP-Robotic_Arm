#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "puma/collision/collision_checker.hpp"
#include "puma/types.hpp"

namespace puma {

struct SmoothOptions {
    std::size_t attempts = 300;   // random shortcut attempts
    double edge_step = 0.02;      // collision-check spacing (rad, inf-norm)
    std::uint32_t seed = 1;       // fixed seed, so results are reproducible
};

// Total joint-space path length, sum of Euclidean distances between samples.
double pathLength(const std::vector<JointVector>& path);

// Shortcut the path with random collision-free chords. Returns only the surviving
// vertices. Every segment between consecutive vertices is a chord that was
// checked at edge_step, so it is safe to retime.
std::vector<JointVector> shortcutPath(const std::vector<JointVector>& path,
                                      const CollisionChecker& checker,
                                      const SmoothOptions& opts = {});

// shortcutPath, then densify to edge_step. Returns the input unchanged if invalid.
std::vector<JointVector> smoothPath(const std::vector<JointVector>& path,
                                    const CollisionChecker& checker,
                                    const SmoothOptions& opts = {});

}  // namespace puma
