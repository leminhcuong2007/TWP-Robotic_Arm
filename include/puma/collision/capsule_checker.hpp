#pragma once

#include <variant>
#include <vector>

#include "puma/collision/collision_checker.hpp"
#include "puma/collision/geometry.hpp"
#include "puma/types.hpp"

namespace puma {

using Obstacle = std::variant<Sphere, Box>;

// Checks each link capsule against each obstacle.
class CapsuleChecker final : public CollisionChecker {
public:
    explicit CapsuleChecker(std::vector<Obstacle> obstacles);

    bool inCollision(const JointVector& q) const override;

    // Smallest surface-to-surface gap over all links and obstacles (m).
    // Negative means penetration. +infinity when there are no obstacles.
    double clearance(const JointVector& q) const;

private:
    std::vector<Obstacle> obs_;
};

}  // namespace puma
