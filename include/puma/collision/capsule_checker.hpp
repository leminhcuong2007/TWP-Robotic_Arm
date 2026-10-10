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

    // Index of the link with the deepest penetration, or -1 if no link penetrates.
    int collidingLink(const JointVector& q) const override;

    // Smallest surface-to-surface gap over all links and obstacles (m).
    // Negative means penetration. +infinity when there are no obstacles.
    double clearance(const JointVector& q) const;

private:
    // Smallest gap between one capsule and any obstacle.
    double capsuleClearance(const Capsule& c) const;

    std::vector<Obstacle> obs_;
};

}  // namespace puma
