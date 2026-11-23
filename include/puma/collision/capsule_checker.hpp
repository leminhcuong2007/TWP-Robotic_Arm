#pragma once

#include <variant>
#include <vector>

#include "puma/collision/collision_checker.hpp"
#include "puma/collision/geometry.hpp"
#include "puma/types.hpp"

namespace puma {

using Obstacle = std::variant<Sphere, Box>;

// Collision of the measured arm with obstacles. The arm is a set of convex parts, generated
// from python/puma_sim/parts.py into measured_parts.hpp. Each part is posed by its DH frame.
// Parts are not checked against each other. The class keeps its stick-model name.
class CapsuleChecker final : public CollisionChecker {
public:
    explicit CapsuleChecker(std::vector<Obstacle> obstacles);
    // Obstacles grow by margin (m) before any test, so a part within margin of an obstacle
    // counts as contact. Boxes grow as a cube, which is conservative. clearance() is then
    // measured from the grown obstacles, so it is the true clearance minus margin.
    CapsuleChecker(std::vector<Obstacle> obstacles, double margin);

    bool inCollision(const JointVector& q) const override;

    // Lowest link index (0..5) with a part touching an obstacle, or -1.
    int collidingLink(const JointVector& q) const override;

    // Smallest separation between any part and any obstacle (m). Zero on contact.
    // +infinity when there are no obstacles. Never negative: penetration depth is not computed.
    double clearance(const JointVector& q) const;

private:
    std::vector<Obstacle> obs_;
};

// Centroid of each measured part in the base frame at q, in part order. For tests.
std::vector<Vec3> measuredPieceCentroids(const JointVector& q);

}  // namespace puma