#pragma once

#include <variant>
#include <vector>

#include "puma/collision/collision_checker.hpp"
#include "puma/collision/geometry.hpp"
#include "puma/types.hpp"

namespace puma {

using Obstacle = std::variant<Sphere, Box>;

inline double& envelopeScale() {
    static double s = 1.0;
    return s;
}

class CapsuleChecker final : public CollisionChecker {
public:
    explicit CapsuleChecker(std::vector<Obstacle> obstacles);

    CapsuleChecker(std::vector<Obstacle> obstacles, double margin);

    bool inCollision(const JointVector& q) const override;

    int collidingLink(const JointVector& q) const override;

    double clearance(const JointVector& q) const;

private:
    std::vector<Obstacle> obs_;
};

std::vector<Vec3> measuredPieceCentroids(const JointVector& q);

}  // namespace puma