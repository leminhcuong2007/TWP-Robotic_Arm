#pragma once

#include "puma/types.hpp"

namespace puma {

// Phase 2 implements this with capsules and obstacles.
class CollisionChecker {
public:
    virtual ~CollisionChecker() = default;
    virtual bool inCollision(const JointVector& q) const = 0;
};

// Phase 1 default: nothing is ever in collision.
class NullChecker final : public CollisionChecker {
public:
    bool inCollision(const JointVector&) const override { return false; }
};

}  // namespace puma
