#pragma once

#include "puma/types.hpp"

namespace puma {

// Phase 2 implements this with capsules and obstacles.
class CollisionChecker {
public:
    virtual ~CollisionChecker() = default;

    virtual bool inCollision(const JointVector& q) const = 0;

    // Index of the link (0..5) with the deepest penetration, or -1 if none.
    // The default returns 0 or -1; checkers that know their links override it.
    virtual int collidingLink(const JointVector& q) const {
        return inCollision(q) ? 0 : -1;
    }
};

// Phase 1 default: nothing is ever in collision.
class NullChecker final : public CollisionChecker {
public:
    bool inCollision(const JointVector&) const override { return false; }
    int collidingLink(const JointVector&) const override { return -1; }
};

}  // namespace puma
