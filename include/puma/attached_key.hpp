#pragma once

#include <vector>

#include <Eigen/Core>

#include "puma/collision/capsule_checker.hpp"
#include "puma/collision/collision_checker.hpp"
#include "puma/collision/convex_shape.hpp"
#include "puma/grasp_ik.hpp"
#include "puma/types.hpp"

namespace puma {

// The key, in the end-effector (joint 7) frame, m:
//   cube head: 2.5 mm side, centred on the touch point (touchOffsetLocal)
//   pyramid:   5 mm square base on the cube's far face, tip 7.5 mm further along -x
// Total length 10 mm. The key runs away from the connector, so it never enters the hand or the
// connector.
inline Eigen::Vector3d keyTipLocal() { return Eigen::Vector3d(-0.0525, 0.0, 0.0); }

// Tip of the key in the base frame at q (m).
Eigen::Vector3d keyTipPoint(const JointVector& q);

// Convex pieces of the held key in the base frame at q: the cube head and the pyramid.
std::vector<ConvexShape> heldKeyPieces(const JointVector& q);

// Collision checker for the arm, with an optional held key. When the key is held, it is checked
// against every obstacle, and a key collision reports link index 5 (joint 7). With held = false
// it matches CapsuleChecker exactly.
class GraspChecker final : public CollisionChecker {
public:
    GraspChecker(std::vector<Obstacle> obstacles, bool held);

    bool inCollision(const JointVector& q) const override;
    int collidingLink(const JointVector& q) const override;

    bool held() const { return held_; }
    void setHeld(bool held) { held_ = held; }

private:
    CapsuleChecker arm_;        // declared first: initialised from the obstacles before they move
    std::vector<Obstacle> obs_;
    bool held_;
};

}  // namespace puma
