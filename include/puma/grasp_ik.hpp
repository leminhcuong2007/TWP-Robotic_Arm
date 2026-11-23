#pragma once

#include <optional>

#include <Eigen/Core>

#include "puma/ik_numeric.hpp"
#include "puma/types.hpp"

namespace puma {

// Touch point of the hand, in the end-effector (joint 7) frame, m. This is the centre of the
// 7.5 mm hand cube: x = -(40 + 3.75) mm. It lies on joint 6's axis, so q6 does not move it.
inline Eigen::Vector3d touchOffsetLocal() { return Eigen::Vector3d(-0.04375, 0.0, 0.0); }

// Position of the touch point for joint vector q (base frame, m).
Eigen::Vector3d touchPoint(const JointVector& q,
                           const Eigen::Vector3d& touch_local = touchOffsetLocal());

// Joints that put the touch point at `target` (base frame, m). Orientation is free.
// Damped least squares on the three position rows of the touch-point Jacobian, with the same
// restarts and joint limits as solveNumericIK. Returns std::nullopt if no solution converges.
std::optional<JointVector> solvePositionIK(const Eigen::Vector3d& target, const JointVector& seed,
                                           const Eigen::Vector3d& touch_local = touchOffsetLocal(),
                                           const NumericIKOptions& opts = {});

}  // namespace puma
