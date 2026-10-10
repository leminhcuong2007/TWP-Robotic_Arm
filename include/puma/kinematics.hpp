#pragma once

#include <array>

#include "puma/types.hpp"

namespace puma {

// Base frame (index 0) followed by the six link frames (indices 1..6).
// Standard DH: T_i = RotZ(theta_i) * TransZ(d_i) * TransX(a_i) * RotX(alpha_i).
std::array<Transform, 7> forwardAllFrames(const JointVector& q);

// End-effector pose only.
Transform forward(const JointVector& q);

}  // namespace puma