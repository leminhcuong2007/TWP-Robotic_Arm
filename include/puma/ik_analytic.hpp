#pragma once

#include <vector>

#include "puma/types.hpp"

namespace puma {

// Closed-form IK for the PUMA 560 (spherical wrist, standard DH).
// Returns every joint vector within limits that reaches `target`. The 8
// arm/wrist branches can expand to more joint vectors when joints 4 and 6
// (range ~266 deg) admit several 2*pi wraps:
// up to 8 branches (shoulder L/R, elbow U/D, wrist N/F).
// Empty if the target is unreachable. Each solution is verified by FK.
std::vector<JointVector> solveAnalyticIK(const Transform& target);

}  // namespace puma
