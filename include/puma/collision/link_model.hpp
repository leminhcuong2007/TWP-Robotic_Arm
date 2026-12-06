#pragma once

#include <array>

#include "puma/collision/geometry.hpp"
#include "puma/types.hpp"

namespace puma {

// Approximate link radii (m), one per link. Modeling choice, not from the toolbox.
inline constexpr std::array<double, 6> LINK_RADII = {0.08, 0.06, 0.06, 0.05, 0.04, 0.04};
// Global multiplier on LINK_RADII for the Section 3.7 sensitivity study. 1.0 is nominal.
inline double& linkRadiusScale() { static double s = 1.0; return s; }

// Capsule for each of the 6 links, in the order link 1..6.
// Link i runs from frame i-1 origin to frame i origin.
std::array<Capsule, 6> linkCapsules(const JointVector& q);

}  // namespace puma
