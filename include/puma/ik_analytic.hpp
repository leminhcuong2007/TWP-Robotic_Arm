#pragma once

#include <vector>

#include "puma/types.hpp"

namespace puma {

// One analytic solution and its branch label:
//   branch = shoulder * 4 + elbow * 2 + wrist
//   shoulder: 0 = right, 1 = left
//   elbow:    0 = up,    1 = down
//   wrist:    0 = not flipped, 1 = flipped
struct AnalyticSolution {
    JointVector q;
    int branch;  // 0..7
};

// Every joint vector within limits that reaches `target`, with its branch label.
std::vector<AnalyticSolution> solveAnalyticIKLabeled(const Transform& target);

// Same solutions without labels.
std::vector<JointVector> solveAnalyticIK(const Transform& target);

}  // namespace puma
