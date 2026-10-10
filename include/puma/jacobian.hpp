#pragma once

#include <Eigen/Core>

#include "puma/types.hpp"

namespace puma {

// 6x6 geometric Jacobian. Rows 0-2: linear velocity, rows 3-5: angular velocity.
// Columns: joints 1..6.
using Jacobian = Eigen::Matrix<double, 6, 6>;

Jacobian geometricJacobian(const JointVector& q);

}  // namespace puma