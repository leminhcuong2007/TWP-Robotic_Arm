#pragma once

#include <Eigen/Core>

namespace puma {

// Joint angles in radians, one entry per joint.
using JointVector = Eigen::Matrix<double, 6, 1>;

// Homogeneous 4x4 transform (rotation + translation), in meters.
using Transform = Eigen::Matrix4d;

}  // namespace puma
