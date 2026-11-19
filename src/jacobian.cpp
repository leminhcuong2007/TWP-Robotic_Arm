#include "puma/jacobian.hpp"

#include <Eigen/Geometry>  // provides Vector3d::cross()

#include "puma/kinematics.hpp"

namespace puma {

Jacobian geometricJacobian(const JointVector& q) {
    const auto frames = forwardAllFrames(q);
    const Eigen::Vector3d pe = forward(q).block<3, 1>(0, 3);

    Jacobian J;
    for (int j = 0; j < 6; ++j) {
        const Eigen::Vector3d z = frames[j].block<3, 1>(0, 2);
        const Eigen::Vector3d p = frames[j].block<3, 1>(0, 3);
        J.block<3, 1>(0, j) = z.cross(pe - p);
        J.block<3, 1>(3, j) = z;
    }
    return J;
}

}  // namespace puma
