#include "puma/kinematics.hpp"

#include <cmath>

#include "puma/dh.hpp"

namespace puma {
namespace {

Transform dhTransform(double theta, double d, double a, double alpha) {
    const double ct = std::cos(theta), st = std::sin(theta);
    const double ca = std::cos(alpha), sa = std::sin(alpha);

    Transform T;
    T << ct, -st * ca,  st * sa, a * ct,
         st,  ct * ca, -ct * sa, a * st,
         0.0,      sa,       ca,     d,
         0.0,     0.0,      0.0,   1.0;
    return T;
}

}  // namespace

std::array<Transform, 7> forwardAllFrames(const JointVector& q) {
    std::array<Transform, 7> frames;
    frames[0] = Transform::Identity();
    for (int i = 0; i < 6; ++i) {
        const DHLink& link = PUMA560_DH[i];
        frames[i + 1] = frames[i] * dhTransform(q[i] + link.theta_offset,
                                                link.d, link.a, link.alpha);
    }
    return frames;
}

Transform forward(const JointVector& q) {
    return forwardAllFrames(q)[6];
}

}  // namespace puma