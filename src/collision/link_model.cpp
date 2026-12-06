#include "puma/collision/link_model.hpp"

#include "puma/kinematics.hpp"

namespace puma {

std::array<Capsule, 6> linkCapsules(const JointVector& q) {
    const auto frames = forwardAllFrames(q);
    std::array<Capsule, 6> caps;
    for (int i = 0; i < 6; ++i) {
        caps[i].a = frames[i].block<3, 1>(0, 3);
        caps[i].b = frames[i + 1].block<3, 1>(0, 3);
        caps[i].radius = LINK_RADII[i] * linkRadiusScale();
    }
    return caps;
}

}  // namespace puma
