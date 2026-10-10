#include "puma/collision/capsule_checker.hpp"

#include <algorithm>
#include <limits>
#include <type_traits>
#include <utility>

#include "puma/collision/link_model.hpp"

namespace puma {
namespace {

double gapToSphere(const Capsule& c, const Sphere& s) {
    return pointSegmentDistance(s.center, c.a, c.b) - c.radius - s.radius;
}

double gapToBox(const Capsule& c, const Box& b) {
    return segmentBoxDistance(c.a, c.b, b) - c.radius;
}

}  // namespace

CapsuleChecker::CapsuleChecker(std::vector<Obstacle> obstacles)
    : obs_(std::move(obstacles)) {}

double CapsuleChecker::clearance(const JointVector& q) const {
    const auto caps = linkCapsules(q);
    double best = std::numeric_limits<double>::infinity();
    for (const Capsule& c : caps) {
        for (const Obstacle& o : obs_) {
            const double g = std::visit([&c](const auto& shape) -> double {
                using T = std::decay_t<decltype(shape)>;
                if constexpr (std::is_same_v<T, Sphere>) {
                    return gapToSphere(c, shape);
                } else {
                    return gapToBox(c, shape);
                }
            }, o);
            best = std::min(best, g);
        }
    }
    return best;
}

bool CapsuleChecker::inCollision(const JointVector& q) const {
    return clearance(q) < 0.0;
}

}  // namespace puma
