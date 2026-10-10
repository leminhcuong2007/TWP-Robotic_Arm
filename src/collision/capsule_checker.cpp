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

double CapsuleChecker::capsuleClearance(const Capsule& c) const {
    double best = std::numeric_limits<double>::infinity();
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
    return best;
}

double CapsuleChecker::clearance(const JointVector& q) const {
    double best = std::numeric_limits<double>::infinity();
    for (const Capsule& c : linkCapsules(q)) {
        best = std::min(best, capsuleClearance(c));
    }
    return best;
}

bool CapsuleChecker::inCollision(const JointVector& q) const {
    return clearance(q) < 0.0;
}

int CapsuleChecker::collidingLink(const JointVector& q) const {
    const auto caps = linkCapsules(q);
    int worst = -1;
    double worst_gap = 0.0;
    for (int i = 0; i < 6; ++i) {
        const double g = capsuleClearance(caps[i]);
        if (g < 0.0 && (worst < 0 || g < worst_gap)) {
            worst = i;
            worst_gap = g;
        }
    }
    return worst;
}

}  // namespace puma
