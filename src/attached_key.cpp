#include "puma/attached_key.hpp"

#include <utility>
#include <variant>

#include "puma/kinematics.hpp"

namespace puma {
namespace {

constexpr double kHalfCube = 0.00125;  // 2.5 mm cube head
constexpr double kPyrBaseX = -0.045;   // the cube's far face: centre -43.75 mm, half 1.25 mm
constexpr double kPyrHalf = 0.0025;    // 5 mm square base

ConvexShape obstacleShape(const Obstacle& o) {
    if (const Sphere* s = std::get_if<Sphere>(&o)) return ConvexShape::makeSphere(s->center, s->radius);
    return ConvexShape::makeBox(std::get<Box>(o));
}

Eigen::Vector3d toBase(const Transform& T, const Eigen::Vector3d& p) {
    return T.block<3, 3>(0, 0) * p + T.block<3, 1>(0, 3);
}

}  // namespace

Eigen::Vector3d keyTipPoint(const JointVector& q) {
    return toBase(forward(q), keyTipLocal());
}

std::vector<ConvexShape> heldKeyPieces(const JointVector& q) {
    const Transform T = forward(q);
    const Eigen::Vector3d c = touchOffsetLocal();  // centre of the cube head

    std::vector<Eigen::Vector3d> cube;
    for (double sx : {-1.0, 1.0})
        for (double sy : {-1.0, 1.0})
            for (double sz : {-1.0, 1.0})
                cube.push_back(toBase(T, c + kHalfCube * Eigen::Vector3d(sx, sy, sz)));

    std::vector<Eigen::Vector3d> pyr;
    for (double sy : {-1.0, 1.0})
        for (double sz : {-1.0, 1.0})
            pyr.push_back(toBase(T, Eigen::Vector3d(kPyrBaseX, kPyrHalf * sy, kPyrHalf * sz)));
    pyr.push_back(toBase(T, keyTipLocal()));

    return {ConvexShape::makeHull(std::move(cube)), ConvexShape::makeHull(std::move(pyr))};
}

GraspChecker::GraspChecker(std::vector<Obstacle> obstacles, bool held)
    : arm_(obstacles), obs_(std::move(obstacles)), held_(held) {}

bool GraspChecker::inCollision(const JointVector& q) const { return collidingLink(q) >= 0; }

int GraspChecker::collidingLink(const JointVector& q) const {
    const int link = arm_.collidingLink(q);
    if (link >= 0 || !held_) return link;
    for (const ConvexShape& piece : heldKeyPieces(q))
        for (const Obstacle& o : obs_)
            if (convexIntersect(piece, obstacleShape(o))) return 5;
    return -1;
}

}  // namespace puma
