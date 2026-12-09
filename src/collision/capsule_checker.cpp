#include "puma/collision/capsule_checker.hpp"
#include "puma/collision/convex_shape.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <utility>
#include <variant>

#include "puma/collision/measured_parts.hpp"
#include "puma/dh.hpp"
#include "puma/kinematics.hpp"

namespace puma {
namespace {

using FramePoses = std::array<Transform, 7>;

// DH frames 0..6 for q. Frame 6 includes the tool, so it is the measured end frame.
FramePoses framePoses(const JointVector& q) {
    FramePoses f = forwardAllFrames(q);
    Transform tool;
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) tool(r, c) = PUMA560_TOOL[4 * r + c];
    f[6] = f[6] * tool;
    return f;
}

Vec3 applyPose(const Transform& T, const Vec3& p) {
    return T.block<3, 3>(0, 0) * p + T.block<3, 1>(0, 3);
}

Vec3 pointOf(std::size_t i) {
    return Vec3(kPartPoints[3 * i], kPartPoints[3 * i + 1], kPartPoints[3 * i + 2]);
}

ConvexShape posedPiece(const PartPiece& piece, const FramePoses& f) {
    std::vector<Vec3> pts;
    pts.reserve(static_cast<std::size_t>(piece.count));
    for (std::size_t i = 0; i < static_cast<std::size_t>(piece.count); ++i) {
        const std::size_t k = static_cast<std::size_t>(piece.offset) + i;
        pts.push_back(applyPose(f[static_cast<std::size_t>(piece.dh_frame)], pointOf(k)));
    }
    const double eta = envelopeScale();
    if (eta != 1.0) {
        Vec3 c = Vec3::Zero();
        for (const Vec3& p : pts) c += p;
        c /= static_cast<double>(pts.size());
        for (Vec3& p : pts) p = c + eta * (p - c);
    }
    return ConvexShape::makeHull(std::move(pts));
}

ConvexShape obstacleShape(const Obstacle& o) {
    if (const Sphere* s = std::get_if<Sphere>(&o)) return ConvexShape::makeSphere(s->center, s->radius);
    return ConvexShape::makeBox(std::get<Box>(o));
}

}  // namespace

std::vector<Vec3> measuredPieceCentroids(const JointVector& q) {
    const FramePoses f = framePoses(q);
    std::vector<Vec3> out;
    out.reserve(kPartPieces.size());
    for (const PartPiece& piece : kPartPieces) {
        Vec3 sum = Vec3::Zero();
        for (int i = 0; i < piece.count; ++i) {
            const std::size_t k = static_cast<std::size_t>(piece.offset + i);
            sum += applyPose(f[static_cast<std::size_t>(piece.dh_frame)], pointOf(k));
        }
        out.emplace_back(sum / static_cast<double>(piece.count));
    }
    return out;
}

CapsuleChecker::CapsuleChecker(std::vector<Obstacle> obstacles) : obs_(std::move(obstacles)) {}

CapsuleChecker::CapsuleChecker(std::vector<Obstacle> obstacles, double margin)
    : obs_(std::move(obstacles)) {
    for (Obstacle& o : obs_) {
        if (Sphere* s = std::get_if<Sphere>(&o)) {
            s->radius += margin;
        } else {
            std::get<Box>(o).half_extents += Vec3::Constant(margin);
        }
    }
}

bool CapsuleChecker::inCollision(const JointVector& q) const { return collidingLink(q) >= 0; }

int CapsuleChecker::collidingLink(const JointVector& q) const {
    if (obs_.empty()) return -1;
    const FramePoses f = framePoses(q);
    for (const PartPiece& piece : kPartPieces) {  // ordered by link, so the first hit is the lowest link
        const ConvexShape shape = posedPiece(piece, f);
        for (const Obstacle& o : obs_)
            if (convexIntersect(shape, obstacleShape(o))) return piece.link;
    }
    return -1;
}

double CapsuleChecker::clearance(const JointVector& q) const {
    double best = std::numeric_limits<double>::infinity();
    const FramePoses f = framePoses(q);
    for (const PartPiece& piece : kPartPieces) {
        const ConvexShape shape = posedPiece(piece, f);
        for (const Obstacle& o : obs_)
            best = std::min(best, convexDistance(shape, obstacleShape(o)));
    }
    return best;
}

}  // namespace puma