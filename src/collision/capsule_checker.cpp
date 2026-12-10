#include "puma/collision/capsule_checker.hpp"
#include "puma/collision/convex_shape.hpp"

#include <algorithm>
#include <array>
#include <cmath>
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
        const std::size_t k = static_cast<std::size_t>(piece.offset) + static_cast<std::size_t>(i);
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

// Support of the Minkowski difference a - b in direction d, projected on d.
// For unit d this is the distance from the origin to the supporting plane of a - b.
double supportAlong(const ConvexShape& a, const ConvexShape& b, const Vec3& d) {
    return (a.support(d) - b.support(-d)).dot(d);
}

// Penetration depth for overlapping shapes: the smallest distance from the origin to the
// boundary of a - b. That equals the minimum of supportAlong over unit directions.
// Sampled on a Fibonacci sphere, then refined by a shrinking local search.
double penetrationDepth(const ConvexShape& a, const ConvexShape& b) {
    constexpr int kSamples = 256;
    const double golden = 3.14159265358979323846 * (3.0 - std::sqrt(5.0));

    Vec3 best_dir = Vec3::UnitX();
    double best = std::numeric_limits<double>::infinity();
    for (int i = 0; i < kSamples; ++i) {
        const double z = 1.0 - 2.0 * (i + 0.5) / kSamples;
        const double r = std::sqrt(std::max(0.0, 1.0 - z * z));
        const double phi = golden * i;
        const Vec3 d(r * std::cos(phi), r * std::sin(phi), z);
        const double v = supportAlong(a, b, d);
        if (v < best) {
            best = v;
            best_dir = d;
        }
    }

    // Local refinement: try small tilts of the current direction, keep any that improve.
    double step = 0.1;
    while (step > 1e-7) {
        bool improved = false;
        const Vec3 axes[3] = {Vec3::UnitX(), Vec3::UnitY(), Vec3::UnitZ()};
        for (const Vec3& ax : axes) {
            for (double s : {step, -step}) {
                const Vec3 cand = (best_dir + s * ax).normalized();
                const double v = supportAlong(a, b, cand);
                if (v < best) {
                    best = v;
                    best_dir = cand;
                    improved = true;
                }
            }
        }
        if (!improved) step *= 0.5;
    }
    return best;
}

// Signed gap between two convex shapes: positive when separated, negative depth when overlapping.
double signedGap(const ConvexShape& a, const ConvexShape& b) {
    if (convexIntersect(a, b)) return -penetrationDepth(a, b);
    return convexDistance(a, b);
}

}  // namespace

std::vector<Vec3> measuredPieceCentroids(const JointVector& q) {
    const FramePoses f = framePoses(q);
    std::vector<Vec3> out;
    out.reserve(kPartPieces.size());
    for (const PartPiece& piece : kPartPieces) {
        Vec3 sum = Vec3::Zero();
        for (int i = 0; i < piece.count; ++i) {
            const std::size_t k = static_cast<std::size_t>(piece.offset) + static_cast<std::size_t>(i);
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
            best = std::min(best, signedGap(shape, obstacleShape(o)));
    }
    return best;
}

}  // namespace puma