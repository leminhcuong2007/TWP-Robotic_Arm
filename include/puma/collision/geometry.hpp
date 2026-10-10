#pragma once

#include <Eigen/Core>

namespace puma {

using Vec3 = Eigen::Vector3d;

struct Sphere {
    Vec3 center = Vec3::Zero();
    double radius;
};

// A segment with a radius around it: the usual link model.
struct Capsule {
    Vec3 a;
    Vec3 b;
    double radius;
};

// Oriented box. Columns of `axes` are unit box axes in the world frame.
struct Box {
    Vec3 center = Vec3::Zero();
    Eigen::Matrix3d axes = Eigen::Matrix3d::Identity();
    Vec3 half_extents = Vec3::Zero();
};

// Distance from point p to segment ab.
double pointSegmentDistance(const Vec3& p, const Vec3& a, const Vec3& b);

// Distance between segments p1q1 and p2q2. Handles parallel and degenerate
// (point-like) segments.
double segmentSegmentDistance(const Vec3& p1, const Vec3& q1,
                              const Vec3& p2, const Vec3& q2);

// Distance from point p to the box (0 if inside).
double pointBoxDistance(const Vec3& p, const Box& box);

// Distance from segment ab to the box (0 if they touch).
double segmentBoxDistance(const Vec3& a, const Vec3& b, const Box& box);

}  // namespace puma
