#pragma once

#include <vector>

#include "puma/collision/geometry.hpp"

namespace puma {

// A convex shape for collision tests. Each shape exposes a support function:
// the point of the shape farthest in a given direction. GJK needs nothing else.
class ConvexShape {
public:
    static ConvexShape makeSphere(const Vec3& center, double radius);
    static ConvexShape makeCapsule(const Vec3& a, const Vec3& b, double radius);
    static ConvexShape makeBox(const Box& box);
    static ConvexShape makeHull(std::vector<Vec3> vertices);

    // Point of the shape farthest along dir. dir need not be normalized.
    Vec3 support(const Vec3& dir) const;

private:
    enum class Kind { Sphere, Capsule, Box, Hull };

    Kind kind_ = Kind::Hull;
    Vec3 p0_ = Vec3::Zero();   // sphere center, or capsule endpoint a
    Vec3 p1_ = Vec3::Zero();   // capsule endpoint b
    double r_ = 0.0;           // sphere or capsule radius
    Box box_;                  // oriented box
    std::vector<Vec3> pts_;    // hull vertices
};

// True if the two convex shapes overlap or touch. Boolean only, no distance.
bool convexIntersect(const ConvexShape& a, const ConvexShape& b);

}  // namespace puma
