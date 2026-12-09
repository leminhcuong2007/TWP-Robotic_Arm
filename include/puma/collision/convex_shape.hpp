#pragma once

#include <vector>
#include <cstdint>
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

    // Convex hull of a union of convex shapes. Its support is the maximum of the
    // parts' supports, so GJK works on the hull without building it explicitly.
    static ConvexShape makeUnion(std::vector<ConvexShape> parts);

    // Point of the shape farthest along dir. dir need not be normalized.
    Vec3 support(const Vec3& dir) const;

private:
    enum class Kind : std::uint8_t { Sphere, Capsule, Box, Hull, Union };

    Kind kind_ = Kind::Hull;
    Vec3 p0_ = Vec3::Zero();   // sphere center, or capsule endpoint a
    Vec3 p1_ = Vec3::Zero();   // capsule endpoint b
    double r_ = 0.0;           // sphere or capsule radius
    Box box_;                  // oriented box
    std::vector<Vec3> pts_;    // hull vertices
    std::vector<ConvexShape> parts_;  // union members
};

// True if the two convex shapes overlap or touch.
bool convexIntersect(const ConvexShape& a, const ConvexShape& b);

// Smallest separation between two convex shapes (m). Zero if they overlap or touch.
double convexDistance(const ConvexShape& a, const ConvexShape& b);

}  // namespace puma
