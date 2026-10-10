#include "puma/collision/convex_shape.hpp"

#include <Eigen/Geometry>  // Vector3d::cross()

#include <cstddef>
#include <utility>

namespace puma {

ConvexShape ConvexShape::makeSphere(const Vec3& center, double radius) {
    ConvexShape s;
    s.kind_ = Kind::Sphere;
    s.p0_ = center;
    s.r_ = radius;
    return s;
}

ConvexShape ConvexShape::makeCapsule(const Vec3& a, const Vec3& b, double radius) {
    ConvexShape s;
    s.kind_ = Kind::Capsule;
    s.p0_ = a;
    s.p1_ = b;
    s.r_ = radius;
    return s;
}

ConvexShape ConvexShape::makeBox(const Box& box) {
    ConvexShape s;
    s.kind_ = Kind::Box;
    s.box_ = box;
    return s;
}

ConvexShape ConvexShape::makeHull(std::vector<Vec3> vertices) {
    ConvexShape s;
    s.kind_ = Kind::Hull;
    s.pts_ = std::move(vertices);
    return s;
}

Vec3 ConvexShape::support(const Vec3& dir) const {
    Vec3 unit = Vec3::Zero();
    const double n = dir.norm();
    if (n > 0.0) unit = dir / n;

    switch (kind_) {
        case Kind::Sphere:
            return p0_ + r_ * unit;
        case Kind::Capsule: {
            const Vec3 end = (p0_.dot(dir) >= p1_.dot(dir)) ? p0_ : p1_;
            return end + r_ * unit;
        }
        case Kind::Box: {
            Vec3 p = box_.center;
            for (int i = 0; i < 3; ++i) {
                const Vec3 u = box_.axes.col(i);
                const double sign = (dir.dot(u) >= 0.0) ? 1.0 : -1.0;
                p += sign * box_.half_extents(i) * u;
            }
            return p;
        }
        case Kind::Hull: {
            if (pts_.empty()) return Vec3::Zero();
            std::size_t best = 0;
            double best_dot = pts_[0].dot(dir);
            for (std::size_t i = 1; i < pts_.size(); ++i) {
                const double d = pts_[i].dot(dir);
                if (d > best_dot) {
                    best_dot = d;
                    best = i;
                }
            }
            return pts_[best];
        }
    }
    return Vec3::Zero();
}

namespace {

constexpr double kEps2 = 1e-24;   // squared length treated as zero
constexpr int kMaxIterations = 64;

Vec3 minkowskiSupport(const ConvexShape& a, const ConvexShape& b, const Vec3& dir) {
    return a.support(dir) - b.support(-dir);
}

// GJK simplex handling. s[0] is the newest point. Each helper returns true when
// the origin is enclosed by the simplex, otherwise it updates s and the search direction d.

bool handleLine(std::vector<Vec3>& s, Vec3& d) {
    const Vec3 A = s[0];
    const Vec3 B = s[1];
    const Vec3 AB = B - A;
    const Vec3 AO = -A;
    if (AB.dot(AO) > 0.0) {
        d = AB.cross(AO).cross(AB);
        if (d.squaredNorm() > kEps2) return false;
        // Origin lies on the line through A and B. Between A and B means contact.
        const double t = AO.dot(AB) / AB.squaredNorm();
        if (t >= 0.0 && t <= 1.0) return true;
        s = {A};
        d = AO;
        return false;
    }
    s = {A};
    d = AO;
    return false;
}

bool handleTriangle(std::vector<Vec3>& s, Vec3& d) {
    const Vec3 A = s[0];
    const Vec3 B = s[1];
    const Vec3 C = s[2];
    const Vec3 AB = B - A;
    const Vec3 AC = C - A;
    const Vec3 AO = -A;
    const Vec3 ABC = AB.cross(AC);

    if (ABC.cross(AC).dot(AO) > 0.0) {  // origin is beyond edge AC
        if (AC.dot(AO) > 0.0) {
            s = {A, C};
            d = AC.cross(AO).cross(AC);
            return false;
        }
        s = {A, B};
        return handleLine(s, d);
    }
    if (AB.cross(ABC).dot(AO) > 0.0) {  // origin is beyond edge AB
        s = {A, B};
        return handleLine(s, d);
    }
    if (ABC.dot(AO) > 0.0) {
        d = ABC;
    } else {
        s = {A, C, B};
        d = -ABC;
    }
    return false;
}

bool handleTetra(std::vector<Vec3>& s, Vec3& d) {
    const Vec3 A = s[0];
    const Vec3 B = s[1];
    const Vec3 C = s[2];
    const Vec3 D = s[3];
    const Vec3 AO = -A;
    const Vec3 AB = B - A;
    const Vec3 AC = C - A;
    const Vec3 AD = D - A;

    // Each face normal points away from the vertex opposite that face.
    Vec3 nABC = AB.cross(AC);
    if (nABC.dot(AD) > 0.0) nABC = -nABC;
    Vec3 nACD = AC.cross(AD);
    if (nACD.dot(AB) > 0.0) nACD = -nACD;
    Vec3 nADB = AD.cross(AB);
    if (nADB.dot(AC) > 0.0) nADB = -nADB;

    if (nABC.dot(AO) > 0.0) {
        s = {A, B, C};
        return handleTriangle(s, d);
    }
    if (nACD.dot(AO) > 0.0) {
        s = {A, C, D};
        return handleTriangle(s, d);
    }
    if (nADB.dot(AO) > 0.0) {
        s = {A, D, B};
        return handleTriangle(s, d);
    }
    return true;  // origin is inside the tetrahedron
}

}  // namespace

bool convexIntersect(const ConvexShape& a, const ConvexShape& b) {
    Vec3 d = Vec3::UnitX();
    std::vector<Vec3> s;
    s.push_back(minkowskiSupport(a, b, d));
    d = -s[0];

    for (int it = 0; it < kMaxIterations; ++it) {
        if (d.squaredNorm() <= kEps2) return true;  // origin lies on the simplex
        const Vec3 p = minkowskiSupport(a, b, d);
        if (p.dot(d) < 0.0) return false;           // a separating direction exists
        s.insert(s.begin(), p);

        bool enclosed = false;
        if (s.size() == 2) {
            enclosed = handleLine(s, d);
        } else if (s.size() == 3) {
            enclosed = handleTriangle(s, d);
        } else {
            enclosed = handleTetra(s, d);
        }
        if (enclosed) return true;
    }
    return true;  // unresolved search: report contact, the safe answer
}

}  // namespace puma
