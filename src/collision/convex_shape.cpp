#include "puma/collision/convex_shape.hpp"

#include <cmath>
#include <cstddef>
#include <utility>

#include <Eigen/Dense>  // LU solve for the distance query, Vector3d::cross()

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

ConvexShape ConvexShape::makeUnion(std::vector<ConvexShape> parts) {
    ConvexShape s;
    s.kind_ = Kind::Union;
    s.parts_ = std::move(parts);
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
        case Kind::Union: {
            if (parts_.empty()) return Vec3::Zero();
            Vec3 best = parts_[0].support(dir);
            double best_dot = best.dot(dir);
            for (std::size_t i = 1; i < parts_.size(); ++i) {
                const Vec3 p = parts_[i].support(dir);
                const double d = p.dot(dir);
                if (d > best_dot) {
                    best_dot = d;
                    best = p;
                }
            }
            return best;
        }
    }
    return Vec3::Zero();
}

namespace {

constexpr double kEps2 = 1e-24;          // squared length treated as zero
constexpr int kMaxIterations = 64;       // overlap test
constexpr int kMaxDistIterations = 128;  // distance test
constexpr double kDistTol = 1e-12;       // convergence tolerance on squared distance

Vec3 minkowskiSupport(const ConvexShape& a, const ConvexShape& b, const Vec3& dir) {
    return a.support(dir) - b.support(-dir);
}

// GJK simplex handling for the overlap test. s[0] is the newest point.
// Each helper returns true when the origin is enclosed, otherwise it updates s and d.

bool handleLine(std::vector<Vec3>& s, Vec3& d) {
    const Vec3 A = s[0];
    const Vec3 B = s[1];
    const Vec3 AB = B - A;
    const Vec3 AO = -A;
    if (AB.dot(AO) > 0.0) {
        d = AB.cross(AO).cross(AB);
        if (d.squaredNorm() > kEps2) return false;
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

// Closest point to the origin on the affine hull of one subset of simplex points,
// accepted only if its barycentric weights are all non-negative (it lies in the subset).
struct SubsetClosest {
    bool valid = false;
    Vec3 point = Vec3::Zero();
    unsigned mask = 0;
};

SubsetClosest closestOnSubset(const std::vector<Vec3>& s, unsigned mask) {
    SubsetClosest out;
    std::vector<std::size_t> idx;
    for (std::size_t i = 0; i < s.size(); ++i) {
        if (mask & (1u << static_cast<unsigned>(i))) idx.push_back(i);
    }
    const Eigen::Index k = static_cast<Eigen::Index>(idx.size());
    const Eigen::Index n = k + 1;

    // KKT system for: minimize |sum lambda_i p_i|^2 subject to sum lambda_i = 1.
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(n, n);
    for (Eigen::Index r = 0; r < k; ++r) {
        for (Eigen::Index c = 0; c < k; ++c) {
            A(r, c) = s[idx[static_cast<std::size_t>(r)]].dot(s[idx[static_cast<std::size_t>(c)]]);
        }
        A(r, k) = 1.0;
        A(k, r) = 1.0;
    }
    Eigen::VectorXd rhs = Eigen::VectorXd::Zero(n);
    rhs(k) = 1.0;

    Eigen::FullPivLU<Eigen::MatrixXd> lu(A);
    if (lu.rank() < n) return out;  // affinely dependent: a smaller subset covers it

    const Eigen::VectorXd sol = lu.solve(rhs);
    for (Eigen::Index i = 0; i < k; ++i) {
        if (sol(i) < -1e-12) return out;  // closest point lies outside this face
    }
    Vec3 p = Vec3::Zero();
    for (Eigen::Index i = 0; i < k; ++i) {
        p += sol(i) * s[idx[static_cast<std::size_t>(i)]];
    }
    out.valid = true;
    out.point = p;
    out.mask = mask;
    return out;
}

}  // namespace

bool convexIntersect(const ConvexShape& a, const ConvexShape& b) {
    Vec3 d = Vec3::UnitX();
    std::vector<Vec3> s;
    s.push_back(minkowskiSupport(a, b, d));
    d = -s[0];

    for (int it = 0; it < kMaxIterations; ++it) {
        if (d.squaredNorm() <= kEps2) return true;
        const Vec3 p = minkowskiSupport(a, b, d);
        if (p.dot(d) < 0.0) return false;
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

double convexDistance(const ConvexShape& a, const ConvexShape& b) {
    // GJK on the Minkowski difference, tracking the point v of the simplex closest to the origin.
    // Each step adds a support point and keeps the smallest subset that still holds the closest point.
    std::vector<Vec3> s{minkowskiSupport(a, b, Vec3::UnitX())};
    Vec3 v = s[0];

    for (int it = 0; it < kMaxDistIterations; ++it) {
        const double vv = v.squaredNorm();
        if (vv <= kEps2) return 0.0;  // origin lies in the difference: overlap

        const Vec3 w = minkowskiSupport(a, b, -v);
        // w minimizes v.x over the set, so every point of the set has v.x >= v.w.
        // If v.w is already close to |v|^2, the distance is |v| and no step can improve it.
        if (vv - v.dot(w) <= kDistTol * (1.0 + vv)) return std::sqrt(vv);

        s.push_back(w);
        const unsigned full = (1u << static_cast<unsigned>(s.size())) - 1u;
        SubsetClosest best;
        for (unsigned m = 1; m <= full; ++m) {
            const SubsetClosest c = closestOnSubset(s, m);
            if (c.valid && (!best.valid || c.point.squaredNorm() < best.point.squaredNorm())) {
                best = c;
            }
        }
        if (!best.valid) return std::sqrt(vv);

        std::vector<Vec3> next;
        for (std::size_t i = 0; i < s.size(); ++i) {
            if (best.mask & (1u << static_cast<unsigned>(i))) next.push_back(s[i]);
        }
        s.swap(next);
        v = best.point;
    }
    return std::sqrt(v.squaredNorm());
}

}  // namespace puma
