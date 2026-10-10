#include "puma/planning/smoothing.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <random>
#include <utility>

namespace puma {
namespace {

// True if the straight joint-space segment a->b is collision-free at the given spacing.
bool segmentFree(const JointVector& a, const JointVector& b, double edge_step,
                 const CollisionChecker& c) {
    const double d = (a - b).cwiseAbs().maxCoeff();
    const int n = std::max(1, static_cast<int>(std::ceil(d / edge_step)));
    for (int k = 0; k <= n; ++k) {
        const JointVector q = a + (b - a) * (static_cast<double>(k) / n);
        if (c.collidingLink(q) >= 0) return false;
    }
    return true;
}

std::vector<JointVector> densify(const std::vector<JointVector>& p, double edge_step) {
    std::vector<JointVector> out;
    for (std::size_t i = 0; i + 1 < p.size(); ++i) {
        const double d = (p[i + 1] - p[i]).cwiseAbs().maxCoeff();
        const int n = std::max(1, static_cast<int>(std::ceil(d / edge_step)));
        for (int k = 0; k < n; ++k)
            out.emplace_back(p[i] + (p[i + 1] - p[i]) * (static_cast<double>(k) / n));
    }
    out.push_back(p.back());
    return out;
}

}  // namespace

double pathLength(const std::vector<JointVector>& path) {
    double len = 0.0;
    for (std::size_t i = 1; i < path.size(); ++i) len += (path[i] - path[i - 1]).norm();
    return len;
}

std::vector<JointVector> shortcutPath(const std::vector<JointVector>& path,
                                      const CollisionChecker& checker,
                                      const SmoothOptions& opts) {
    if (path.size() < 3) return path;

    for (const JointVector& q : path) {
        if (checker.collidingLink(q) >= 0) return path;
    }

    std::vector<JointVector> cur = path;
    std::mt19937 rng(opts.seed);

    for (std::size_t a = 0; a < opts.attempts && cur.size() >= 3; ++a) {
        std::uniform_int_distribution<std::size_t> pick(0, cur.size() - 1);
        std::size_t i = pick(rng), j = pick(rng);
        if (i > j) std::swap(i, j);
        if (j - i < 2) continue;

        if (segmentFree(cur[i], cur[j], opts.edge_step, checker)) {
            std::vector<JointVector> next(cur.begin(), cur.begin() + static_cast<std::ptrdiff_t>(i + 1));
            next.insert(next.end(), cur.begin() + static_cast<std::ptrdiff_t>(j), cur.end());
            cur.swap(next);
        }
    }
    return cur;
}

std::vector<JointVector> smoothPath(const std::vector<JointVector>& path,
                                    const CollisionChecker& checker,
                                    const SmoothOptions& opts) {
    const std::vector<JointVector> verts = shortcutPath(path, checker, opts);
    if (verts.size() < 2) return path;
    return densify(verts, opts.edge_step);
}

}  // namespace puma
