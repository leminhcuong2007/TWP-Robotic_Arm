#include "puma/planning/rrt_connect.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <random>

#include "puma/dh.hpp"

namespace puma {
namespace {

struct Node {
    JointVector q;
    long parent;  // index in the same tree, -1 for the root
};
using Tree = std::vector<Node>;

double infNorm(const JointVector& a, const JointVector& b) {
    return (a - b).cwiseAbs().maxCoeff();
}

// True if the straight joint-space segment a->b is collision-free, sampled every edge_step.
// a is a tree node (already free); b is checked.
bool edgeFree(const JointVector& a, const JointVector& b, double edge_step,
              const CollisionChecker& c) {
    const int n = std::max(1, static_cast<int>(std::ceil(infNorm(a, b) / edge_step)));
    for (int k = 1; k <= n; ++k) {
        const JointVector q = a + (b - a) * (static_cast<double>(k) / n);
        if (c.collidingLink(q) >= 0) return false;
    }
    return true;
}

std::size_t nearest(const Tree& t, const JointVector& q) {
    std::size_t best = 0;
    double bd = infNorm(t[0].q, q);
    for (std::size_t i = 1; i < t.size(); ++i) {
        const double d = infNorm(t[i].q, q);
        if (d < bd) {
            bd = d;
            best = i;
        }
    }
    return best;
}

JointVector steer(const JointVector& from, const JointVector& to, double step) {
    const double d = infNorm(from, to);
    return d <= step ? to : from + (to - from) * (step / d);
}

// Grows t one step toward q. Returns the new node index, or -1 if the step is blocked.
long extend(Tree& t, const JointVector& q, const PlanOptions& o, const CollisionChecker& c) {
    const std::size_t i = nearest(t, q);
    const JointVector qn = steer(t[i].q, q, o.step);
    if (!edgeFree(t[i].q, qn, o.edge_step, c)) return -1;
    t.emplace_back(Node{qn, static_cast<long>(i)});
    return static_cast<long>(t.size()) - 1;
}

// Repeats extend toward q until the tree reaches q, or a step is blocked.
long connect(Tree& t, const JointVector& q, const PlanOptions& o, const CollisionChecker& c) {
    for (std::size_t k = 0; k < o.max_iterations; ++k) {
        const long j = extend(t, q, o, c);
        if (j < 0) return -1;
        if (infNorm(t[j].q, q) < 1e-12) return j;
    }
    return -1;
}

// Node, then its ancestors, ending at the root.
std::vector<JointVector> branchToRoot(const Tree& t, long idx) {
    std::vector<JointVector> out;
    for (; idx >= 0; idx = t[idx].parent) out.push_back(t[idx].q);
    return out;
}

// Inserts intermediate samples so consecutive samples are at most edge_step apart.
std::vector<JointVector> densify(const std::vector<JointVector>& p, double edge_step) {
    std::vector<JointVector> out;
    for (std::size_t i = 0; i + 1 < p.size(); ++i) {
        const int n = std::max(1, static_cast<int>(std::ceil(infNorm(p[i], p[i + 1]) / edge_step)));
        for (int k = 0; k < n; ++k)
            out.emplace_back(p[i] + (p[i + 1] - p[i]) * (static_cast<double>(k) / n));
    }
    out.push_back(p.back());
    return out;
}

}  // namespace

PlanResult planRRTConnect(const JointVector& start, const JointVector& goal,
                          const CollisionChecker& checker, const PlanOptions& opts) {
    PlanResult r;
    if (checker.collidingLink(start) >= 0) {
        r.reason = "start in collision";
        return r;
    }
    if (checker.collidingLink(goal) >= 0) {
        r.reason = "goal in collision";
        return r;
    }
    if (edgeFree(start, goal, opts.edge_step, checker)) {
        r.ok = true;
        r.path = densify({start, goal}, opts.edge_step);
        return r;
    }

    Tree ta{{start, -1}};  // tree grown from start
    Tree tb{{goal, -1}};   // tree grown from goal
    bool a_is_start = true;

    std::mt19937 rng(opts.seed);
    std::array<std::uniform_real_distribution<double>, 6> dist;
    for (int i = 0; i < 6; ++i)
        dist[i] = std::uniform_real_distribution<double>(PUMA560_DH[i].qmin, PUMA560_DH[i].qmax);

    for (std::size_t it = 0; it < opts.max_iterations; ++it) {
        r.iterations = it + 1;

        JointVector qr;
        for (int i = 0; i < 6; ++i) qr(i) = dist[i](rng);

        Tree& A = a_is_start ? ta : tb;
        Tree& B = a_is_start ? tb : ta;

        const long na = extend(A, qr, opts, checker);
        if (na >= 0) {
            const long nb = connect(B, A[na].q, opts, checker);
            if (nb >= 0) {
                // Both trees meet at the same configuration. Join start -> meet -> goal.
                const std::vector<JointVector> a_side = branchToRoot(A, na);
                const std::vector<JointVector> b_side = branchToRoot(B, nb);
                const std::vector<JointVector>& from_start = a_is_start ? a_side : b_side;
                const std::vector<JointVector>& from_goal = a_is_start ? b_side : a_side;

                std::vector<JointVector> path(from_start.rbegin(), from_start.rend());
                path.insert(path.end(), from_goal.begin() + 1, from_goal.end());

                r.ok = true;
                r.path = densify(path, opts.edge_step);
                return r;
            }
        }
        a_is_start = !a_is_start;  // alternate which tree is extended
    }

    r.reason = "iteration limit";
    return r;
}

}  // namespace puma
