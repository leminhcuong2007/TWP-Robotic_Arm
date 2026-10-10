#include "puma/trajectory.hpp"

#include <cmath>

#include <Eigen/Geometry>  // AngleAxis for the orientation interpolation

#include "puma/ik_analytic.hpp"
#include "puma/kinematics.hpp"

namespace puma {
namespace {

double maxAbsDiff(const JointVector& a, const JointVector& b) {
    return (a - b).cwiseAbs().maxCoeff();
}

// Quintic time scaling: 0 at tau=0, 1 at tau=1, zero slope and curvature at both ends.
double quinticS(double tau) {
    return tau * tau * tau * (10.0 - 15.0 * tau + 6.0 * tau * tau);
}

double fraction(std::size_t i, std::size_t steps) {
    return static_cast<double>(i) / static_cast<double>(steps - 1);
}

// Marks a result as failed at sample i and clears the path.
TrajectoryResult failAt(std::size_t i, const char* reason, int link = -1) {
    TrajectoryResult r;
    r.fail_step = i;
    r.reason = reason;
    r.collided_link = link;
    return r;
}

}  // namespace

TrajectoryResult quinticJointPath(const JointVector& q0, const JointVector& q1,
                                  std::size_t steps, const CollisionChecker& checker) {
    if (steps < 2) return failAt(0, "need at least 2 steps");

    TrajectoryResult r;
    r.q.reserve(steps);
    for (std::size_t i = 0; i < steps; ++i) {
        const JointVector q = q0 + (q1 - q0) * quinticS(fraction(i, steps));
        const int link = checker.collidingLink(q);
        if (link >= 0) return failAt(i, "collision", link);
        r.q.push_back(q);
    }
    r.ok = true;
    return r;
}

TrajectoryResult cartesianLine(const JointVector& q0, const Transform& target,
                               const CartesianOptions& opts,
                               const CollisionChecker& checker) {
    if (opts.steps < 2) return failAt(0, "need at least 2 steps");

    // The start sample is checked too, so a failure at step 0 means the start is blocked.
    const int start_link = checker.collidingLink(q0);
    if (start_link >= 0) return failAt(0, "start in collision", start_link);

    // Position: linear. Orientation: one rotation about a fixed axis, from R0 to R1.
    const Transform T0 = forward(q0);
    const Eigen::Vector3d p0 = T0.block<3, 1>(0, 3);
    const Eigen::Vector3d p1 = target.block<3, 1>(0, 3);
    const Eigen::Matrix3d R0 = T0.block<3, 3>(0, 0);
    const Eigen::AngleAxisd dR(R0.transpose() * target.block<3, 3>(0, 0));

    TrajectoryResult r;
    r.q.push_back(q0);
    JointVector prev = q0;
    int prev_branch = -1;  // -1 until the first IK sample sets the baseline

    for (std::size_t i = 1; i < opts.steps; ++i) {
        const double s = fraction(i, opts.steps);

        Transform Ti = Transform::Identity();
        Ti.block<3, 1>(0, 3) = p0 + s * (p1 - p0);
        Ti.block<3, 3>(0, 0) =
            R0 * Eigen::AngleAxisd(s * dR.angle(), dR.axis()).toRotationMatrix();

        const std::vector<AnalyticSolution> cands = solveAnalyticIKLabeled(Ti);
        if (cands.empty()) return failAt(i, "unreachable");

        // Pick the solution closest to the previous sample, so joints never flip.
        const AnalyticSolution* best = &cands[0];
        double best_d = maxAbsDiff(cands[0].q, prev);
        for (const AnalyticSolution& c : cands) {
            const double d = maxAbsDiff(c.q, prev);
            if (d < best_d) {
                best_d = d;
                best = &c;
            }
        }

        if (best_d > opts.max_joint_step) return failAt(i, "branch jump");

        const int link = checker.collidingLink(best->q);
        if (link >= 0) return failAt(i, "collision", link);

        // Count an exact branch switch: the chosen solution's label changed.
        if (prev_branch >= 0 && best->branch != prev_branch) ++r.branch_switches;
        prev_branch = best->branch;

        r.q.push_back(best->q);
        prev = best->q;
    }

    r.ok = true;
    return r;
}

}  // namespace puma
