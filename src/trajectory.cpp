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

}  // namespace

TrajectoryResult quinticJointPath(const JointVector& q0, const JointVector& q1,
                                  std::size_t steps, const CollisionChecker& checker) {
    TrajectoryResult r;
    if (steps < 2) {
        r.reason = "need at least 2 steps";
        return r;
    }

    r.q.reserve(steps);
    for (std::size_t i = 0; i < steps; ++i) {
        const JointVector q = q0 + (q1 - q0) * quinticS(fraction(i, steps));
        if (checker.inCollision(q)) {
            r.fail_step = i;
            r.reason = "collision";
            r.q.clear();
            return r;
        }
        r.q.push_back(q);
    }
    r.ok = true;
    return r;
}

TrajectoryResult cartesianLine(const JointVector& q0, const Transform& target,
                               const CartesianOptions& opts,
                               const CollisionChecker& checker) {
    TrajectoryResult r;
    if (opts.steps < 2) {
        r.reason = "need at least 2 steps";
        return r;
    }
    if (checker.inCollision(q0)) {
        r.fail_step = 0;
        r.reason = "start in collision";
        return r;
    }

    // Position: linear. Orientation: one rotation about a fixed axis, from R0 to R1.
    const Transform T0 = forward(q0);
    const Eigen::Vector3d p0 = T0.block<3, 1>(0, 3);
    const Eigen::Vector3d p1 = target.block<3, 1>(0, 3);
    const Eigen::Matrix3d R0 = T0.block<3, 3>(0, 0);
    const Eigen::AngleAxisd dR(R0.transpose() * target.block<3, 3>(0, 0));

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
        if (cands.empty()) {
            r.fail_step = i;
            r.reason = "unreachable";
            r.q.clear();
            r.branch_switches = 0;
            return r;
        }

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

        if (best_d > opts.max_joint_step) {
            r.fail_step = i;
            r.reason = "branch jump";
            r.q.clear();
            r.branch_switches = 0;
            return r;
        }
        if (checker.inCollision(best->q)) {
            r.fail_step = i;
            r.reason = "collision";
            r.q.clear();
            r.branch_switches = 0;
            return r;
        }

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
