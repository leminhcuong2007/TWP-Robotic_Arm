#include "puma/ik_analytic.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "puma/dh.hpp"
#include "puma/kinematics.hpp"

namespace puma {
namespace {

constexpr double kTwoPi = 2.0 * detail::kPi;
constexpr double kSingularTol = 1e-9;  // |sin(theta5)| below this is a wrist singularity
constexpr double kAcosSlack = 1e-9;    // accept |arg| up to 1 + slack, then clamp
constexpr double kMatchTol = 1e-6;     // FK check on every returned solution

double wrapPi(double a) {
    a = std::fmod(a + detail::kPi, kTwoPi);
    if (a < 0.0) a += kTwoPi;
    return a - detail::kPi;
}

// Joints 1-3 that place the wrist center at p. Follows roboticstoolbox
// Puma560.ik3 (Paul & Zhang). Returns false if this branch has no solution.
bool solveArm(const Eigen::Vector3d& p, bool left, bool elbow_up,
              std::array<double, 3>& th) {
    const double d1 = PUMA560_DH[0].d;  // 0.67183
    const double a2 = PUMA560_DH[1].a;  // 0.4318
    const double a3 = PUMA560_DH[2].a;  // 0.0203
    const double d3 = PUMA560_DH[2].d;  // 0.15005
    const double d4 = PUMA560_DH[3].d;  // 0.4318

    const double Px = p(0), Py = p(1), Pz = p(2) - d1;

    // Shoulder: the d3 offset requires the wrist to be at least |d3| from the base axis.
    const double r = std::hypot(Px, Py);
    if (r < 1e-12 || std::fabs(d3) > r) return false;
    const double phi = std::asin(d3 / r);
    const double base = std::atan2(Py, Px);
    const double t1 = left ? base + detail::kPi - phi : base + phi;

    // Elbow: n2 = +1 for elbow up, -1 for elbow down; the left shoulder flips it.
    const double n2 = (elbow_up ? 1.0 : -1.0) * (left ? -1.0 : 1.0);
    const double V = Px * std::cos(t1) + Py * std::sin(t1);
    const double rr = std::hypot(V, Pz);
    if (rr < 1e-12) return false;
    const double arg = (a2 * a2 - d4 * d4 - a3 * a3 + V * V + Pz * Pz) / (2.0 * a2 * rr);
    if (std::fabs(arg) > 1.0 + kAcosSlack) return false;
    const double psi = std::acos(std::clamp(arg, -1.0, 1.0));
    const double t2 = wrapPi(std::atan2(Pz, V) + n2 * psi);

    const double num = std::cos(t2) * V + std::sin(t2) * Pz - a2;
    const double den = std::cos(t2) * Pz - std::sin(t2) * V;
    const double t3 = wrapPi(std::atan2(a3, d4) - std::atan2(num, den));

    th = {wrapPi(t1), t2, t3};
    return true;
}

// Joints 4-6 from R36 = Rz(t4) * Ry(-t5) * Rz(t6).
// sigma = +1: wrist not flipped (t5 in [-pi, 0]); sigma = -1: flipped (t5 in [0, pi]).
bool wristAngles(const Eigen::Matrix3d& R36, int sigma,
                 double& t4, double& t5, double& t6) {
    const double sy_mag = std::hypot(R36(2, 0), R36(2, 1));

    if (sy_mag < kSingularTol) {
        // Wrist singularity (t5 = 0): only t4 + t6 is determined. Fix t4, solve t6.
        if (R36(2, 2) < 0.0) return false;  // t5 = +/-pi is outside joint 5's limits
        t4 = (sigma > 0) ? 0.0 : detail::kPi;
        t5 = 0.0;
        t6 = std::atan2(R36(1, 0), R36(0, 0)) - t4;
        return true;
    }

    const double sy = sigma * sy_mag;
    const double vartheta = std::atan2(sy, R36(2, 2));
    t4 = std::atan2(sigma * R36(1, 2), sigma * R36(0, 2));
    t5 = -vartheta;
    t6 = std::atan2(sigma * R36(2, 1), -sigma * R36(2, 0));
    return true;
}

using Candidates = std::array<std::vector<double>, 6>;

// All values angle + 2*pi*k that lie within [lo, hi].
void addCandidates(double angle, double lo, double hi, std::vector<double>& out) {
    // A limit such as 266 deg can be missed by ~1e-16 after wrapping, so allow a tiny slack.
    constexpr double kLimitSlack = 1e-9;
    const double base = wrapPi(angle);
    for (int k = -2; k <= 2; ++k) {
        const double v = base + k * kTwoPi;
        if (v >= lo - kLimitSlack && v <= hi + kLimitSlack) {
            out.push_back(std::clamp(v, lo, hi));
        }
    }
}

void expand(const Candidates& cand, int joint, JointVector& q,
            std::vector<JointVector>& out) {
    if (joint == 6) {
        out.push_back(q);
        return;
    }
    for (double v : cand[joint]) {
        q(joint) = v;
        expand(cand, joint + 1, q, out);
    }
}

bool matchesTarget(const JointVector& q, const Transform& target) {
    const Transform T = forward(q);
    const double pos = (T.block<3, 1>(0, 3) - target.block<3, 1>(0, 3)).norm();
    const Eigen::Matrix3d dR = T.block<3, 3>(0, 0).transpose() * target.block<3, 3>(0, 0);
    const double rot = (dR - Eigen::Matrix3d::Identity()).norm();
    return pos < kMatchTol && rot < kMatchTol;
}

bool sameJoints(const JointVector& a, const JointVector& b) {
    return (a - b).cwiseAbs().maxCoeff() < 1e-9;
}

}  // namespace

std::vector<AnalyticSolution> solveAnalyticIKLabeled(const Transform& target) {
    std::vector<AnalyticSolution> out;
    if (!target.allFinite()) return out;  // reject NaN/Inf targets

    // This model has d6 = 0 and no theta offsets, so the flange origin is the
    // wrist center. A model with a tool offset would subtract it here first.
    for (const DHLink& link : PUMA560_DH) {
        if (link.theta_offset != 0.0) return out;
    }

    const Eigen::Vector3d p = target.block<3, 1>(0, 3);
    const Eigen::Matrix3d R = target.block<3, 3>(0, 0);

    for (int shoulder = 0; shoulder < 2; ++shoulder) {
        for (int elbow = 0; elbow < 2; ++elbow) {
            std::array<double, 3> t{};
            if (!solveArm(p, shoulder == 1, elbow == 0, t)) continue;

            JointVector q3 = JointVector::Zero();
            q3(0) = t[0];
            q3(1) = t[1];
            q3(2) = t[2];
            const Eigen::Matrix3d R3 = forwardAllFrames(q3)[3].block<3, 3>(0, 0);
            const Eigen::Matrix3d R36 = R3.transpose() * R;

            for (int wrist = 0; wrist < 2; ++wrist) {
                const int sigma = (wrist == 0) ? 1 : -1;
                double t4 = 0.0, t5 = 0.0, t6 = 0.0;
                if (!wristAngles(R36, sigma, t4, t5, t6)) continue;

                const int branch = shoulder * 4 + elbow * 2 + wrist;
                const double all[6] = {t[0], t[1], t[2], t4, t5, t6};
                Candidates cand;
                for (int i = 0; i < 6; ++i) {
                    addCandidates(all[i], PUMA560_DH[i].qmin, PUMA560_DH[i].qmax, cand[i]);
                }

                std::vector<JointVector> raw;
                JointVector q = JointVector::Zero();
                expand(cand, 0, q, raw);

                for (const JointVector& s : raw) {
                    if (!matchesTarget(s, target)) continue;
                    const bool dup = std::any_of(out.begin(), out.end(),
                        [&](const AnalyticSolution& o) { return sameJoints(o.q, s); });
                    if (!dup) out.emplace_back(AnalyticSolution{s, branch});
                }
            }
        }
    }
    return out;
}

std::vector<JointVector> solveAnalyticIK(const Transform& target) {
    std::vector<JointVector> qs;
    for (const AnalyticSolution& s : solveAnalyticIKLabeled(target)) qs.push_back(s.q);
    return qs;
}

}  // namespace puma
