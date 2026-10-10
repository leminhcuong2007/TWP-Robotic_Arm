// Python bridge: exposes the C++ core as the `puma_core` module.
// Arrays are converted to and from NumPy here; the math stays in the core.
#include "puma/dh.hpp"
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "puma/collision/link_model.hpp"
#include "puma/ik_analytic.hpp"
#include "puma/ik_numeric.hpp"
#include "puma/jacobian.hpp"
#include "puma/kinematics.hpp"
#include "puma/trajectory.hpp"
#include "puma/types.hpp"

namespace py = pybind11;

namespace {

puma::JointVector toJoint(const py::array_t<double>& a) {
    if (a.ndim() != 1 || a.shape(0) != 6)
        throw std::invalid_argument("joint vector must have shape (6,)");
    auto v = a.unchecked<1>();
    puma::JointVector q;
    for (int i = 0; i < 6; ++i) q(i) = v(i);
    return q;
}

puma::Transform toTransform(const py::array_t<double>& a) {
    if (a.ndim() != 2 || a.shape(0) != 4 || a.shape(1) != 4)
        throw std::invalid_argument("transform must have shape (4, 4)");
    auto m = a.unchecked<2>();
    puma::Transform T;
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) T(r, c) = m(r, c);
    return T;
}

py::array_t<double> fromJoint(const puma::JointVector& q) {
    py::array_t<double> out({6});
    auto v = out.mutable_unchecked<1>();
    for (int i = 0; i < 6; ++i) v(i) = q(i);
    return out;
}

py::array_t<double> fromTransform(const puma::Transform& T) {
    py::array_t<double> out({4, 4});
    auto m = out.mutable_unchecked<2>();
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) m(r, c) = T(r, c);
    return out;
}

py::array_t<double> fromJointList(const std::vector<puma::JointVector>& qs) {
    py::array_t<double> out({static_cast<py::ssize_t>(qs.size()), py::ssize_t(6)});
    auto m = out.mutable_unchecked<2>();
    for (py::ssize_t i = 0; i < static_cast<py::ssize_t>(qs.size()); ++i)
        for (int j = 0; j < 6; ++j) m(i, j) = qs[i](j);
    return out;
}

py::dict fromTrajectory(const puma::TrajectoryResult& r) {
    py::dict d;
    d["ok"] = r.ok;
    d["reason"] = std::string(r.reason);
    d["fail_step"] = r.fail_step;
    d["branch_switches"] = r.branch_switches;
    d["q"] = fromJointList(r.q);
    return d;
}

}  // namespace

PYBIND11_MODULE(puma_core, m) {
    m.doc() = "PUMA 560 kinematics core (standard DH), C++ with Python bindings";

    m.def("forward", [](const py::array_t<double>& q) {
        return fromTransform(puma::forward(toJoint(q)));
    }, py::arg("q"), "End-effector 4x4 transform for joint vector q (rad).");

    m.def("forward_all_frames", [](const py::array_t<double>& q) {
        const auto frames = puma::forwardAllFrames(toJoint(q));
        py::array_t<double> out({static_cast<py::ssize_t>(7), py::ssize_t(4), py::ssize_t(4)});
        auto t = out.mutable_unchecked<3>();
        for (py::ssize_t f = 0; f < 7; ++f)
            for (int r = 0; r < 4; ++r)
                for (int c = 0; c < 4; ++c) t(f, r, c) = frames[f](r, c);
        return out;
    }, py::arg("q"), "Base frame plus 6 link frames, shape (7, 4, 4).");

    m.def("jacobian", [](const py::array_t<double>& q) {
        const puma::Jacobian J = puma::geometricJacobian(toJoint(q));
        py::array_t<double> out({6, 6});
        auto m2 = out.mutable_unchecked<2>();
        for (int r = 0; r < 6; ++r)
            for (int c = 0; c < 6; ++c) m2(r, c) = J(r, c);
        return out;
    }, py::arg("q"), "6x6 geometric Jacobian (rows: linear, angular).");

    m.def("ik_numeric", [](const py::array_t<double>& target,
                           const py::array_t<double>& seed) -> py::object {
        const auto sol = puma::solveNumericIK(toTransform(target), toJoint(seed));
        if (!sol) return py::none();
        return fromJoint(*sol);
    }, py::arg("target"), py::arg("seed"),
    "Damped least-squares IK. Returns joint array, or None if not converged.");

    m.def("ik_analytic", [](const py::array_t<double>& target) {
        const auto sols = puma::solveAnalyticIK(toTransform(target));
        return fromJointList(sols);
    }, py::arg("target"),
    "All analytic IK solutions within joint limits, shape (n, 6). May be empty.");

    m.def("quintic_joint_path", [](const py::array_t<double>& q0,
                                   const py::array_t<double>& q1,
                                   std::size_t steps) {
        return fromTrajectory(puma::quinticJointPath(toJoint(q0), toJoint(q1), steps));
    }, py::arg("q0"), py::arg("q1"), py::arg("steps") = 101,
    "Joint-space move with quintic time scaling. Returns dict: ok, reason, fail_step, q.");

    m.def("cartesian_line", [](const py::array_t<double>& q0,
                               const py::array_t<double>& target,
                               std::size_t steps,
                               double max_joint_step) {
        puma::CartesianOptions opts;
        opts.steps = steps;
        opts.max_joint_step = max_joint_step;
        return fromTrajectory(puma::cartesianLine(toJoint(q0), toTransform(target), opts));
    }, py::arg("q0"), py::arg("target"), py::arg("steps") = 200,
    py::arg("max_joint_step") = 0.2,
    "Straight Cartesian line to target, solved with analytic IK. Returns dict.");

    m.def("joint_limits", [] {
        py::array_t<double> out({6, 2});
        auto l = out.mutable_unchecked<2>();
        for (int i = 0; i < 6; ++i) {
            l(i, 0) = puma::PUMA560_DH[i].qmin;
            l(i, 1) = puma::PUMA560_DH[i].qmax;
        }
        return out;
    }, "Joint limits in radians, shape (6, 2): [min, max] per joint.");

    m.def("link_capsules", [](const py::array_t<double>& q) {
        const auto caps = puma::linkCapsules(toJoint(q));
        py::array_t<double> out({6, 2, 3});  // per link: endpoint a, endpoint b
        auto o = out.mutable_unchecked<3>();
        for (py::ssize_t i = 0; i < 6; ++i)
            for (int k = 0; k < 3; ++k) {
                o(i, 0, k) = caps[i].a(k);
                o(i, 1, k) = caps[i].b(k);
            }
        return out;
    }, py::arg("q"), "Capsule endpoints per link, shape (6, 2, 3).");
}
