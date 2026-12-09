// Python bridge: exposes the C++ core as the `puma_core` module.
// Arrays are converted to and from NumPy here; the math stays in the core.

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cstdint>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include "puma/collision/capsule_checker.hpp"
#include "puma/collision/compound_obstacle.hpp"
#include "puma/collision/convex_shape.hpp"
#include "puma/collision/link_model.hpp"
#include "puma/dh.hpp"
#include "puma/ik_analytic.hpp"
#include "puma/ik_numeric.hpp"
#include "puma/jacobian.hpp"
#include "puma/kinematics.hpp"
#include "puma/planning/retime.hpp"
#include "puma/planning/rrt_connect.hpp"
#include "puma/planning/smoothing.hpp"
#include "puma/trajectory.hpp"
#include "puma/types.hpp"
#include "shape_io.hpp"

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

std::vector<puma::Obstacle> toObstacles(const py::array_t<double>& spheres,
                                        const py::array_t<double>& boxes) {
    if (spheres.ndim() != 2 || spheres.shape(1) != 4)
        throw std::invalid_argument("spheres must have shape (n, 4)");
    if (boxes.ndim() != 2 || boxes.shape(1) != 15)
        throw std::invalid_argument("boxes must have shape (m, 15)");

    std::vector<puma::Obstacle> obs;
    auto s = spheres.unchecked<2>();
    for (py::ssize_t i = 0; i < s.shape(0); ++i) {
        puma::Sphere sp;
        sp.center = puma::Vec3(s(i, 0), s(i, 1), s(i, 2));
        sp.radius = s(i, 3);
        obs.push_back(sp);
    }
    auto b = boxes.unchecked<2>();
    for (py::ssize_t i = 0; i < b.shape(0); ++i) {
        puma::Box bx;
        bx.center = puma::Vec3(b(i, 0), b(i, 1), b(i, 2));
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) bx.axes(r, c) = b(i, 3 + 3 * r + c);
        bx.half_extents = puma::Vec3(b(i, 12), b(i, 13), b(i, 14));
        obs.push_back(bx);
    }
    return obs;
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

// (n, 6) array to a vector of joint vectors.
std::vector<puma::JointVector> toPath(const py::array_t<double>& a) {
    if (a.ndim() != 2 || a.shape(1) != 6)
        throw std::invalid_argument("path must have shape (n, 6)");
    auto m = a.unchecked<2>();
    std::vector<puma::JointVector> p;
    for (py::ssize_t i = 0; i < m.shape(0); ++i) {
        puma::JointVector q;
        for (int j = 0; j < 6; ++j) q(j) = m(i, j);
        p.push_back(q);
    }
    return p;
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
        return fromJointList(puma::solveAnalyticIK(toTransform(target)));
    }, py::arg("target"),
    "All analytic IK solutions within joint limits, shape (n, 6). May be empty.");

    m.def("quintic_joint_path", [](const py::array_t<double>& q0,
                                   const py::array_t<double>& q1,
                                   std::size_t steps) {
        return fromTrajectory(puma::quinticJointPath(toJoint(q0), toJoint(q1), steps));
    }, py::arg("q0"), py::arg("q1"), py::arg("steps") = 101,
    "Joint-space move with quintic time scaling. Returns dict.");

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
    "Straight Cartesian line to target. Returns dict with ok, reason, fail_step, branch_switches, q.");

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

    m.def("clearance", [](const py::array_t<double>& q,
                          const py::array_t<double>& spheres,
                          const py::array_t<double>& boxes) {
        return puma::CapsuleChecker(toObstacles(spheres, boxes)).clearance(toJoint(q));
    }, py::arg("q"), py::arg("spheres"), py::arg("boxes"),
    "Smallest link-to-obstacle gap in meters. Negative means collision. +inf if no obstacles.");

    m.def("set_link_radius_scale", [](double s) { puma::linkRadiusScale() = s; },
          py::arg("scale"), "Multiply every link radius by scale (1.0 = nominal).");
    
    m.def("set_envelope_scale", [](double s) { puma::envelopeScale() = s; },
          py::arg("scale"), "Scale the measured-part envelope about each part's centroid (1.0 = nominal).");

    m.def("plan_rrt_connect", [](const py::array_t<double>& q_start,
                                 const py::array_t<double>& q_goal,
                                 const py::array_t<double>& spheres,
                                 const py::array_t<double>& boxes,
                                 std::uint32_t seed, std::size_t max_iterations,
                                 double step, double edge_step) {
        puma::PlanOptions o;
        o.seed = seed;
        o.max_iterations = max_iterations;
        o.step = step;
        o.edge_step = edge_step;
        const puma::CapsuleChecker chk(toObstacles(spheres, boxes));
        const puma::PlanResult r = puma::planRRTConnect(toJoint(q_start), toJoint(q_goal), chk, o);
        py::dict d;
        d["ok"] = r.ok;
        d["reason"] = std::string(r.reason);
        d["iterations"] = r.iterations;
        d["path"] = fromJointList(r.path);
        return d;
    }, py::arg("q_start"), py::arg("q_goal"), py::arg("spheres"), py::arg("boxes"),
    py::arg("seed") = 1, py::arg("max_iterations") = 5000,
    py::arg("step") = 0.1, py::arg("edge_step") = 0.02,
    "RRT-Connect in joint space. Returns dict: ok, reason, iterations, path (n, 6).");

    m.def("shortcut_path", [](const py::array_t<double>& path,
                              const py::array_t<double>& spheres,
                              const py::array_t<double>& boxes,
                              double edge_step) {
        const puma::CapsuleChecker chk(toObstacles(spheres, boxes));
        puma::SmoothOptions o;
        o.edge_step = edge_step;
        return fromJointList(puma::shortcutPath(toPath(path), chk, o));
    }, py::arg("path"), py::arg("spheres"), py::arg("boxes"), py::arg("edge_step") = 0.02,
    "Random collision-free shortcuts at edge_step (inf-norm). Returns the surviving vertices, shape (n, 6).");

    m.def("retime_waypoints", [](const py::array_t<double>& waypoints,
                                 std::size_t steps,
                                 const py::array_t<double>& spheres,
                                 const py::array_t<double>& boxes) {
        const puma::CapsuleChecker chk(toObstacles(spheres, boxes));
        const puma::RetimeResult r = puma::retimeWaypoints(toPath(waypoints), steps, chk);
        py::dict d;
        d["ok"] = r.ok;
        d["reason"] = std::string(r.reason);
        d["q"] = fromJointList(r.q);
        return d;
    }, py::arg("waypoints"), py::arg("steps") = 100,
       py::arg("spheres"), py::arg("boxes"),
    "Quintic retiming through each waypoint, collision-checked. Returns dict: ok, reason, q.");

    m.def("probe_box_intersects", [](const py::array_t<double>& probe,
                                     const py::array_t<double>& spheres,
                                     const py::array_t<double>& boxes) {
        if (probe.ndim() != 1 || probe.shape(0) != 15)
            throw std::invalid_argument("probe must have shape (15,)");
        auto p = probe.unchecked<1>();
        puma::Box pb;
        pb.center = puma::Vec3(p(0), p(1), p(2));
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) pb.axes(r, c) = p(3 + 3 * r + c);
        pb.half_extents = puma::Vec3(p(12), p(13), p(14));
        const puma::ConvexShape shape = puma::ConvexShape::makeBox(pb);

        for (const puma::Obstacle& o : toObstacles(spheres, boxes)) {
            const puma::ConvexShape part =
                std::holds_alternative<puma::Sphere>(o)
                    ? puma::ConvexShape::makeSphere(std::get<puma::Sphere>(o).center,
                                                    std::get<puma::Sphere>(o).radius)
                    : puma::ConvexShape::makeBox(std::get<puma::Box>(o));
            if (puma::convexIntersect(shape, part)) return true;
        }
        return false;
    }, py::arg("probe"), py::arg("spheres"), py::arg("boxes"),
    "True if the oriented box touches any sphere or box piece.");

    // ---- Convex shapes, compounds, and distance, for the test-scene viewer ----
    py::class_<puma::ConvexShape>(m, "ConvexShape")
        .def_static("sphere", [](const py::array_t<double>& c, double r) {
            return puma::ConvexShape::makeSphere(puma_bind::toVec3(c), r);
        }, py::arg("center"), py::arg("radius"), "Sphere shape.")
        .def_static("capsule", [](const py::array_t<double>& a, const py::array_t<double>& b,
                                  double r) {
            return puma::ConvexShape::makeCapsule(puma_bind::toVec3(a), puma_bind::toVec3(b), r);
        }, py::arg("a"), py::arg("b"), py::arg("radius"), "Capsule shape.")
        .def_static("box", [](const py::array_t<double>& row) {
            return puma::ConvexShape::makeBox(puma_bind::toBox15(row));
        }, py::arg("row"), "Oriented box from a 15-vector (center, axes, half-extents).")
        .def_static("hull", [](const py::array_t<double>& pts) {
            return puma::ConvexShape::makeHull(puma_bind::toPoints(pts));
        }, py::arg("points"), "Convex hull shape from an (n, 3) array of points.");

    m.def("shape_intersect", [](const puma::ConvexShape& a, const puma::ConvexShape& b) {
        return puma::convexIntersect(a, b);
    }, py::arg("a"), py::arg("b"), "True if two convex shapes overlap or touch.");

    m.def("shape_distance", [](const puma::ConvexShape& a, const puma::ConvexShape& b) {
        return puma::convexDistance(a, b);
    }, py::arg("a"), py::arg("b"), "Separation between two convex shapes (m), 0 if touching.");

    m.def("compound_intersect", [](const puma::ConvexShape& s,
                                   const std::vector<puma::ConvexShape>& pieces) {
        return puma::compoundIntersect(s, puma::makeCompound("py", pieces));
    }, py::arg("shape"), py::arg("pieces"), "True if the shape touches any piece.");

    m.def("compound_distance", [](const puma::ConvexShape& s,
                                  const std::vector<puma::ConvexShape>& pieces) {
        return puma::compoundDistance(s, puma::makeCompound("py", pieces));
    }, py::arg("shape"), py::arg("pieces"), "Smallest separation from the shape to any piece (m).");
}