#pragma once

// NumPy to core geometry conversions, shared by the bridge.
// Kept in a header so each binding can use them without repeating code.

#include <pybind11/numpy.h>

#include <cstddef>
#include <stdexcept>
#include <vector>

#include "puma/collision/geometry.hpp"

namespace puma_bind {

inline puma::Vec3 toVec3(const pybind11::array_t<double>& a) {
    if (a.ndim() != 1 || a.shape(0) != 3) throw std::invalid_argument("expected shape (3,)");
    auto v = a.unchecked<1>();
    return puma::Vec3(v(0), v(1), v(2));
}

// 15-vector: center(3), axes row-major(9), half-extents(3).
inline puma::Box toBox15(const pybind11::array_t<double>& a) {
    if (a.ndim() != 1 || a.shape(0) != 15) throw std::invalid_argument("expected shape (15,)");
    auto v = a.unchecked<1>();
    puma::Box b;
    b.center = puma::Vec3(v(0), v(1), v(2));
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) b.axes(r, c) = v(3 + 3 * r + c);
    b.half_extents = puma::Vec3(v(12), v(13), v(14));
    return b;
}

// (n, 3) array of points.
inline std::vector<puma::Vec3> toPoints(const pybind11::array_t<double>& a) {
    if (a.ndim() != 2 || a.shape(1) != 3) throw std::invalid_argument("expected shape (n, 3)");
    auto m = a.unchecked<2>();
    std::vector<puma::Vec3> pts;
    pts.reserve(static_cast<std::size_t>(a.shape(0)));
    for (pybind11::ssize_t i = 0; i < a.shape(0); ++i) pts.emplace_back(m(i, 0), m(i, 1), m(i, 2));
    return pts;
}

}  // namespace puma_bind
