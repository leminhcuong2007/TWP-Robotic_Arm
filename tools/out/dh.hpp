#pragma once

// PUMA 560 kinematic parameters, fitted to the measured chain by tools/fit_dh.py.
// Generated 2026-11-19 11:50. Largest deviation from the measured chain over 500 random poses: 2.03e-12.
//
// Convention: STANDARD Denavit-Hartenberg (see src/kinematics.cpp).
//   T_i = RotZ(theta_i) * TransZ(d_i) * TransX(a_i) * RotX(alpha_i)
//   theta_i = q_i + theta_offset_i
// PUMA560_TOOL maps DH frame 6 to the measured end frame (joint 7 frame at q = 0).
// Units: meters and radians.

#include <array>

namespace puma {

struct DHLink {
    double a;             // link length along X (m)
    double alpha;         // link twist about X (rad)
    double d;             // link offset along Z (m)
    double theta_offset;  // fixed offset added to the joint angle (rad)
    double qmin;          // lower joint limit (rad)
    double qmax;          // upper joint limit (rad)
};

namespace detail {
inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kDeg = kPi / 180.0;
}  // namespace detail

// Joint limits (rad): PUMA 560 specification, q^max total travel centred on zero.
inline constexpr std::array<DHLink, 6> PUMA560_DH = {{
    {0.0, 1.5707963267948966, 0.59999999999999998, 3.1415926535897931, -2.7925268031909272, 2.7925268031909272},  // joint 1
    {0.5000000000009085, 0.0, 0.0, -3.141592653588885, -2.1816615649929121, 2.1816615649929121},  // joint 2
    {0.11000000000045429, -1.5707963267948966, 0.17999999999999999, -1.5707963267958049, -2.3561944901923448, 2.3561944901923448},  // joint 3
    {0.0, 1.5707963267948966, 0.45785357107044855, 3.1415926535897931, -2.4434609527920612, 2.4434609527920612},  // joint 4
    {0.0, 1.5707963267948966, 0.0, 3.1415926535897931, -1.7453292519943295, 1.7453292519943295},  // joint 5
    {0.0, 0.0, 0.040000000000000036, 0.0, -4.6425758103049164, 4.6425758103049164},  // joint 6
}};

// Row-major 4x4 fixed transform from DH frame 6 to the measured end frame.
inline constexpr std::array<double, 16> PUMA560_TOOL = {{
    0.0, 0.0, -1.0, 0.0,
    0.0, 1.0, 0.0, 0.0,
    1.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 1.0,
}};

}  // namespace puma
