//#pragma once

// PUMA 560 kinematic parameters.
//
// Convention: STANDARD Denavit-Hartenberg.
//   T_i = RotZ(theta_i) * TransZ(d_i) * TransX(a_i) * RotX(alpha_i)
//   theta_i = q_i + theta_offset_i
//
// Units: meters and radians. Values come from roboticstoolbox 1.4.4,
// models/DH/Puma560.py, and are recorded in docs/conventions.md.

//#include <array>

//namespace puma {

//struct DHLink {
//    double a;             // link length along X (m)
//    double alpha;         // link twist about X (rad)
 //   double d;             // link offset along Z (m)
 //   double theta_offset;  // fixed offset added to the joint angle (rad)
//    double qmin;          // lower joint limit (rad)
//    double qmax;          // upper joint limit (rad)
//};

//namespace detail {
//inline constexpr double kPi = 3.14159265358979323846;
//inline constexpr double kDeg = kPi / 180.0;
//inline constexpr double kInch = 0.0254;
//}  // namespace detail

//inline constexpr std::array<DHLink, 6> PUMA560_DH = {{
    //  a        alpha             d                    theta_off  qmin                qmax
//    {0.0,    detail::kPi / 2,  26.45 * detail::kInch, 0.0, -160 * detail::kDeg, 160 * detail::kDeg},
//    {0.4318, 0.0,              0.0,                   0.0, -110 * detail::kDeg, 110 * detail::kDeg},
//    {0.0203, -detail::kPi / 2, 0.15005,               0.0, -135 * detail::kDeg, 135 * detail::kDeg},
//    {0.0,    detail::kPi / 2,  0.4318,                0.0, -266 * detail::kDeg, 266 * detail::kDeg},
//    {0.0,    -detail::kPi / 2, 0.0,                   0.0, -100 * detail::kDeg, 100 * detail::kDeg},
//    {0.0,    0.0,              0.0,                   0.0, -266 * detail::kDeg, 266 * detail::kDeg},
//}};

//}  // namespace puma
