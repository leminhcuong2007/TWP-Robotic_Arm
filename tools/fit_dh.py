#!/usr/bin/env python
"""Fit standard Denavit-Hartenberg parameters to the measured PUMA 560 chain.

Steps
  1. Extract each joint's positive rotation axis and a point on it, at q = 0,
     from the measured chain (puma_sim.viewer.forward_joint_frames).
  2. Build DH rows from the common normals between consecutive axes, using the
     same convention as src/kinematics.cpp:
         T_i = RotZ(theta_i) * TransZ(d_i) * TransX(a_i) * RotX(alpha_i),
         theta_i = q_i + theta_offset_i.
  3. Solve for the fixed tool transform that carries DH frame 6 to the measured
     end frame (joint 7 frame). DH rows alone cannot place an arbitrary end
     orientation, so this transform is needed.
  4. Check the DH chain against the measured chain at random poses. The fit is
     accepted only if the largest deviation is below TOL.
  5. Write the table to tools/out/dh.hpp. With --install, copy it to
     include/puma/dh.hpp, keeping the old file as dh_stick_model.hpp.bak.

Joint limits are placeholders (+/- pi) until the measured limits are entered.

Run from the project root, in the VS Code Git Bash terminal:
    PYTHONPATH="python;bindings_build" python tools/fit_dh.py
    PYTHONPATH="python;bindings_build" python tools/fit_dh.py --install
"""
import argparse
import datetime
import pathlib
import shutil
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
import puma_sim.viewer as V  # noqa: E402  (after the path setup)

FD_STEP = 1e-5    # central-difference step for the joint screws (rad)
TOL = 1e-9        # required agreement with the measured chain
N_CHECK = 500     # random poses used for the check
# Joint limits in degrees, from the PUMA 560 specification: q^max is the total travel,
# so each limit is half of it on either side of zero. Applied to q, the angle the code uses.
JOINT_LIMITS_DEG = [(-160, 160), (-125, 125), (-135, 135),
                    (-140, 140), (-100, 100), (-266, 266)]
rng = np.random.default_rng(0)


# ---- measured chain ---------------------------------------------------------

def measured_frame(k, q):
    """Measured transform through joint k (1..6). Joints after k do not affect it."""
    if k == 1:
        return V._trans_z(V.LINK2_ORIGIN_Z) @ V._rot_z(q[0])
    return V.forward_joint_frames(q)[f"joint{k + 1}"]


def measured_end(q):
    return V.forward_joint_frames(q)["joint7"]


def joint_axis(k):
    """Unit positive rotation axis w and a point p on the axis of joint k (base frame, q = 0)."""
    q0 = np.zeros(6)
    qp, qm = q0.copy(), q0.copy()
    qp[k - 1] += FD_STEP
    qm[k - 1] -= FD_STEP
    F0 = measured_frame(k, q0)
    dF = (measured_frame(k, qp) - measured_frame(k, qm)) / (2.0 * FD_STEP)
    M = dF @ np.linalg.inv(F0)  # spatial twist: [w]x in the rotation block, v in the last column
    w = 0.5 * np.array([M[2, 1] - M[1, 2], M[0, 2] - M[2, 0], M[1, 0] - M[0, 1]])
    v = M[:3, 3]
    w2 = float(w @ w)
    if w2 < 1e-12:
        raise RuntimeError(f"joint {k}: no rotation component found")
    p = np.cross(w, v) / w2  # for a pure rotation, v = -w x p; this picks the foot nearest the origin
    return w / np.sqrt(w2), p


# ---- DH construction --------------------------------------------------------

def common_normal(zA, pA, zB, pB, O_prev):
    """Foot points FA (on line A) and FB (on line B) of the common normal, and its unit direction x."""
    n = np.cross(zA, zB)
    nn = np.linalg.norm(n)
    if nn > 1e-7:  # skew or intersecting axes
        t = np.dot(np.cross(pB - pA, zB), n) / (nn * nn)
        s = np.dot(np.cross(pB - pA, zA), n) / (nn * nn)
        FA = pA + t * zA
        FB = pB + s * zB
        gap = FB - FA
        dist = np.linalg.norm(gap)
        x = gap / dist if dist > 1e-9 else n / nn  # intersecting: x = zA x zB
        return FA, FB, x
    # Parallel axes: the common normal is not unique. Take the foot on A nearest the previous origin.
    FA = pA + np.dot(O_prev - pA, zA) * zA
    FB = pB + np.dot(FA - pB, zB) * zB
    gap = FB - FA
    dist = np.linalg.norm(gap)
    if dist < 1e-9:
        raise ValueError("coincident parallel joint axes")
    return FA, FB, gap / dist


def build_dh(axes, end0):
    """Rows (a, alpha, d, theta_offset) for joints 1..6, from the axes at q = 0.

    z[j] is the axis of joint j+1, which is the z axis of DH frame j. Frame 0 is the base
    (identity), so O_0 = origin and x_0 = +X.
    """
    z = [w for w, _ in axes]
    pts = [p for _, p in axes]
    O = [np.zeros(3)]
    X = [np.array([1.0, 0.0, 0.0])]
    rows = []
    for i in range(1, 6):  # DH rows 1..5 use the common normal between z_{i-1} and z_i
        zA, zB = z[i - 1], z[i]
        FA, FB, x = common_normal(zA, pts[i - 1], zB, pts[i], O[i - 1])
        a = float(np.dot(FB - FA, x))
        d = float(np.dot(FA - O[i - 1], zA))
        alpha = float(np.arctan2(np.dot(np.cross(zA, zB), x), np.dot(zA, zB)))
        theta = float(np.arctan2(np.dot(np.cross(X[i - 1], x), zA), np.dot(X[i - 1], x)))
        rows.append((a, alpha, d, theta))
        O.append(FB)
        X.append(x)
    # Row 6: the last joint turns about z5. Place frame 6 on that axis, with no twist and no
    # extra offset. The tool transform absorbs everything else.
    z5, p6 = z[5], pts[5]
    O6 = p6 + np.dot(end0[:3, 3] - p6, z5) * z5
    d6 = float(np.dot(O6 - O[5], z5))
    rows.append((0.0, 0.0, d6, 0.0))
    return rows


def dh_matrix(theta, d, a, alpha):
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ])


def dh_chain(rows, tool, q):
    T = np.eye(4)
    for (a, alpha, d, off), qi in zip(rows, q):
        T = T @ dh_matrix(qi + off, d, a, alpha)
    return T @ tool


# ---- output -----------------------------------------------------------------

def fmt(x):
    x = float(x)
    if abs(x) < 1e-12:  # round-off noise from the finite differences
        x = 0.0
    s = f"{x:.17g}"
    return s if any(c in s for c in ".en") else s + ".0"


def render_header(rows, tool, err):
    stamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    lines = [
        "#pragma once",
        "",
        "// PUMA 560 kinematic parameters, fitted to the measured chain by tools/fit_dh.py.",
        f"// Generated {stamp}. Largest deviation from the measured chain over {N_CHECK} random poses: {err:.3g}.",
        "//",
        "// Convention: STANDARD Denavit-Hartenberg (see src/kinematics.cpp).",
        "//   T_i = RotZ(theta_i) * TransZ(d_i) * TransX(a_i) * RotX(alpha_i)",
        "//   theta_i = q_i + theta_offset_i",
        "// PUMA560_TOOL maps DH frame 6 to the measured end frame (joint 7 frame at q = 0).",
        "// Units: meters and radians.",
        "",
        "#include <array>",
        "",
        "namespace puma {",
        "",
        "struct DHLink {",
        "    double a;             // link length along X (m)",
        "    double alpha;         // link twist about X (rad)",
        "    double d;             // link offset along Z (m)",
        "    double theta_offset;  // fixed offset added to the joint angle (rad)",
        "    double qmin;          // lower joint limit (rad)",
        "    double qmax;          // upper joint limit (rad)",
        "};",
        "",
        "namespace detail {",
        "inline constexpr double kPi = 3.14159265358979323846;",
        "inline constexpr double kDeg = kPi / 180.0;",
        "}  // namespace detail",
        "",
        "// Joint limits (rad): PUMA 560 specification, q^max total travel centred on zero.",
        "inline constexpr std::array<DHLink, 6> PUMA560_DH = {{",
    ]
    for k, (a, alpha, d, off) in enumerate(rows, start=1):
        lo, hi = (np.radians(v) for v in JOINT_LIMITS_DEG[k - 1])
        lines.append(f"    {{{fmt(a)}, {fmt(alpha)}, {fmt(d)}, {fmt(off)}, "
                     f"{fmt(lo)}, {fmt(hi)}}},  // joint {k}")
    lines += [
        "}};",
        "",
        "// Row-major 4x4 fixed transform from DH frame 6 to the measured end frame.",
        "inline constexpr std::array<double, 16> PUMA560_TOOL = {{",
    ]
    flat = [fmt(x) for x in tool.ravel()]
    for r in range(4):
        lines.append("    " + ", ".join(flat[4 * r:4 * r + 4]) + ",")
    lines += [
        "}};",
        "",
        "}  // namespace puma",
        "",
    ]
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--install", action="store_true",
                    help="copy the table to include/puma/dh.hpp (the old file is backed up)")
    args = ap.parse_args()

    axes = [joint_axis(k) for k in range(1, 7)]
    print("Joint axes at q = 0 (base frame, m):")
    for k, (w, p) in enumerate(axes, start=1):
        print(f"  joint {k}: w = {np.round(w, 6)}   p = {np.round(p, 6)}")

    end0 = measured_end(np.zeros(6))
    rows = build_dh(axes, end0)

    M0 = np.eye(4)
    for a, alpha, d, off in rows:
        M0 = M0 @ dh_matrix(off, d, a, alpha)
    tool = np.linalg.inv(M0) @ end0

    print("\nDH rows (a, alpha, d, theta_offset), m and rad:")
    for k, (a, alpha, d, off) in enumerate(rows, start=1):
        print(f"  joint {k}: a = {a: .9f}  alpha = {alpha: .9f}  d = {d: .9f}  theta_offset = {off: .9f}")
    print("\nTool transform (DH frame 6 -> measured end frame):")
    print(np.round(tool, 9))

    q_check = rng.uniform(-np.pi, np.pi, size=(N_CHECK, 6))
    err = 0.0
    for qi in q_check:
        err = max(err, float(np.abs(dh_chain(rows, tool, qi) - measured_end(qi)).max()))
    print(f"\nLargest deviation over {N_CHECK} random poses: {err:.3e}  (tolerance {TOL:.0e})")
    if err > TOL:
        print("FIT FAILED. The DH chain does not reproduce the measured chain. Nothing was written.")
        return 1

    out_dir = ROOT / "tools" / "out"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_file = out_dir / "dh.hpp"
    out_file.write_text(render_header(rows, tool, err), encoding="utf-8")
    print(f"Wrote {out_file.relative_to(ROOT)}")

    if args.install:
        dst = ROOT / "include" / "puma" / "dh.hpp"
        if dst.exists():
            shutil.copy(dst, dst.with_name("dh_stick_model.hpp.bak"))
            print("Backed up the old table to include/puma/dh_stick_model.hpp.bak")
        shutil.copy(out_file, dst)
        print(f"Installed {dst.relative_to(ROOT)}")

    print("\nStill to change in C++ (the table alone is not enough):")
    print("  src/kinematics.cpp: forward() must multiply by the tool transform:")
    print("      Transform tool;")
    print("      for (int r = 0; r < 4; ++r)")
    print("          for (int c = 0; c < 4; ++c) tool(r, c) = PUMA560_TOOL[4 * r + c];")
    print("      return forwardAllFrames(q)[6] * tool;")
    print("  src/jacobian.cpp: the linear part must use the tool point, not frames[6]:")
    print("      pe = forward(q).block<3, 1>(0, 3);")
    return 0


if __name__ == "__main__":
    sys.exit(main())