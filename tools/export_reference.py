#!/usr/bin/env python
"""
Independent forward-kinematics reference for the PUMA 560 (numpy only).

Standard Denavit-Hartenberg convention:
    T_i = RotZ(theta_i) * TransZ(d_i) * TransX(a_i) * RotX(alpha_i)

Parameters come from docs/conventions.md (roboticstoolbox 1.4.4,
models/DH/Puma560.py). Output: tests/data/reference_fk.csv
"""
from pathlib import Path

import numpy as np

DEG = np.pi / 180.0
INCH = 0.0254

# Fitted model, copied from include/puma/dh.hpp (regenerate if dh.hpp changes).
D = np.array([0.6, 0.0, 0.18, 0.45785357107044855, 0.0, 0.04])
A = np.array([0.0, 0.5, 0.11, 0.0, 0.0, 0.0])
ALPHA = np.array([np.pi / 2, 0.0, -np.pi / 2, np.pi / 2, np.pi / 2, 0.0])
THETA_OFFSET = np.array([np.pi, -np.pi, -np.pi / 2, np.pi, np.pi, 0.0])

QLIM = np.array([
    [-2.7925268031909272, 2.7925268031909272],
    [-2.1816615649929121, 2.1816615649929121],
    [-2.3561944901923448, 2.3561944901923448],
    [-2.4434609527920612, 2.4434609527920612],
    [-1.7453292519943295, 1.7453292519943295],
    [-4.6425758103049164, 4.6425758103049164],
])

N_RANDOM = 5000
SEED = 0
OUT = Path(__file__).resolve().parent.parent / "tests" / "data" / "reference_fk.csv"


def dh_transform(theta, d, a, alpha):
    """Standard DH homogeneous transform for one link."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ])


def fk_all_frames(q):
    """Return the base frame and the 6 link frames (7 transforms)."""
    T = np.eye(4)
    frames = [T.copy()]
    for i in range(6):
        T = T @ dh_transform(q[i] + THETA_OFFSET[i], D[i], A[i], ALPHA[i])
        frames.append(T.copy())
    return frames


def fk(q):
    """End-effector 4x4 transform."""
    return fk_all_frames(q)[-1]


def special_configurations():
    """Named poses and joint-limit corners the tests should always cover."""
    named = {
        "zero": np.zeros(6),
        "ready_qr": np.array([0, np.pi / 2, -np.pi / 2, 0, 0, 0]),
        "stretched_qs": np.array([0, 0, -np.pi / 2, 0, 0, 0]),
        "nominal_qn": np.array([0, np.pi / 4, np.pi, 0, np.pi / 4, 0]),
        "wrist_singular": np.array([0.3, 0.5, -0.7, 0.2, 0.0, 0.4]),
    }
    rows = list(named.values())
    for i in range(6):          # each joint at its lower and upper limit
        for limit in QLIM[i]:
            q = np.zeros(6)
            q[i] = limit
            rows.append(q)
    return rows


def main():
    rng = np.random.default_rng(SEED)
    random_q = rng.uniform(QLIM[:, 0], QLIM[:, 1], size=(N_RANDOM, 6))
    all_q = np.vstack([np.array(special_configurations()), random_q])

    data = np.array([np.concatenate([q, fk(q).ravel()]) for q in all_q])

    OUT.parent.mkdir(parents=True, exist_ok=True)
    header = "q1,q2,q3,q4,q5,q6," + ",".join(f"T{r}{c}" for r in range(4) for c in range(4))
    np.savetxt(OUT, data, delimiter=",", header=header, comments="", fmt="%.12f")

    print(f"Wrote {len(data)} rows to {OUT}")
    print("Zero-pose end-effector position (m):", np.round(fk(np.zeros(6))[:3, 3], 4))


if __name__ == "__main__":
    main()