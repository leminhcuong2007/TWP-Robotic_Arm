"""Inverse kinematics: target pose in, joint angles out.

Shows the analytic solver (all branches) and the numerical solver (one answer
from a seed), and checks every answer with forward kinematics.

Run from the project root:
    python examples/02_inverse_kinematics.py
"""
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "bindings_build")]

import numpy as np
import puma_core as pc

np.set_printoptions(precision=4, suppress=True)

# Build a reachable target from a known pose, so a solution must exist.
q_true = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])
T = pc.forward(q_true)
print("Target position (m):", T[:3, 3])

# Analytic: every joint vector within limits that reaches the target.
solutions = pc.ik_analytic(T)
print(f"\nAnalytic IK: {len(solutions)} solutions")
for i, q in enumerate(solutions):
    err = np.abs(pc.forward(q) - T).max()
    print(f"  {i}: q = {q}   pose error = {err:.1e}")

# Numerical: one solution, starting from a seed guess.
seed = np.zeros(6)
q_num = pc.ik_numeric(T, seed)
if q_num is None:
    print("\nNumerical IK did not converge from this seed.")
else:
    err = np.abs(pc.forward(q_num) - T).max()
    print(f"\nNumerical IK from zero seed: q = {q_num}   pose error = {err:.1e}")

# Unreachable target: the analytic solver returns an empty list.
far = np.eye(4)
far[0, 3] = 3.0
print(f"\nTarget 3 m away: {len(pc.ik_analytic(far))} solutions (expected 0)")
