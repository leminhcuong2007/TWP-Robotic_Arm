"""Forward kinematics: joint angles in, end-effector pose out.

Run from the project root:
    python examples/01_forward_kinematics.py
"""
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "bindings_build")]

import numpy as np
import puma_core as pc

np.set_printoptions(precision=4, suppress=True)

q = np.array([0.0, np.pi / 4, np.pi, 0.0, np.pi / 4, 0.0])  # nominal pick pose (rad)

T = pc.forward(q)
print("Joint angles (rad):", q)
print("End-effector pose (4x4, meters):")
print(T)
print("End-effector position (m):", T[:3, 3])

print("\nFrame origins, base to wrist (m):")
print(pc.forward_all_frames(q)[:, :3, 3])
