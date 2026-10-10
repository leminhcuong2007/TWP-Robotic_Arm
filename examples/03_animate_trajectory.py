"""Animate a quintic joint move, then a Cartesian line, in the browser viewer.

Run from the project root:
    PYTHONPATH=python:bindings_build python examples/03_animate_trajectory.py
"""
import numpy as np
import puma_core as pc

from puma_sim.animate import play
from puma_sim.viewer import PumaViewer

q_start = np.array([0.0, np.pi / 4, np.pi, 0.0, np.pi / 4, 0.0])  # nominal pick pose
q_ready = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])   # vertical ready pose

joint_move = pc.quintic_joint_path(q_start, q_ready, 200)
print("joint move:", "ok" if joint_move["ok"] else joint_move["reason"])

q_mid = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])  # non-singular, reachable
T_goal = pc.forward(q_mid)
line = pc.cartesian_line(q_ready, T_goal, 200, 0.2)
print("cartesian line:", "ok" if line["ok"] else f'{line["reason"]} at step {line["fail_step"]}')
if line["ok"]:
    print(f"endpoint pose error: {np.abs(pc.forward(line['q'][-1]) - T_goal).max():.3e}")

viewer = PumaViewer()
input("Viewer open in your browser. Press Enter to play the joint move...")
if joint_move["ok"]:
    play(viewer, joint_move["q"], fps=30)
if line["ok"]:
    input("Press Enter to play the Cartesian line...")
    play(viewer, line["q"], fps=30)
input("Done. Press Enter to exit (the browser tab can stay open).")
