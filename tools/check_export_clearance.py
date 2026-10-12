#!/usr/bin/env python
"""Check the planned obstacle-course motion, densified between samples.

The planner and retimer check only the samples they produce. The arm can pass
through an obstacle between two samples, so this script interpolates the path
10x in joint space and checks every point. Times match the exported HTML:
the export shows full sample s at time s / 60 s (every 2nd sample at 30 fps).

Usage (from the project root):
    PYTHONPATH="python;bindings_build" python tools/check_export_clearance.py
    PYTHONPATH="python;bindings_build" python tools/check_export_clearance.py 0.01
The optional number inflates every obstacle by that many meters. The clearance
should drop by the same amount, which confirms the checker responds.
"""
import pathlib
import sys

import numpy as np
import puma_core as pc

from puma_sim.scene import load_scene

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENE = ROOT / "scenes" / "boss_scene.yaml"
DENSE = 10

inflate = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
home = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
pick = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])

spheres, boxes = load_scene(SCENE)
spheres = spheres.copy()
boxes = boxes.copy()
spheres[:, 3] += inflate
boxes[:, 12:15] += inflate  # grow each box by the same amount on every side

plan = None
for seed in range(1, 11):
    p = pc.plan_rrt_connect(home, pick, spheres, boxes, seed=seed, max_iterations=20000)
    if p["ok"]:
        plan = p
        break
if plan is None:
    raise SystemExit("planner failed on all seeds")

verts = pc.shortcut_path(plan["path"], spheres, boxes)
q_full = np.asarray(pc.retime_waypoints(verts, 100, spheres, boxes)["q"])

# Densify: linear interpolation in joint space between consecutive samples.
dense = []
for a, b in zip(q_full[:-1], q_full[1:]):
    for t in np.linspace(0.0, 1.0, DENSE, endpoint=False):
        dense.append(a + t * (b - a))
dense.append(q_full[-1])
dense = np.asarray(dense)

clear_full = np.array([pc.clearance(q, spheres, boxes) for q in q_full])
clear_dense = np.array([pc.clearance(q, spheres, boxes) for q in dense])

step = np.abs(np.diff(q_full, axis=0)).max(axis=1)
print(f"inflate = {inflate:.4f} m")
print(f"largest joint step between samples: {step.max():.4f} rad")
print(f"full path:  {len(q_full)} samples, min clearance {clear_full.min():.5f} m "
      f"at t = {clear_full.argmin() / 60:.3f} s")

j = int(clear_dense.argmin())
print(f"densified:  {len(dense)} points, min clearance {clear_dense.min():.5f} m "
      f"at t = {j / (DENSE * 60):.3f} s")

bad = np.where(clear_dense < 0)[0]
if bad.size:
    print(f"penetration from t = {bad.min() / (DENSE * 60):.3f} s "
          f"to t = {bad.max() / (DENSE * 60):.3f} s")
else:
    print("no penetration anywhere on the densified path")
