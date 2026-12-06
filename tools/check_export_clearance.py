#!/usr/bin/env python
"""Check the planned obstacle-course motion, densified between samples.

The planner and retimer check only the samples they produce. The arm can touch an obstacle
between two samples, so this script interpolates the path 10x in joint space and checks every
point. Times match the exported HTML: the export shows full sample s at time s / 60 s.

Clearance is the separation between the arm and the nearest obstacle (m). It is zero on contact
or overlap, and never negative, so a point counts as contact when its clearance is zero.

Usage (from the project root):
    PYTHONPATH="python;bindings_build" python tools/check_export_clearance.py
    PYTHONPATH="python;bindings_build" python tools/check_export_clearance.py 0.01
The optional number inflates every obstacle by that many meters. The minimum clearance should
drop by the same amount until it reaches zero.
"""
import pathlib
import sys

import numpy as np
import puma_core as pc

from puma_sim.scene import PLAN_MARGIN, inflate_scene, load_scene

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENE = ROOT / "scenes" / "boss_scene_cluttered.yaml"
DENSE = 10

inflate = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
home = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
pick = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])

spheres, boxes = inflate_scene(*load_scene(SCENE), PLAN_MARGIN)
spheres = spheres.copy()
boxes = boxes.copy()
spheres[:, 3] += inflate
boxes[:, 12:15] += inflate

plan = None
for seed in range(1, 11):
    p = pc.plan_rrt_connect(home, pick, spheres, boxes, seed=seed, max_iterations=20000)
    if p["ok"]:
        plan = p
        break
if plan is None:
    raise SystemExit("planner failed on all seeds")

vertices = pc.shortcut_path(plan["path"], spheres, boxes)
q_full = np.asarray(pc.retime_waypoints(vertices, 100, spheres, boxes)["q"])

dense = []
for a, b in zip(q_full[:-1], q_full[1:]):
    for t in np.linspace(0.0, 1.0, DENSE, endpoint=False):
        dense.append(a + t * (b - a))
dense.append(q_full[-1])
dense = np.asarray(dense)

clear_full = np.array([pc.clearance(q, spheres, boxes) for q in q_full])
clear_dense = np.array([pc.clearance(q, spheres, boxes) for q in dense])
touching = clear_dense <= 0.0  # zero clearance means contact or overlap

step = np.abs(np.diff(q_full, axis=0)).max(axis=1)
print(f"inflate = {inflate:.4f} m")
print(f"largest joint step between samples: {step.max():.4f} rad")
print(f"full path:  {len(q_full)} samples, min clearance {clear_full.min():.5f} m "
      f"at t = {clear_full.argmin() / 60:.3f} s")

j = int(clear_dense.argmin())
print(f"densified:  {len(dense)} points, min clearance {clear_dense.min():.5f} m "
      f"at t = {j / (DENSE * 60):.3f} s")

# The straight joint path must hit the obstacle, or the planner never had to avoid it.
direct = np.array([home + t * (pick - home) for t in np.linspace(0.0, 1.0, 400)])
direct_hits = np.array([pc.clearance(q, spheres, boxes) <= 0.0 for q in direct]).any()
print(f"direct joint path blocked: {'yes' if direct_hits else 'NO, test is not meaningful'}")

if touching.any():
    idx = np.where(touching)[0]
    print(f"contact from t = {idx.min() / (DENSE * 60):.3f} s "
          f"to t = {idx.max() / (DENSE * 60):.3f} s ({touching.sum()} of {len(dense)} points)")
else:
    print("no contact anywhere on the densified path")