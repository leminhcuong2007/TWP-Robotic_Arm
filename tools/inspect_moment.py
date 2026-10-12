#!/usr/bin/env python
"""Gap between each link's collision capsule and each obstacle, at one moment.

Usage (from the project root):
    PYTHONPATH="python;bindings_build" python tools/inspect_moment.py 3.187
The time is in seconds of the exported animation (60 samples per second).
A negative gap means the capsule penetrates the obstacle.
"""
import pathlib
import sys

import numpy as np
import puma_core as pc

from puma_sim.scene import load_scene

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENE = ROOT / "scenes" / "boss_scene.yaml"
LINK_RADII = [0.08, 0.06, 0.06, 0.05, 0.04, 0.04]  # same as LINK_RADII in link_model.hpp

t = float(sys.argv[1]) if len(sys.argv) > 1 else 3.187
home = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
pick = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])

spheres, boxes = load_scene(SCENE)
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

idx = min(int(round(t * 60)), len(q_full) - 1)
q = q_full[idx]
caps = pc.link_capsules(q)
print(f"t = {idx / 60:.3f} s (sample {idx} of {len(q_full)})")

for k in range(6):
    cap = pc.ConvexShape.capsule(caps[k, 0], caps[k, 1], LINK_RADII[k])
    for n, s in enumerate(spheres):
        gap = pc.shape_distance(cap, pc.ConvexShape.sphere(s[:3], float(s[3])))
        print(f"link {k + 1} vs sphere {n}: gap {gap * 1000:8.2f} mm")
    for n, b in enumerate(boxes):
        gap = pc.shape_distance(cap, pc.ConvexShape.box(b))
        print(f"link {k + 1} vs box {n}:    gap {gap * 1000:8.2f} mm")
