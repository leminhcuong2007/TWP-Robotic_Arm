"""Phase 2 boss: plan around the obstacles, shortcut, retime, and play in the viewer.

Run from the project root:
    PYTHONPATH="python;bindings_build" python examples/05_obstacle_course.py
"""
import pathlib

import numpy as np
import puma_core as pc

from puma_sim.animate import play
from puma_sim.scene import load_scene
from puma_sim.viewer import PumaViewer

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENE = ROOT / "scenes" / "boss_scene.yaml"

home = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
pick = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])
spheres, boxes = load_scene(SCENE)

print("home clearance:", f"{pc.clearance(home, spheres, boxes):.4f} m")
print("pick clearance:", f"{pc.clearance(pick, spheres, boxes):.4f} m")

# Plan with the first seed that succeeds (same settings as the boss test).
plan = None
for seed in range(1, 11):
    p = pc.plan_rrt_connect(home, pick, spheres, boxes, seed=seed, max_iterations=20000)
    if p["ok"]:
        plan = p
        print(f"planned with seed {seed}: {len(p['path'])} samples, {p['iterations']} iterations")
        break
if plan is None:
    raise SystemExit("planner failed on all seeds")

vertices = pc.shortcut_path(plan["path"], spheres, boxes)
retimed = pc.retime_waypoints(vertices, 100, spheres, boxes)
print("retime:", "ok" if retimed["ok"] else retimed["reason"])
if not retimed["ok"]:
    raise SystemExit(1)

q_path = retimed["q"]
worst = min(pc.clearance(q, spheres, boxes) for q in q_path)
print(f"retimed path: {len(q_path)} samples, smallest clearance {worst:.4f} m")

viewer = PumaViewer(scene_path=SCENE)
viewer.set_q(home)
input("Viewer open. Press Enter to play the planned path...")
play(viewer, q_path, fps=30)
input("Done. Press Enter to exit (the browser tab can stay open).")
