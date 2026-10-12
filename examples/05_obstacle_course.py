"""Phase 2 boss: plan around the obstacles, then play the path in the viewer
with the built-in animation controls.

Controls (meshcat panel, top right, under "Animations"):
  play / pause / reset  start, stop, or return to the beginning
  time                  drag to scrub or rewind (seconds)
  timeScale             playback speed (0.25 slow, 1 normal, 4 fast)

The animation runs in the browser, so you can pause and rewind without
Python running. Run from the project root:
    PYTHONPATH="python;bindings_build" python examples/05_obstacle_course.py
"""
import pathlib

import numpy as np
import puma_core as pc
from meshcat.animation import Animation

from puma_sim.scene import load_scene
from puma_sim.viewer import PumaViewer, _segment_matrix

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENE = ROOT / "scenes" / "boss_scene.yaml"
FPS = 30

home = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
pick = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])
spheres, boxes = load_scene(SCENE)

print("home clearance:", f"{pc.clearance(home, spheres, boxes):.4f} m")
print("pick clearance:", f"{pc.clearance(pick, spheres, boxes):.4f} m")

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
if not retimed["ok"]:
    raise SystemExit(f"retime failed: {retimed['reason']}")

q_path = np.asarray(retimed["q"])
worst = min(pc.clearance(q, spheres, boxes) for q in q_path)
print(f"retimed path: {len(q_path)} samples ({len(q_path) / FPS:.1f} s), "
      f"smallest clearance {worst * 1000:.2f} mm")

viewer = PumaViewer(scene_path=SCENE)
viewer.set_q(q_path[0])  # draw the start pose before the animation takes over

anim = Animation(default_framerate=FPS)
for i, q in enumerate(q_path):
    origins = pc.forward_all_frames(q)[:, :3, 3]
    caps = pc.link_capsules(q)
    with anim.at_frame(viewer.vis, i) as frame:
        for k in range(6):
            frame[f"capsules/cap{k}"].set_transform(_segment_matrix(caps[k, 0], caps[k, 1]))
            frame[f"links/link{k}"].set_transform(_segment_matrix(origins[k], origins[k + 1]))
        for k in range(7):
            M = np.eye(4)
            M[:3, 3] = origins[k]
            frame[f"joints/joint{k}"].set_transform(M)

# play=False: the animation loads paused, so you start it with the panel's play button.
viewer.vis.set_animation(anim, play=False)

print("\nIn the browser, open Animations in the top-right panel:")
print("  play, pause, reset, time (drag to rewind), timeScale (speed)")
input("Done. Press Enter to exit (the browser tab can stay open).")
