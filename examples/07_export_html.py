"""Export the obstacle course as one self-contained HTML file.
The file shows the arm, the obstacles, and the planned motion as a built-in
animation with play and scrub controls. It opens in any browser, without Python.

Run from the project root:
    PYTHONPATH="python;bindings_build" python examples/07_export_html.py
Output: docs/obstacle_course.html
"""
import pathlib

import numpy as np
import puma_core as pc
from meshcat.animation import Animation

from puma_sim.scene import load_scene
from puma_sim.viewer import PumaViewer, _segment_matrix

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENE = ROOT / "scenes" / "boss_scene.yaml"
OUT = ROOT / "docs" / "obstacle_course.html"
FPS = 30
STRIDE = 2  # keep every 2nd sample so the file stays small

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

vertices = pc.shortcut_path(plan["path"], spheres, boxes)
retimed = pc.retime_waypoints(vertices, 100, spheres, boxes)
if not retimed["ok"]:
    raise SystemExit(f"retime failed: {retimed['reason']}")
q_path = retimed["q"][::STRIDE]

viewer = PumaViewer(scene_path=SCENE, open_browser=False)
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

viewer.vis.set_animation(anim)
OUT.parent.mkdir(parents=True, exist_ok=True)
OUT.write_text(viewer.vis.static_html(), encoding="utf-8")
print(f"wrote {OUT} ({len(q_path)} frames at {FPS} fps, {OUT.stat().st_size / 1e6:.1f} MB)")
