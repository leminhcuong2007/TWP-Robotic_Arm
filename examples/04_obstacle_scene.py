"""Move the arm into the test scene's sphere. Links turn red on collision.

Run from the project root:
    PYTHONPATH="python;bindings_build" python examples/04_obstacle_scene.py
"""
import pathlib

import numpy as np
import puma_core as pc

from puma_sim.animate import play
from puma_sim.scene import load_scene
from puma_sim.viewer import PumaViewer

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENE = ROOT / "scenes" / "test_scene.yaml"

q_ready = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
spheres, boxes = load_scene(SCENE)

# Target: put the flange at the sphere's center. The flange is then inside the sphere.
center = spheres[0, :3]
T_hit = pc.forward(q_ready)
T_hit[:3, 3] = center
sols = pc.ik_analytic(T_hit)
if len(sols) == 0:
    raise SystemExit("No pose reaches the sphere center. Move the sphere in the scene file.")
q_hit = sols[0]

print("ready pose clearance:", f"{pc.clearance(q_ready, spheres, boxes):.4f} m")
print("hit pose clearance:  ", f"{pc.clearance(q_hit, spheres, boxes):.4f} m")
print("hit pose in collision:", pc.in_collision(q_hit, spheres, boxes))

path = pc.quintic_joint_path(q_ready, q_hit, 200)
print("path:", "ok" if path["ok"] else path["reason"])

viewer = PumaViewer(scene_path=SCENE)
viewer.set_q(q_ready)
input("Viewer open. Press Enter to move into the obstacle...")
play(viewer, path["q"], fps=30)
input("Done. Press Enter to exit (the browser tab can stay open).")
