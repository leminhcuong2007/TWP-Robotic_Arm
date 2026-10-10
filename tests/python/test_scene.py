"""Checks the scene loader and the clearance bridge against the test scene."""
import pathlib, sys
ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "python"), str(ROOT / "bindings_build")]
import numpy as np
import puma_core as pc
from puma_sim.scene import load_scene

zero = np.zeros(6)
h = 0.67183

# Empty scene: no obstacles, nothing collides.
s0, b0 = load_scene(ROOT / "scenes" / "empty.yaml")
assert s0.shape == (0, 4) and b0.shape == (0, 15)
assert not pc.in_collision(zero, s0, b0)
print("empty scene: PASS")

# Test scene: loads with the expected shapes.
s, b = load_scene(ROOT / "scenes" / "test_scene.yaml")
assert s.shape == (1, 4) and b.shape == (1, 15)
print("test scene shapes: PASS")

# A sphere on link 2 is detected through the bridge, with the hand-computed gap.
on_link = np.array([[0.2, 0.0, h, 0.05]])
no_boxes = np.zeros((0, 15))
assert pc.in_collision(zero, on_link, no_boxes)
assert abs(pc.clearance(zero, on_link, no_boxes) - (-0.11)) < 1e-9
print("sphere on link 2 through bridge: PASS")
print("ALL PASS")
