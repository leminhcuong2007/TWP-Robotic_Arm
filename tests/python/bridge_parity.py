"""Bridge parity: pc.clearance on the same poses and boss-scene obstacles as
tests/test_bridge_parity.cpp. Prints the same format: index clearance (17 digits)."""
import numpy as np
import puma_core as pc

# Same obstacle values as the C++ test (from scenes/boss_scene.yaml).
spheres = np.array([[0.10709284990502874, -0.18192463329515268, 1.5989164534835187, 0.05]])
boxes = np.array([[0.10709284990502874, 0.01807536670484733, 1.4989164534835187,
                   1.0, 0.0, 0.0,  0.0, 1.0, 0.0,  0.0, 0.0, 1.0,
                   0.05, 0.05, 0.05]])

poses = [
    [0.0, 1.5707963267948966, -1.5707963267948966, 0.0, 0.0, 0.0],   # home
    [0.2, 1.0, -0.8, 0.3, 0.5, 0.1],                                  # pick
    [0.0, 0.7853981633974483, 3.141592653589793, 0.0, 0.7853981633974483, 0.0],  # nominal
    [0.6, 0.4, -0.5, 0.3, 0.2, 1.0],
    [-0.8, 1.1, -0.9, -0.4, 0.5, -2.0],
]

for i, q in enumerate(poses):
    value = pc.clearance(np.array(q, dtype=float), spheres, boxes)
    print(f"{i} {value:.17g}")