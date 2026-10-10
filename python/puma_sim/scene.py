"""Load obstacle scenes from YAML and convert them to the arrays puma_core expects.
Spheres: (n, 4) rows of cx, cy, cz, r.
Boxes:   (m, 15) rows of center(3), axes row-major(9), half_extents(3)."""
import numpy as np
import yaml


def load_scene(path):
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    spheres, boxes = [], []
    for ob in data.get("obstacles", []):
        kind = ob["type"]
        center = np.asarray(ob["center"], dtype=float)
        if kind == "sphere":
            spheres.append([*center, float(ob["radius"])])
        elif kind == "box":
            half = np.asarray(ob["half_extents"], dtype=float)
            t = np.deg2rad(float(ob.get("rotation_z_deg", 0.0)))
            R = np.array([[np.cos(t), -np.sin(t), 0.0],
                          [np.sin(t),  np.cos(t), 0.0],
                          [0.0, 0.0, 1.0]])
            boxes.append([*center, *R.ravel(), *half])
        else:
            raise ValueError(f"unknown obstacle type: {kind}")
    return (np.array(spheres, dtype=float).reshape(-1, 4),
            np.array(boxes, dtype=float).reshape(-1, 15))
