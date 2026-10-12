"""Quest 3 demo: a box 'link' slides past a five-piece table (top plus four legs).
The box turns red wherever it touches a piece, and the script prints each
contact band. Expect two bands, one at each front leg.

Run from the project root:
    PYTHONPATH="python;bindings_build" python examples/06_compound_table.py
"""
import time

import meshcat
import meshcat.geometry as g
import numpy as np
import puma_core as pc


def row(center, half, axes=np.eye(3)):
    """One box as a 15-vector: center, axes row-major, half-extents."""
    return np.concatenate([center, np.ravel(axes), half])


TABLE = np.array([
    row([0.5, 0.0, 0.70], [0.40, 0.30, 0.02]),     # top
    row([0.1, -0.25, 0.35], [0.02, 0.02, 0.35]),   # front-left leg
    row([0.9, -0.25, 0.35], [0.02, 0.02, 0.35]),   # front-right leg
    row([0.1, 0.25, 0.35], [0.02, 0.02, 0.35]),    # back-left leg
    row([0.9, 0.25, 0.35], [0.02, 0.02, 0.35]),    # back-right leg
])
NO_SPHERES = np.zeros((0, 4))
LINK_HALF = np.array([0.05, 0.05, 0.05])
PATH_Y, PATH_Z = -0.25, 0.50  # runs along the front legs' line, below the top

vis = meshcat.Visualizer()
vis.delete()
for i, r in enumerate(TABLE):
    vis[f"table/piece{i}"].set_object(
        g.Box(2.0 * r[12:15]), g.MeshLambertMaterial(color=0x8B5A2B))
    M = np.eye(4)
    M[:3, 3] = r[:3]
    vis[f"table/piece{i}"].set_transform(M)


def paint(hit):
    color = 0xDD2222 if hit else 0x3366CC
    vis["link"].set_object(g.Box(2.0 * LINK_HALF), g.MeshLambertMaterial(color=color))


xs = np.linspace(-0.3, 1.3, 240)
hits = []

vis.open()
input("Viewer open. Press Enter to start the slide...")

hit_prev = None
for x in xs:
    center = np.array([x, PATH_Y, PATH_Z])
    hit = bool(pc.probe_box_intersects(row(center, LINK_HALF), NO_SPHERES, TABLE))
    hits.append(hit)
    if hit != hit_prev:
        paint(hit)
        hit_prev = hit
    M = np.eye(4)
    M[:3, 3] = center
    vis["link"].set_transform(M)
    time.sleep(1.0 / 30.0)

# Group consecutive contact samples into bands.
bands = []
start = None
prev_x = None
for x, h in zip(xs, hits):
    if h and start is None:
        start = x
    if not h and start is not None:
        bands.append((start, prev_x))
        start = None
    prev_x = x
if start is not None:
    bands.append((start, prev_x))

if bands:
    for k, (a, b) in enumerate(bands, start=1):
        print(f"contact band {k}: x = {a:.2f} m to {b:.2f} m")
else:
    print("no contact (unexpected: the path should cross both front legs)")
input("Done. Press Enter to exit (the browser tab can stay open).")
