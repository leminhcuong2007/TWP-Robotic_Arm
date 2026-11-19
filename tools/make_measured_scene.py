#!/usr/bin/env python
"""Write scenes/measured_scene.yaml: one sphere on the measured arm, on the straight joint path.

The sphere is accepted only if (a) both endpoints are clear and (b) the straight joint path
touches it, using the same 400-sample check as tools/check_export_clearance.py. Otherwise the
planner would return the straight path without searching.

Run from the project root:
    PYTHONPATH="python;bindings_build" python tools/make_measured_scene.py
"""
import pathlib
import sys

import numpy as np
import yaml

import puma_core as pc
import puma_sim.parts as P

ROOT = pathlib.Path(__file__).resolve().parents[1]
OUT = ROOT / "scenes" / "measured_scene.yaml"
RADIUS = 0.05
HOME = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
PICK = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])
NO_BOXES = np.zeros((0, 15))


def part_centroids(q):
    out = []
    for _name, _link, frame, pts in P.collision_pieces():
        M = P.measured_frame(frame, q)
        posed = (M @ np.column_stack([pts, np.ones(len(pts))]).T).T[:, :3]
        out.append(posed.mean(axis=0))
    return out


def direct_blocked(sphere):
    for t in np.linspace(0.0, 1.0, 400):
        q = HOME + t * (PICK - HOME)
        if pc.in_collision(q, sphere, NO_BOXES):
            return True
    return False


def main():
    for s in np.arange(0.30, 0.70 + 1e-9, 0.05):
        qm = HOME + s * (PICK - HOME)
        for c in part_centroids(qm):
            sphere = np.array([[c[0], c[1], c[2], RADIUS]])
            if pc.in_collision(HOME, sphere, NO_BOXES) or pc.in_collision(PICK, sphere, NO_BOXES):
                continue
            if not direct_blocked(sphere):
                continue
            data = {"obstacles": [{"type": "sphere",
                                   "center": [float(x) for x in c],
                                   "radius": RADIUS}]}
            OUT.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
            print(f"wrote {OUT.relative_to(ROOT)}: sphere at {np.round(c, 4)} m, s = {s:.2f}")
            return 0
    sys.exit("no part gives a clear start and goal that the straight path touches; nothing written")


if __name__ == "__main__":
    sys.exit(main())
