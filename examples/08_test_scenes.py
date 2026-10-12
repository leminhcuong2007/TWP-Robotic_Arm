#!/usr/bin/env python
"""Test-scene viewer: draws the geometry of the convex-shape, distance, and
compound tests in meshcat, and checks each scene against the same expected
answer the C++ test uses.

Colors: blue = shape A, orange = shape B. Red = touching (A, and B for a pair).
The table is brown. Each verdict and distance prints in the terminal.

Run from the project root:
    PYTHONPATH="python;bindings_build" python examples/08_test_scenes.py
Options:
    --auto          no pause between scenes
    --delay 1.5     seconds per scene with --auto
    --only hull     only scenes whose name contains "hull"
"""
import argparse
import time

import meshcat
import meshcat.geometry as g
import numpy as np
from scipy.spatial import ConvexHull

import puma_core as pc
from puma_sim.viewer import _segment_matrix

COLOR_A = 0x3366CC
COLOR_B = 0xFF8800
COLOR_HIT = 0xDD2222
COLOR_TABLE = 0x8B5A2B
TABLE_STYLE = {"b_color": COLOR_TABLE}

TETRA = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=float)


def rot_z(deg):
    t = np.deg2rad(deg)
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def sphere(c, r):
    return {"kind": "sphere", "c": np.asarray(c, float), "r": float(r)}


def capsule(a, b, r):
    return {"kind": "capsule", "a": np.asarray(a, float),
            "b": np.asarray(b, float), "r": float(r)}


def box(c, h, axes=None):
    return {"kind": "box", "c": np.asarray(c, float), "h": np.asarray(h, float),
            "axes": np.eye(3) if axes is None else np.asarray(axes, float)}


def hull(pts):
    return {"kind": "hull", "pts": np.asarray(pts, float)}


TABLE = [
    box([0.5, 0.0, 0.70], [0.40, 0.30, 0.02]),     # top
    box([0.1, -0.25, 0.35], [0.02, 0.02, 0.35]),   # legs
    box([0.9, -0.25, 0.35], [0.02, 0.02, 0.35]),
    box([0.1, 0.25, 0.35], [0.02, 0.02, 0.35]),
    box([0.9, 0.25, 0.35], [0.02, 0.02, 0.35]),
]

# Each scene mirrors one case in tests/test_convex_shape.cpp,
# tests/test_convex_distance.cpp, or tests/test_compound.cpp.
# expect = touching?  dist = expected separation, or None if not checked.
SCENES = [
    dict(name="spheres_gap_1", a=sphere([0, 0, 0], 1.0), b=[sphere([3, 0, 0], 1.0)],
         expect=False, dist=1.0),
    dict(name="spheres_overlap_1p5", a=sphere([0, 0, 0], 1.0), b=[sphere([1.5, 0, 0], 1.0)],
         expect=True, dist=None),
    dict(name="box_sphere_reaches_face", a=box([0, 0, 0], [1, 1, 1]),
         b=[sphere([1.3, 0, 0], 0.4)], expect=True, dist=None),
    dict(name="box_sphere_short_of_face", a=box([0, 0, 0], [1, 1, 1]),
         b=[sphere([1.5, 0, 0], 0.4)], expect=False, dist=0.1),
    dict(name="boxes_face_gap_0p5", a=box([0, 0, 0], [1, 1, 1]),
         b=[box([2.5, 0, 0], [1, 1, 1])], expect=False, dist=0.5),
    dict(name="rotated_box_corner_hit", a=box([0, 0, 0], [1, 1, 1], rot_z(45)),
         b=[sphere([1.45, 0, 0], 0.1)], expect=True, dist=None),
    dict(name="rotated_box_corner_miss", a=box([0, 0, 0], [1, 1, 1], rot_z(45)),
         b=[sphere([1.6, 0, 0], 0.1)], expect=False, dist=None),
    dict(name="capsule_sphere_overlap", a=capsule([0, 0, 0], [2, 0, 0], 0.1),
         b=[sphere([1, 0.15, 0], 0.1)], expect=True, dist=None),
    dict(name="capsule_sphere_gap_0p3", a=capsule([0, 0, 0], [2, 0, 0], 0.1),
         b=[sphere([1, 0.5, 0], 0.1)], expect=False, dist=0.3),
    dict(name="hull_point_gap", a=hull(TETRA), b=[sphere([-0.05] * 3, 0.01)],
         expect=False, dist=np.sqrt(3) * 0.05 - 0.01),
    dict(name="hulls_overlap", a=hull(TETRA), b=[hull(TETRA + 0.3)],
         expect=True, dist=None),
    dict(name="hulls_apart", a=hull(TETRA), b=[hull(TETRA + 2.0)],
         expect=False, dist=5.0 / np.sqrt(3)),
    dict(name="table_leg_hit", a=box([0.9, -0.25, 0.2], [0.05, 0.05, 0.05]), b=TABLE,
         expect=True, dist=0.0, **TABLE_STYLE),
    dict(name="table_above_top_clear", a=box([0.5, 0.0, 1.0], [0.1, 0.1, 0.1]), b=TABLE,
         expect=False, dist=0.18, **TABLE_STYLE),
    dict(name="table_under_top_clear", a=box([0.5, 0.0, 0.4], [0.05, 0.05, 0.05]), b=TABLE,
         expect=False, dist=0.23, **TABLE_STYLE),
    dict(name="gap_bridge_clear", a=box([0.5, 0.0, 0.0], [0.1, 0.05, 0.05]),
         b=[sphere([0, 0, 0], 0.1), sphere([1, 0, 0], 0.1)], expect=False, dist=0.3),
]


def to_shape(s):
    k = s["kind"]
    if k == "sphere":
        return pc.ConvexShape.sphere(s["c"], s["r"])
    if k == "capsule":
        return pc.ConvexShape.capsule(s["a"], s["b"], s["r"])
    if k == "box":
        row = np.concatenate([s["c"], np.ravel(s["axes"]), s["h"]])
        return pc.ConvexShape.box(row)
    if k == "hull":
        return pc.ConvexShape.hull(s["pts"])
    raise ValueError(f"unknown kind {k}")


def evaluate(sc):
    """Touching and distance, from the bridge, for one scene."""
    A = to_shape(sc["a"])
    B = [to_shape(s) for s in sc["b"]]
    if len(B) == 1:
        hit = pc.shape_intersect(A, B[0])
        dist = pc.shape_distance(A, B[0])
    else:
        hit = pc.compound_intersect(A, B)
        dist = pc.compound_distance(A, B)
    return bool(hit), float(dist)


def outward_faces(pts):
    """Triangles of the convex hull, with normals pointing away from the hull's center."""
    tri = ConvexHull(pts).simplices.copy()
    centre = pts.mean(axis=0)
    for k, (i, j, l) in enumerate(tri):
        n = np.cross(pts[j] - pts[i], pts[l] - pts[i])
        if np.dot(n, pts[i] + pts[j] + pts[l] - 3.0 * centre) < 0.0:
            tri[k] = [i, l, j]
    return tri


def draw(vis, path, s, color):
    mat = g.MeshLambertMaterial(color=color, transparent=True, opacity=0.85)
    kind = s["kind"]
    if kind == "sphere":
        vis[path].set_object(g.Sphere(s["r"]), mat)
        M = np.eye(4)
        M[:3, 3] = s["c"]
        vis[path].set_transform(M)
    elif kind == "capsule":
        vis[path + "/body"].set_object(g.Cylinder(1.0, s["r"]), mat)
        vis[path + "/body"].set_transform(_segment_matrix(s["a"], s["b"]))
        for name, end in (("/endA", s["a"]), ("/endB", s["b"])):
            vis[path + name].set_object(g.Sphere(s["r"]), mat)
            M = np.eye(4)
            M[:3, 3] = end
            vis[path + name].set_transform(M)
    elif kind == "box":
        vis[path].set_object(g.Box(2.0 * s["h"]), mat)
        M = np.eye(4)
        M[:3, :3] = s["axes"]
        M[:3, 3] = s["c"]
        vis[path].set_transform(M)
    elif kind == "hull":
        pts = s["pts"]
        vis[path].set_object(g.TriangularMeshGeometry(pts, outward_faces(pts)), mat)


def draw_scene(vis, sc, hit):
    vis["scene"].delete()
    draw(vis, "scene/A", sc["a"], COLOR_HIT if hit else COLOR_A)
    pair = len(sc["b"]) == 1
    for k, s in enumerate(sc["b"]):
        color = COLOR_HIT if (hit and pair) else sc.get("b_color", COLOR_B)
        draw(vis, f"scene/B{k}", s, color)


def main():
    ap = argparse.ArgumentParser(description="Draw and check the test scenes.")
    ap.add_argument("--auto", action="store_true", help="no pause between scenes")
    ap.add_argument("--delay", type=float, default=1.5, help="seconds per scene with --auto")
    ap.add_argument("--only", help="only scenes whose name contains this text")
    args = ap.parse_args()

    scenes = [s for s in SCENES if not args.only or args.only in s["name"]]
    if not scenes:
        print("no scenes match")
        return 2

    vis = meshcat.Visualizer()
    vis.open()
    if not args.auto:
        input("Viewer open. Press Enter to start...")

    matches = 0
    for i, sc in enumerate(scenes, start=1):
        if not args.auto:
            answer = input(f"[{i}/{len(scenes)}] {sc['name']} > ").strip().lower()
            if answer == "q":
                break
        hit, dist = evaluate(sc)
        ok_hit = hit == sc["expect"]
        ok_dist = sc["dist"] is None or abs(dist - sc["dist"]) < 1e-6
        ok = ok_hit and ok_dist
        matches += int(ok)
        draw_scene(vis, sc, hit)

        expect_txt = f"  expected {sc['dist']:.6f}" if sc["dist"] is not None else ""
        print(f"[{'PASS' if ok else 'FAIL'}] {sc['name']:<26} touch={str(hit):<5} "
              f"(expected {str(sc['expect']):<5}) distance={dist:.6f} m{expect_txt}",
              flush=True)
        if args.auto:
            time.sleep(args.delay)

    print(f"\n{matches} of {len(scenes)} scenes match the test expectations")
    return 0 if matches == len(scenes) else 1


if __name__ == "__main__":
    raise SystemExit(main())
