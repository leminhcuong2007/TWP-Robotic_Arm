#!/usr/bin/env python
"""Forced-collision test: the arm is placed against two obstacles on purpose,
then the C++ checker, an independent numpy calculation, and hand-computed values
are compared. The planned boss path (exact objects, no margin) is run for comparison.

Setup, at the boss-course pick pose PICK:
  sphere: centre 70 mm from the forearm (link 4) axis, radius 50 mm.
          The link radius is 50 mm, so the sphere penetrates by 30 mm.
  box:    half-size 30 mm, centred on the upper arm (link 2). The link axis
          passes through the box centre, so the gap is minus the link radius.

Hand-computed gaps (surface to surface, negative = penetrating):
  link 4 vs sphere:  70 - 50 - 50 = -30 mm
  link 2 vs box:       0 - 60     = -60 mm

Run from the project root:
    PYTHONPATH="python;bindings_build" python examples/09_forced_collision.py
"""
import pathlib
import sys

import meshcat
import meshcat.geometry as g
import numpy as np
import puma_core as pc

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "python")]
import export_reference  # numpy-only FK reference, independent of the C++ core  # noqa: E402
from puma_sim.scene import load_scene  # noqa: E402
from puma_sim.viewer import LINK_RADII, _segment_matrix  # noqa: E402

HOME = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
PICK = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])
BOSS = ROOT / "scenes" / "boss_scene.yaml"

SPHERE_OFFSET = 0.070  # m, from the forearm axis to the sphere centre
SPHERE_R = 0.050       # m
BOX_HALF = np.full(3, 0.030)  # m, axis-aligned box
TOL = 0.5e-3           # m, allowed difference between two calculations

COLOR_LINK = 0x3366CC
COLOR_SHELL = 0xFF8800
COLOR_HIT = 0xDD2222
COLOR_OBST = 0x33AA55
COLOR_JOINT = 0x222222


def fk_origins(q):
    """Joint-frame origins from the numpy reference (no C++ involved)."""
    return np.array([T[:3, 3] for T in export_reference.fk_all_frames(q)])


def seg_point(p, a, b):
    """Distance from point p to segment ab."""
    ab = b - a
    denom = float(ab @ ab)
    t = 0.0 if denom < 1e-30 else float(np.clip(((p - a) @ ab) / denom, 0.0, 1.0))
    return float(np.linalg.norm(p - (a + t * ab)))


def seg_box(a, b, center, half, n=4000):
    """Distance from segment ab to an axis-aligned box, by sampling the segment."""
    ts = np.linspace(0.0, 1.0, n)
    pts = a + ts[:, None] * (b - a)
    local = pts - center
    outside = np.clip(local, -half, half)
    return float(np.linalg.norm(local - outside, axis=1).min())


def oracle_gaps(q, sphere_c, box_c):
    """Gap matrix, 6 links by [sphere, box], from the numpy reference only."""
    o = fk_origins(q)
    gaps = np.zeros((6, 2))
    for k in range(6):
        a, b = o[k], o[k + 1]
        gaps[k, 0] = seg_point(sphere_c, a, b) - LINK_RADII[k] - SPHERE_R
        gaps[k, 1] = seg_box(a, b, box_c, BOX_HALF) - LINK_RADII[k]
    return gaps


def translation(p):
    M = np.eye(4)
    M[:3, 3] = p
    return M


def draw_state(vis, q, gaps, sphere_c, box_c):
    """Draw the arm and obstacles. Red marks a link or obstacle with negative gap."""
    caps = pc.link_capsules(q)                  # collision capsules, as the checker uses
    origins = pc.forward_all_frames(q)[:, :3, 3]
    hit_link = (gaps < 0).any(axis=1)
    hit_obst = (gaps < 0).any(axis=0)           # [sphere, box]

    for k in range(6):
        red = bool(hit_link[k])
        vis[f"shell{k}"].set_object(
            g.Cylinder(1.0, LINK_RADII[k]),
            g.MeshLambertMaterial(color=COLOR_HIT if red else COLOR_SHELL,
                                  transparent=True, opacity=0.35))
        vis[f"shell{k}"].set_transform(_segment_matrix(caps[k, 0], caps[k, 1]))
        vis[f"link{k}"].set_object(
            g.Cylinder(1.0, 0.02),
            g.MeshLambertMaterial(color=COLOR_HIT if red else COLOR_LINK))
        vis[f"link{k}"].set_transform(_segment_matrix(origins[k], origins[k + 1]))
    for k in range(7):
        vis[f"joint{k}"].set_object(g.Sphere(0.035), g.MeshLambertMaterial(color=COLOR_JOINT))
        vis[f"joint{k}"].set_transform(translation(origins[k]))

    vis["sphere"].set_object(
        g.Sphere(SPHERE_R),
        g.MeshLambertMaterial(color=COLOR_HIT if hit_obst[0] else COLOR_OBST,
                              transparent=True, opacity=0.6))
    vis["sphere"].set_transform(translation(sphere_c))
    vis["box"].set_object(
        g.Box(2.0 * BOX_HALF),
        g.MeshLambertMaterial(color=COLOR_HIT if hit_obst[1] else COLOR_OBST,
                              transparent=True, opacity=0.6))
    vis["box"].set_transform(translation(box_c))


def planned_boss_min():
    """Minimum clearance of the planned boss path, exact objects, no margin."""
    spheres, boxes = load_scene(BOSS)
    for seed in range(1, 11):
        p = pc.plan_rrt_connect(HOME, PICK, spheres, boxes, seed=seed, max_iterations=20000)
        if p["ok"]:
            verts = pc.shortcut_path(p["path"], spheres, boxes)
            q = np.asarray(pc.retime_waypoints(verts, 100, spheres, boxes)["q"])
            return min(pc.clearance(x, spheres, boxes) for x in q)
    return None


def main():
    # Place the obstacles from the numpy reference, so placement is independent too.
    o = fk_origins(PICK)
    forearm = o[4] - o[3]
    u = forearm / np.linalg.norm(forearm)
    n = np.cross(u, [0.0, 0.0, 1.0])
    if np.linalg.norm(n) < 1e-9:
        n = np.cross(u, [1.0, 0.0, 0.0])
    n /= np.linalg.norm(n)
    sphere_c = 0.5 * (o[3] + o[4]) + SPHERE_OFFSET * n   # perpendicular to the forearm
    box_c = 0.5 * (o[1] + o[2])                          # centred on the upper arm

    spheres = np.array([[*sphere_c, SPHERE_R]])
    boxes = np.array([[*box_c, *np.eye(3).ravel(), *BOX_HALF]])

    gaps = oracle_gaps(PICK, sphere_c, box_c)
    gaps_home = oracle_gaps(HOME, sphere_c, box_c)
    checker_min = pc.clearance(PICK, spheres, boxes)
    colliding = pc.in_collision(PICK, spheres, boxes)
    caps = pc.link_capsules(PICK)
    fk_err = max(np.abs(caps[:, 0] - o[:6]).max(), np.abs(caps[:, 1] - o[1:]).max())

    print(f"pose PICK: sphere {SPHERE_OFFSET * 1000:.0f} mm from link 4 axis, box on link 2\n")
    print("link   vs sphere (mm)   vs box (mm)")
    for k in range(6):
        print(f"  {k + 1}      {gaps[k, 0] * 1000:10.2f}   {gaps[k, 1] * 1000:10.2f}")
    print(f"\nC++ checker minimum:   {checker_min * 1000:9.2f} mm")
    print(f"numpy oracle minimum:  {gaps.min() * 1000:9.2f} mm")
    print(f"bridge FK vs numpy:    {fk_err:.2e} m\n")

    checks = [
        ("FK: bridge matches numpy reference", fk_err < 1e-9),
        ("sphere on forearm: link 4 gap = -30 mm (hand value)", abs(gaps[3, 0] + 0.030) < TOL),
        ("box on upper arm: link 2 gap = -60 mm (hand value)", abs(gaps[1, 1] + 0.060) < TOL),
        ("checker minimum matches numpy oracle", abs(checker_min - gaps.min()) < TOL),
        ("checker reports collision at PICK", colliding),
    ]
    failed = 0
    for name, ok in checks:
        print(f"[{'PASS' if ok else 'FAIL'}] {name}")
        failed += (not ok)
    home_clear = bool((gaps_home >= 0).all())
    print(f"[info] HOME is {'clear' if home_clear else 'NOT clear'} of both obstacles (reference)")

    planned = planned_boss_min()
    print("\ncomparison")
    if planned is None:
        print("  planned boss path: planner failed on all seeds")
    else:
        print(f"  planned boss path, exact objects, no margin: {planned * 1000:+8.2f} mm")
    print(f"  forced collision pose PICK:                  {checker_min * 1000:+8.2f} mm")
    print(f"\n{len(checks) - failed} of {len(checks)} checks passed")

    vis = meshcat.Visualizer()
    vis.delete()
    vis.open()
    input("\nViewer open. Press Enter to show HOME (reference)...")
    draw_state(vis, HOME, gaps_home, sphere_c, box_c)
    input("Press Enter to show PICK (forced collision, red where it touches)...")
    draw_state(vis, PICK, gaps, sphere_c, box_c)
    input("Done. Press Enter to exit (the browser tab can stay open).")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
