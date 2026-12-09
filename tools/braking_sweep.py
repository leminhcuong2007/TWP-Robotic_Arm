"""Section 3.6.3: braking-envelope filter sweep on the nominal boss-scene paths (corrected).

Basis (fixed before the run, date: [fill in]):
  start HOME, PICK; scene boss_scene_cluttered.yaml, PLAN_MARGIN = 0.005 m
  seeds: the nine retimed seeds of Section 3.4 (seed 3 excluded)
  nominal paths: shortcut vertices and 100-sample retime, as in Section 3.4
  durations: Eq 20 per waypoint segment, from the shortcut vertices
  velocity limits QDOT_MAX (Table 3.5); acceleration limits A_MAX = 2 * QDOT_MAX (tau = 0.5 s)
  braking: A_BRAKE = A_MAX; stopping half-width = gamma * qdot^2 / (2 * A_BRAKE)
  check: clearance > 0 at all 64 vertices of each sample's stopping box
  filter only: no replanning

Run from the project root:
    PYTHONPATH="python;bindings_build" python tools/braking_sweep.py
"""
import csv
import itertools
import pathlib

import numpy as np
import puma_core as pc
from puma_sim.scene import PLAN_MARGIN, inflate_scene, load_scene

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENE = ROOT / "scenes" / "boss_scene_cluttered.yaml"
OUT = ROOT / "results_3_6_3_sweep.csv"
HOME = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
PICK = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])
SEEDS = [1, 2, 4, 5, 6, 7, 8, 9, 10]
GAMMAS = [1.00, 1.25, 1.50, 2.00, 3.00]
MAX_ITER = 20000
N_SEG = 100

QDOT_MAX = np.array([1.433, 0.927, 2.123, 3.972, 4.199, 3.938])
A_MAX = 2.0 * QDOT_MAX
A_BRAKE = A_MAX
VERTICES = np.array(list(itertools.product([-1.0, 1.0], repeat=6)))

spheres, boxes = inflate_scene(*load_scene(SCENE), PLAN_MARGIN)


def segment_durations(verts):
    """Eq 20 for each waypoint segment: T_m = max over joints of the larger bound."""
    dq = np.abs(np.diff(verts, axis=0))
    t_vel = 15.0 * dq / (8.0 * QDOT_MAX)
    t_acc = np.sqrt(10.0 * dq / (np.sqrt(3.0) * A_MAX))
    return np.maximum(t_vel, t_acc).max(axis=1)


def sample_velocities(verts, seg_T):
    """Joint velocity at each retimed sample. N_SEG samples per segment, shared endpoints counted once."""
    s = np.linspace(0.0, 1.0, N_SEG)
    out = []
    for m in range(len(verts) - 1):
        dq = verts[m + 1] - verts[m]
        dsdt = 30.0 * s**2 * (1.0 - s) ** 2 / seg_T[m]
        vel = dsdt[:, None] * dq[None, :]
        out.append(vel if m == 0 else vel[1:])
    return np.vstack(out)


def joint_length(q):
    return float(np.sum(np.linalg.norm(np.diff(q, axis=0), axis=1)))


def check(q, qd, gamma):
    """Returns (number of samples whose stopping box has a colliding vertex, worst half-width)."""
    half = gamma * qd**2 / (2.0 * A_BRAKE)
    failing = 0
    for k in range(len(q)):
        for vtx in VERTICES:
            if pc.clearance(q[k] + vtx * half[k], spheres, boxes) <= 0.0:
                failing += 1
                break
    return failing, float(half.max())


def main():
    paths = {}
    for seed in SEEDS:
        plan = pc.plan_rrt_connect(HOME, PICK, spheres, boxes, seed=seed, max_iterations=MAX_ITER)
        if not plan["ok"]:
            continue
        verts = np.asarray(pc.shortcut_path(plan["path"], spheres, boxes))
        rt = pc.retime_waypoints(verts, N_SEG, spheres, boxes)
        if rt["ok"]:
            paths[seed] = (verts, np.asarray(rt["q"]))
    print(f"seeds retimed: {len(paths)} of {len(SEEDS)}")

    seed1 = next(iter(paths))
    verts, q = paths[seed1]
    qd = sample_velocities(verts, segment_durations(verts))
    assert len(qd) == len(q), (len(qd), len(q))
    print(f"sanity, seed {seed1}: max |qdot| / qdot_max per joint (expect <= 1, and 1 on a velocity-limited segment):")
    print(np.round(np.abs(qd).max(axis=0) / QDOT_MAX, 3))

    rows = []
    for gamma in GAMMAS:
        for seed, (verts, q) in paths.items():
            seg_T = segment_durations(verts)
            qd = sample_velocities(verts, seg_T)
            failing, worst = check(q, qd, gamma)
            rows.append({"gamma": gamma, "seed": seed, "pass": failing == 0,
                         "failing_samples": failing, "length": joint_length(q),
                         "duration_s": float(seg_T.sum()),
                         "d_min_mm": 1000.0 * min(pc.clearance(x, spheres, boxes) for x in q),
                         "worst_half_rad": worst})

    with OUT.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    print()
    print("gamma  pass/n  length (passing, rad)   duration (s)   d_min (mm, passing)   worst half (rad)")
    for gamma in GAMMAS:
        sub = [r for r in rows if r["gamma"] == gamma]
        ok = [r for r in sub if r["pass"]]
        L = [r["length"] for r in ok]
        D = [r["duration_s"] for r in ok]
        M = [r["d_min_mm"] for r in ok]
        W = max(r["worst_half_rad"] for r in sub)
        fmt = lambda v: f"{np.mean(v):.3f} ± {np.std(v, ddof=1):.3f}" if len(v) > 1 else (f"{v[0]:.3f}" if v else "none")
        print(f"{gamma:<6} {len(ok)}/{len(sub)}   {fmt(L):<22} {fmt(D):<14} {fmt(M):<21} {W:.4f}")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()