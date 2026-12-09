"""Section 3.5.2, sweep 1: trajectory evaluation spacing on the boss scene, HOME start.

Basis (fixed before the run, date: [fill in]):
  start HOME, PICK; scene scenes/boss_scene_cluttered.yaml, PLAN_MARGIN = 0.005 m
  nine retimed seeds of Section 3.4 (seed 3 excluded)
  planner step 0.1 rad (inf-norm), edge_step 0.02 rad, max_iterations 20000
  sample counts N_s in {25, 50, 100, 200, 500, 1000}
  reference per seed: minimum over the N_s = 1000 retime
  gap(N_s) = d_min(N_s) - d_ref ; penetration(N_s) if d_min(N_s) <= 0 < d_ref, or retime rejected
  joint step(N_s) = max over segments and samples of the infinity-norm change
Run from the project root:
    PYTHONPATH="python;bindings_build" python tools/sample_count_sweep.py
"""
import csv
import pathlib

import numpy as np
import puma_core as pc
from puma_sim.scene import PLAN_MARGIN, inflate_scene, load_scene

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENE = ROOT / "scenes" / "boss_scene_cluttered.yaml"
OUT = ROOT / "results_3_5_2_sweep.csv"
HOME = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
PICK = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])
SEEDS = [1, 2, 4, 5, 6, 7, 8, 9, 10]
NS = [25, 50, 100, 200, 500, 1000]
MAX_ITER = 20000

spheres, boxes = inflate_scene(*load_scene(SCENE), PLAN_MARGIN)


def d_min(q):
    return min(pc.clearance(x, spheres, boxes) for x in q)


def joint_step(q):
    q = np.asarray(q)
    return float(np.abs(np.diff(q, axis=0)).max())


def stats(v):
    v = np.asarray(v, dtype=float)
    if v.size == 0:
        return float("nan"), float("nan"), float("nan"), float("nan")
    sd = v.std(ddof=1) if v.size > 1 else float("nan")
    return v.mean(), sd, v.min(), v.max()


def main():
    # Plan once per seed, then retime the same shortcut path at every N_s.
    paths = {}
    for seed in SEEDS:
        plan = pc.plan_rrt_connect(HOME, PICK, spheres, boxes, seed=seed, max_iterations=MAX_ITER)
        assert plan["ok"], f"seed {seed} did not plan; the set must match Section 3.4"
        paths[seed] = np.asarray(pc.shortcut_path(plan["path"], spheres, boxes))

    rows = []
    for seed in SEEDS:
        v = paths[seed]
        ref_rt = pc.retime_waypoints(v, 1000, spheres, boxes)
        d_ref = d_min(ref_rt["q"]) if ref_rt["ok"] else float("nan")
        for ns in NS:
            rt = pc.retime_waypoints(v, ns, spheres, boxes)
            row = {"seed": seed, "N_s": ns, "retimed": bool(rt["ok"]), "d_ref_mm": 1000 * d_ref}
            if rt["ok"]:
                q = np.asarray(rt["q"])
                d = d_min(q)
                row.update(d_min_mm=1000 * d, gap_mm=1000 * (d - d_ref),
                           joint_step=joint_step(q),
                           pen=(d <= 0.0 < d_ref) if np.isfinite(d_ref) else False)
            else:
                row.update(d_min_mm="", gap_mm="", joint_step="", pen=True, reason=rt["reason"])
            rows.append(row)

    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    with OUT.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)

    print("N_s  joint_step(rad) min..max   gap mm mean±sd (max)   penetrating seeds")
    for ns in NS:
        sub = [r for r in rows if r["N_s"] == ns]
        steps = [r["joint_step"] for r in sub if r["joint_step"] != ""]
        gaps = [r["gap_mm"] for r in sub if r["gap_mm"] != ""]
        pens = sum(bool(r["pen"]) for r in sub)
        gm, gs, _, gx = stats(gaps)
        if steps:
            print(f"{ns:>4}  {min(steps):.4f} .. {max(steps):.4f}   "
                  f"{gm:.3f} ± {gs:.3f} ({gx:.3f})   {pens}/{len(sub)}")
        else:
            print(f"{ns:>4}  no retimed trajectory   {pens}/{len(sub)}")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()