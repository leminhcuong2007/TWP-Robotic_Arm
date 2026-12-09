"""Section 3.5: sampling-gap densification on the boss scene, HOME start.

Basis (fixed before the run, date: [fill in]):
  start HOME = [0, pi/2, -pi/2, 0, 0, 0]; PICK = [0.2, 1.0, -0.8, 0.3, 0.5, 0.1]
  scene scenes/boss_scene_cluttered.yaml, PLAN_MARGIN = 0.005 m
  seeds 1..10; retimed set must equal Section 3.4 (seed 3 excluded)
  d_discrete: min clearance over the 100-samples-per-segment retime
  d_dense:    min clearance over the union of the 100 and 1000 grids (gap >= 0 by construction)
  gap = d_discrete - d_dense; penetration if d_dense <= 0 or the 1000 retime is rejected

Run from the project root:
    PYTHONPATH="python;bindings_build" python tools/sampling_gap.py
"""
import csv
import pathlib

import numpy as np
import puma_core as pc
from puma_sim.scene import PLAN_MARGIN, inflate_scene, load_scene

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENE = ROOT / "scenes" / "boss_scene_cluttered.yaml"
PRIOR = ROOT / "results_3_4_planning.csv"
OUT = ROOT / "results_3_5_gap.csv"
HOME = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
PICK = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])
MAX_ITER = 20000
N_NOM, N_DENSE = 100, 1000

spheres, boxes = inflate_scene(*load_scene(SCENE), PLAN_MARGIN)


def clear_all(q):
    return np.array([pc.clearance(x, spheres, boxes) for x in q])


def stats(v):
    v = np.asarray(v, dtype=float)
    if v.size == 0:
        return float("nan"), float("nan"), float("nan"), float("nan")
    sd = v.std(ddof=1) if v.size > 1 else float("nan")
    return v.mean(), sd, v.min(), v.max()


def main():
    prior = {int(r["seed"]): r["retimed"] == "True"
             for r in csv.DictReader(PRIOR.open(encoding="utf-8"))}
    prior_seed1 = next(float(r["min_clear_mm"]) for r in csv.DictReader(PRIOR.open(encoding="utf-8"))
                       if r["seed"] == "1")
    rows = []
    for seed in range(1, 11):
        row = {"seed": seed}
        plan = pc.plan_rrt_connect(HOME, PICK, spheres, boxes, seed=seed, max_iterations=MAX_ITER)
        row["planned"] = plan["ok"]
        if not plan["ok"]:
            rows.append(row)
            continue
        v = np.asarray(pc.shortcut_path(plan["path"], spheres, boxes))
        r100 = pc.retime_waypoints(v, N_NOM, spheres, boxes)
        row["retimed_100"] = bool(r100["ok"])
        row["prior_retimed"] = prior.get(seed, False)
        if not r100["ok"]:
            row["reason"] = r100["reason"]
            rows.append(row)
            continue

        c100 = clear_all(np.asarray(r100["q"]))
        i100 = int(c100.argmin())
        d_disc = float(c100[i100])

        r1000 = pc.retime_waypoints(v, N_DENSE, spheres, boxes)
        row["dense_ok"] = bool(r1000["ok"])
        if r1000["ok"]:
            c1000 = clear_all(np.asarray(r1000["q"]))
            d_fine = float(c1000.min())
            d_dense = min(d_disc, d_fine)
            grid = "nominal" if d_disc <= d_fine else "dense"
        else:
            d_dense = float("nan")
            grid = "dense rejected"

        row.update(
            d_disc_mm=1000.0 * d_disc,
            d_dense_mm=1000.0 * d_dense,
            gap_mm=1000.0 * (d_disc - d_dense),
            pen=(not r1000["ok"]) or d_dense <= 0.0,
            grid_of_min=grid,
            seg_nom=i100 // (N_NOM - 1),
            step_nom=i100 % (N_NOM - 1),
        )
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

    retimed = [r for r in rows if r.get("retimed_100")]
    match = all(r["retimed_100"] == r["prior_retimed"] for r in rows if r.get("planned"))
    print(f"retimed set matches Section 3.4: {match}")
    if not match:
        print("STOP: the retimed set differs. Nothing below is usable.")
        return
    seed1 = next(r["d_disc_mm"] for r in rows if r["seed"] == 1)
    print(f"seed 1 nominal d_discrete = {seed1:.3f} mm (Section 3.4 CSV: {prior_seed1:.3f} mm)")

    dense = [r for r in retimed if r["dense_ok"]]
    m, s, lo, hi = stats([r["d_disc_mm"] for r in retimed])
    print(f"nominal d_discrete: {m:.3f} ± {s:.3f} mm (min {lo:.3f}), n={len(retimed)}")
    m, s, lo, hi = stats([r["d_dense_mm"] for r in dense])
    print(f"dense d_dense:      {m:.3f} ± {s:.3f} mm (min {lo:.3f}), n={len(dense)}")
    m, s, lo, hi = stats([r["gap_mm"] for r in dense])
    worst = max(dense, key=lambda r: r["gap_mm"])
    print(f"gap:                {m:.3f} ± {s:.3f} mm (max {hi:.3f} on seed {worst['seed']})")
    pen = sum(bool(r["pen"]) for r in retimed)
    print(f"penetration (d_dense <= 0 or dense rejected): {pen} of {len(retimed)}")
    print(f"grid of minimum: {[ (r['seed'], r['grid_of_min']) for r in retimed ]}")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()