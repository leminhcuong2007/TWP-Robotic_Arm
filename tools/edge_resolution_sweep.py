"""Section 3.5.2, sweep 2: edge-checking resolution on the boss scene, HOME start.

Basis (fixed before the run, date: [fill in]):
  start HOME, PICK; scene scenes/boss_scene_cluttered.yaml, PLAN_MARGIN = 0.005 m
  seeds 1, 2, 4, 5, 6, 7, 8, 9, 10 (seed 3 excluded, as in Section 3.4)
  dq in {0.005, 0.01, 0.02, 0.05} rad (inf-norm), applied to the planner's edge check
    AND the shortcut chord check (requires the edge_step binding)
  step 0.1 rad, max_iterations 20000
  retime N_s = 100; evaluate on the union of the 100 and 1000 grids (as in 3.5.1)
  reference per seed: dq = 0.005
  loss(dq) = d_dense(0.005) - d_dense(dq), in mm; positive means the coarser check lost clearance
  penetration(dq): 1000 retime rejected, or d_dense <= 0
  check: dq = 0.02 must reproduce Section 3.4 (seed 1 nominal d_discrete = 5.123 mm)

Run from the project root:
    PYTHONPATH="python;bindings_build" python tools/edge_resolution_sweep.py
"""
import csv
import pathlib

import numpy as np
import puma_core as pc
from puma_sim.scene import PLAN_MARGIN, inflate_scene, load_scene

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENE = ROOT / "scenes" / "boss_scene_cluttered.yaml"
OUT = ROOT / "results_3_5_2_edge.csv"
HOME = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
PICK = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])
SEEDS = [1, 2, 4, 5, 6, 7, 8, 9, 10]
DQS = [0.005, 0.01, 0.02, 0.05]
REF_DQ = 0.005
N_NOM, N_DENSE = 100, 1000
MAX_ITER = 20000

spheres, boxes = inflate_scene(*load_scene(SCENE), PLAN_MARGIN)


def clear_min(q):
    return min(pc.clearance(x, spheres, boxes) for x in q)


def run(seed, dq):
    plan = pc.plan_rrt_connect(HOME, PICK, spheres, boxes, seed=seed,
                               max_iterations=MAX_ITER, edge_step=dq)
    out = {"seed": seed, "dq": dq, "planned": bool(plan["ok"]),
           "iterations": plan["iterations"], "retimed": False,
           "pen": True, "d_nom_mm": float("nan"), "d_dense_mm": float("nan"), "reason": ""}
    if not plan["ok"]:
        out["reason"] = plan["reason"]
        return out
    v = np.asarray(pc.shortcut_path(plan["path"], spheres, boxes, dq))
    r100 = pc.retime_waypoints(v, N_NOM, spheres, boxes)
    if not r100["ok"]:
        out["reason"] = r100["reason"]
        return out
    d_nom = clear_min(np.asarray(r100["q"]))
    r1000 = pc.retime_waypoints(v, N_DENSE, spheres, boxes)
    if r1000["ok"]:
        d_dense = min(d_nom, clear_min(np.asarray(r1000["q"])))
    else:
        d_dense = float("nan")
    out.update(retimed=True, d_nom_mm=1000 * d_nom, d_dense_mm=1000 * d_dense,
               pen=(not r1000["ok"]) or d_dense <= 0.0)
    if not r1000["ok"]:
        out["reason"] = "dense retime rejected: " + r1000["reason"]
    return out


def stats(v):
    v = np.asarray(v, dtype=float)
    if v.size == 0:
        return float("nan"), float("nan"), float("nan"), float("nan")
    sd = v.std(ddof=1) if v.size > 1 else float("nan")
    return v.mean(), sd, v.min(), v.max()


def main():
    prior = {int(r["seed"]): r["retimed"] == "True"
             for r in csv.DictReader((ROOT / "results_3_4_planning.csv").open(encoding="utf-8"))}
    rows = [run(s, dq) for dq in DQS for s in SEEDS]

    ref = {r["seed"]: r for r in rows if r["dq"] == REF_DQ}
    for r in rows:
        base = ref[r["seed"]]
        r["loss_mm"] = (base["d_dense_mm"] - r["d_dense_mm"]
                        if base["retimed"] and r["retimed"] else float("nan"))

    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    with OUT.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)

    s2 = [r for r in rows if r["dq"] == 0.02]
    same = all(r["retimed"] == prior.get(r["seed"], False) for r in s2)
    seed1 = next(r["d_nom_mm"] for r in s2 if r["seed"] == 1)
    print(f"check dq=0.02 retimed set matches Section 3.4: {same}")
    print(f"check dq=0.02 seed 1 nominal d_discrete = {seed1:.3f} mm (Section 3.4: 5.123 mm)")
    print()
    print("dq (rad)  planned  retimed  penetrating  loss mm mean ± sd (max, seed)")
    for dq in DQS:
        sub = [r for r in rows if r["dq"] == dq]
        planned = sum(r["planned"] for r in sub)
        retimed = sum(r["retimed"] for r in sub)
        pen = sum(bool(r["pen"]) for r in sub)
        losses = [r["loss_mm"] for r in sub if not np.isnan(r["loss_mm"])]
        m, sd, _, mx = stats(losses)
        if losses:
            worst = max((r for r in sub if not np.isnan(r["loss_mm"])), key=lambda r: r["loss_mm"])
            tail = f"({mx:.3f}, seed {worst['seed']})"
        else:
            tail = "(no pair)"
        print(f"{dq:<9} {planned}/9      {retimed}/9      {pen}/9          "
              f"{m:.3f} ± {sd:.3f} {tail}")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()