import csv
import pathlib
import numpy as np
import puma_core as pc
from puma_sim.scene import PLAN_MARGIN, inflate_scene, load_scene

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENE = ROOT / "scenes" / "boss_scene_cluttered.yaml"
OUT = ROOT / "results_3_7_2.csv"
HOME = np.array([0.0, np.pi/2, -np.pi/2 - 0.065, 0.0, 0.0, 0.0])
PICK = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])
SEEDS = range(1, 11)
MAX_ITER = 20000
N_SEG = 100
ETA = 1.20

spheres, boxes = inflate_scene(*load_scene(SCENE), PLAN_MARGIN)


def joint_length(q):
    return float(np.sum(np.linalg.norm(np.diff(np.asarray(q), axis=0), axis=1)))


def min_clear_mm(q, eta):
    pc.set_envelope_scale(eta)
    try:
        return 1000.0 * min(pc.clearance(x, spheres, boxes) for x in q)
    finally:
        pc.set_envelope_scale(1.0)


def plan_at(seed, eta):
    if eta != 1.0:
        pc.set_envelope_scale(eta)
        try:
            start_clear = pc.clearance(HOME, spheres, boxes)
        finally:
            pc.set_envelope_scale(1.0)
        if start_clear <= 0.0:
            return {"seed": seed, "eta": eta, "planned": False, "iterations": 0,
                    "retimed": False, "reason": "start in collision", "q": None}
    pc.set_envelope_scale(eta)
    try:
        plan = pc.plan_rrt_connect(HOME, PICK, spheres, boxes, seed=seed, max_iterations=MAX_ITER)
        out = {"seed": seed, "eta": eta, "planned": plan["ok"], "iterations": plan["iterations"],
               "retimed": False, "reason": "", "q": None}
        if not plan["ok"]:
            out["reason"] = plan["reason"]
            return out
        verts = np.asarray(pc.shortcut_path(plan["path"], spheres, boxes))
        rt = pc.retime_waypoints(verts, N_SEG, spheres, boxes)
        out.update(retimed=rt["ok"], reason=rt["reason"], smooth_len=joint_length(verts))
        if rt["ok"]:
            out["q"] = np.asarray(rt["q"])
        return out
    finally:
        pc.set_envelope_scale(1.0)


def stats(v):
    v = np.asarray(v, dtype=float)
    if v.size == 0:
        return float("nan"), float("nan"), float("nan"), float("nan")
    sd = v.std(ddof=1) if v.size > 1 else float("nan")
    return v.mean(), sd, v.min(), v.max()

def main():
    nominal = {s: plan_at(s, 1.0) for s in SEEDS}
    paired = [s for s in SEEDS if nominal[s]["retimed"]]
    replan = {s: plan_at(s, ETA) for s in SEEDS}

    rows = []
    for s in SEEDS:
        n, r = nominal[s], replan[s]
        row = {"seed": s, "nominal_planned": n["planned"], "nominal_retimed": n["retimed"],
               "nominal_iterations": n["iterations"],
               "nominal_len": n.get("smooth_len", ""),
               "nominal_min_mm_eta1": "", "fixed_min_mm_eta080": "",
               "eta080_planned": r["planned"], "eta080_retimed": r["retimed"],
               "eta080_iterations": r["iterations"], "eta080_len": r.get("smooth_len", ""),
               "eta080_min_mm": "", "eta080_reason": r["reason"]}
        if n["q"] is not None:
            row["nominal_min_mm_eta1"] = min_clear_mm(n["q"], 1.0)
            row["fixed_min_mm_eta080"] = min_clear_mm(n["q"], ETA)
        if r["q"] is not None:
            row["eta080_min_mm"] = min_clear_mm(r["q"], ETA)
        rows.append(row)

    with OUT.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    print("check: nominal seed 1 min clearance (mm) =",
          next(r["nominal_min_mm_eta1"] for r in rows if r["seed"] == 1),
          "(expect 5.12 from results_3_4_planning.csv)")

    m1, s1, n1, _ = stats([r["nominal_min_mm_eta1"] for r in rows if r["seed"] in paired])
    m2, s2, n2, _ = stats([r["fixed_min_mm_eta080"] for r in rows if r["seed"] in paired])
    print(f"Fixed path, nominal: {m1:.3f} ± {s1:.3f} mm (min {n1:.3f})")
    print(f"Fixed path, eta 1.20: {m2:.3f} ± {s2:.3f} mm (min {n2:.3f}) over {len(paired)} seeds")

    ok_s = [s for s in SEEDS if replan[s]["retimed"]]
    print(f"Replanning at eta 1.20: retimed {len(ok_s)}/10; planned "
          f"{sum(replan[s]['planned'] for s in SEEDS)}/10")
    it = [replan[s]["iterations"] for s in SEEDS if replan[s]["planned"]]
    mi, si, _, _ = stats(it)
    print(f"Planned seeds at eta {ETA}: {len(it)}/10")
    if ok_s:
        lo_mean, lo_sd, _, _ = stats([replan[s]["smooth_len"] for s in ok_s])
        lnom, _, _, _ = stats([nominal[s]["smooth_len"] for s in paired])
        print(f"Iterations (planned seeds): {mi:.1f} ± {si:.1f}")
        print(f"Smoothed length eta {ETA}: {lo_mean:.3f} ± {lo_sd:.3f} rad")
        print(f"Nominal mean length, same {len(paired)} seeds: {lnom:.3f} rad")
        print(f"Change: {100 * (lo_mean - lnom) / lnom:+.2f}%")
    else:
        print("No seed retimed: replanning statistics are not defined.")


if __name__ == "__main__":
    main()