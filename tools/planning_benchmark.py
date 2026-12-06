"""Planning benchmark on the boss scene: seeds 1 to 10.

Writes results_3_4_planning.csv (one row per seed) and prints the Table 3.3 summary.
Settings (bridge defaults, not varied across seeds):
  steering step 0.1 rad (inf-norm), edge resolution 0.02 rad (inf-norm),
  iteration budget 20000, shortcut 300 attempts with PRNG seed 1, retime 100 samples per segment.

Run from the project root:
    PYTHONPATH="python;bindings_build" python tools/planning_benchmark.py
"""
import csv
import pathlib

import numpy as np
import puma_core as pc

from puma_sim.scene import PLAN_MARGIN, inflate_scene, load_scene

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCENE = ROOT / "scenes" / "boss_scene_cluttered.yaml"
OUT = ROOT / "results_3_4_planning.csv"

HOME = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
PICK = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])
SEEDS = range(1, 11)
MAX_ITER = 20000
N_SEG = 100


def joint_length(q):
    """Euclidean joint-space path length (l2 norm of successive differences)."""
    return float(np.sum(np.linalg.norm(np.diff(q, axis=0), axis=1)))


def flange_length(q):
    """Cartesian path length of the end-effector position, from forward() (tool included)."""
    p = np.array([pc.forward(x)[:3, 3] for x in q])
    return float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)))


def run_seed(seed, spheres, boxes):
    plan = pc.plan_rrt_connect(HOME, PICK, spheres, boxes, seed=seed, max_iterations=MAX_ITER)
    row = {"seed": seed, "planned": plan["ok"], "reason": plan["reason"]}
    if not plan["ok"]:
        return row

    raw = np.asarray(plan["path"])
    verts = np.asarray(pc.shortcut_path(raw, spheres, boxes))
    rt = pc.retime_waypoints(verts, N_SEG, spheres, boxes)

    row.update(
        iterations=plan["iterations"],
        raw_samples=len(raw),
        smooth_vertices=len(verts),
        raw_len=joint_length(raw),
        smooth_len=joint_length(verts),
    )
    row["reduction_pct"] = 100.0 * (row["raw_len"] - row["smooth_len"]) / row["raw_len"]
    row["retimed"] = rt["ok"]
    row["reason"] = rt["reason"]

    if rt["ok"]:
        q = np.asarray(rt["q"])
        clear = np.array([pc.clearance(x, spheres, boxes) for x in q])
        i = int(clear.argmin())
        row.update(
            smooth_samples=len(q),
            retimed_len=joint_length(q),
            length_check=abs(joint_length(q) - row["smooth_len"]),
            flange_len=flange_length(q),
            min_clear_mm=1000.0 * clear[i],
            min_clear_sample=i,
            min_clear_segment=i // (N_SEG - 1),
            min_clear_step=i % (N_SEG - 1),
        )
    return row


def stats(values):
    v = np.asarray(values, dtype=float)
    sd = v.std(ddof=1) if len(v) > 1 else float("nan")
    return v.mean(), sd, v.min(), v.max()


def summarise(key, subset):
    vals = [r[key] for r in subset if key in r]
    if not vals:
        return "n/a"
    m, sd, lo, hi = stats(vals)
    return f"{m:.4g} ± {sd:.3g} (min {lo:.4g}, max {hi:.4g})"


def main():
    spheres, boxes = inflate_scene(*load_scene(SCENE), PLAN_MARGIN)
    rows = [run_seed(s, spheres, boxes) for s in SEEDS]

    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    with OUT.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)

    planned = [r for r in rows if r["planned"]]
    retimed = [r for r in planned if r.get("retimed")]
    print(f"planning success: {len(planned)} / {len(rows)}")
    print(f"retimed and collision-free: {len(retimed)} / {len(planned)}")
    failed = [r["seed"] for r in rows if not r["planned"]]
    if failed:
        print(f"failed seeds: {failed}")
    print()

    report = [
        ("iterations", "RRT-Connect iterations", planned),
        ("raw_samples", "Raw samples at dq", planned),
        ("smooth_vertices", "Smoothed vertices", planned),
        ("smooth_samples", "Smoothed samples (retimed)", retimed),
        ("raw_len", "Raw joint path length (rad)", planned),
        ("smooth_len", "Smoothed joint path length (rad)", planned),
        ("reduction_pct", "Reduction from shortcutting (%)", planned),
        ("flange_len", "Flange path length (m)", retimed),
        ("min_clear_mm", "Min sampled clearance (mm)", retimed),
    ]
    for key, label, subset in report:
        print(f"{label:<32} {summarise(key, subset)}")

    check = max((r["length_check"] for r in retimed), default=float("nan"))
    print(f"\nmax |retimed length - smoothed length| = {check:.2e} rad")

    seed1 = next((r for r in rows if r["seed"] == 1 and "min_clear_mm" in r), None)
    if seed1:
        print(f"seed 1 min clearance = {seed1['min_clear_mm']:.2f} mm "
              "(compare 2.25 mm from check_export_clearance.py)")
    print(f"\nwrote {OUT}")


if __name__ == "__main__":
    main()