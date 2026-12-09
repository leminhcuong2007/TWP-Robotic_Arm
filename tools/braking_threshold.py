"""Section 3.6.3: per-seed braking threshold gamma* on the nominal boss-scene paths.

Design (fixed before the run, date: [fill in]):
  paths: shortcut vertices and 100-sample retime, as in Section 3.4; seeds 1,2,4..10
  check: clearance > 0 at all 64 vertices of each sample's stopping box, A_BRAKE = A_MAX
  gamma* = largest gamma in [0.001, 1.00] for which the check passes, by bisection to 0.001
  limiting sample: the first sample where a vertex fails at gamma* + 0.001
Run from the project root:
    PYTHONPATH="python;bindings_build" python tools/braking_threshold.py
"""
import csv
import pathlib
import numpy as np
import puma_core as pc
import braking_sweep as bs

ROOT = pathlib.Path(__file__).resolve().parents[1]
OUT = ROOT / "results_3_6_3_threshold.csv"
LO, HI, TOL = 0.001, 1.00, 0.001


def passes(q, qd, gamma):
    half = gamma * qd**2 / (2.0 * bs.A_BRAKE)
    for k in range(len(q)):
        for v in bs.VERTICES:
            if pc.clearance(q[k] + v * half[k], bs.spheres, bs.boxes) <= 0.0:
                return False, k
    return True, None


def threshold(q, qd):
    lo, hi = LO, HI
    ok, _ = passes(q, qd, lo)
    if not ok:
        return 0.0, None
    ok, _ = passes(q, qd, hi)
    if ok:
        return hi, None
    while hi - lo > TOL:
        mid = 0.5 * (lo + hi)
        ok, _ = passes(q, qd, mid)
        if ok:
            lo = mid
        else:
            hi = mid
    _, k = passes(q, qd, hi)
    return lo, k


def main():
    rows = []
    for seed in bs.SEEDS:
        plan = pc.plan_rrt_connect(bs.HOME, bs.PICK, bs.spheres, bs.boxes, seed=seed,
                                   max_iterations=bs.MAX_ITER)
        if not plan["ok"]:
            continue
        verts = np.asarray(pc.shortcut_path(plan["path"], bs.spheres, bs.boxes))
        rt = pc.retime_waypoints(verts, bs.N_SEG, bs.spheres, bs.boxes)
        if not rt["ok"]:
            continue
        q = np.asarray(rt["q"])
        qd = bs.sample_velocities(verts, bs.segment_durations(verts))
        g_star, k = threshold(q, qd)
        clear = pc.clearance(q[k], bs.spheres, bs.boxes) if k is not None else float("nan")
        rows.append({"seed": seed, "gamma_star": g_star, "limiting_sample": k,
                     "clearance_at_limit_mm": 1000 * clear,
                     "length": bs.joint_length(q)})
        print(f"seed {seed}: gamma* = {g_star:.3f}, limiting sample {k}, "
              f"clearance at limit {1000*clear:.3f} mm")

    with OUT.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    g = np.array([r["gamma_star"] for r in rows])
    print()
    print(f"gamma* over {len(g)} seeds: min {g.min():.3f}, median {np.median(g):.3f}, "
          f"max {g.max():.3f}, mean {g.mean():.3f} ± {g.std(ddof=1):.3f}")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()