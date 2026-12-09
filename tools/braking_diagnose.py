"""Diagnostic for Section 3.6.3: where the stopping-box check fails.

Reports, per seed and gamma = 1.00: whether the box centre clears, the number of failing
vertices per sample, and the largest number of failing vertices on any sample.
Run from the project root:
    PYTHONPATH="python;bindings_build" python tools/braking_diagnose.py
"""
import itertools
import numpy as np
import puma_core as pc
import braking_sweep as bs

VERTICES = np.array(list(itertools.product([-1.0, 1.0], repeat=6)))
GAMMA = 1.00

for seed in bs.SEEDS:
    plan = pc.plan_rrt_connect(bs.HOME, bs.PICK, bs.spheres, bs.boxes, seed=seed,
                               max_iterations=bs.MAX_ITER)
    if not plan["ok"]:
        print(seed, "plan failed"); continue
    verts = np.asarray(pc.shortcut_path(plan["path"], bs.spheres, bs.boxes))
    q = np.asarray(pc.retime_waypoints(verts, bs.N_SEG, bs.spheres, bs.boxes)["q"])
    qd = bs.sample_velocities(verts, bs.segment_durations(verts))
    half = GAMMA * qd**2 / (2.0 * bs.A_BRAKE)
    centre_bad = 0
    fail_counts = []
    for k in range(len(q)):
        if pc.clearance(q[k], bs.spheres, bs.boxes) <= 0.0:
            centre_bad += 1
        n = sum(pc.clearance(q[k] + v * half[k], bs.spheres, bs.boxes) <= 0.0 for v in VERTICES)
        fail_counts.append(n)
    print(f"seed {seed}: centre-failing samples {centre_bad}, "
          f"samples with any vertex failing {sum(c > 0 for c in fail_counts)}, "
          f"max failing vertices on one sample {max(fail_counts)} of 64")