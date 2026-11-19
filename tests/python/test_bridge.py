"""Checks the puma_core bridge against the measured-arm reference CSV."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "bindings_build"))  # where puma_core.pyd is copied
import puma_core as pc  # noqa: E402

ref = np.loadtxt(ROOT / "tests" / "data" / "measured_fk.csv", delimiter=",", skiprows=1)

# 1. Forward kinematics matches the measured reference.
fk_err = max(np.abs(pc.forward(row[:6]) - row[6:].reshape(4, 4)).max() for row in ref)
print(f"forward max error: {fk_err:.3e}")
assert fk_err < 1e-9, "FK mismatch"

# 2. Numerical IK: targets are poses inside the joint limits, solved from a nearby seed.
#    A solution with different joints but the same pose is accepted.
lim = pc.joint_limits()                      # (6, 2): [min, max] per joint, in rad
rng = np.random.default_rng(0)
ik_bad = 0
ik_none = 0
for _ in range(300):
    q_true = lim[:, 0] + rng.uniform(0.0, 1.0, 6) * (lim[:, 1] - lim[:, 0])
    T = pc.forward(q_true)
    seed = np.clip(q_true + rng.normal(0.0, 0.05, 6), lim[:, 0], lim[:, 1])
    sol = pc.ik_numeric(T, seed)
    if sol is None:
        ik_none += 1
    elif np.abs(pc.forward(sol) - T).max() > 1e-6:
        ik_bad += 1
print(f"numerical IK: no solution {ik_none}, bad pose {ik_bad} (of 300)")
assert ik_bad == 0, "numerical IK returned a bad solution"

# 3. Layout check: position column T03, T13, T23 is CSV columns 9, 13, 17.
T = pc.forward(ref[250, :6])
assert np.allclose(T[:3, 3], ref[250, [9, 13, 17]]), "transform layout mismatch"

print("ALL PASS")
