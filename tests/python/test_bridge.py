"""Checks the puma_core bridge against the Quest 1.1 reference CSV."""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "bindings_build"))  # where puma_core.pyd is copied
import puma_core as pc  # noqa: E402

ref = np.loadtxt(ROOT / "tests" / "data" / "reference_fk.csv", delimiter=",", skiprows=1)

# 1. Forward kinematics matches the reference.
fk_err = max(np.abs(pc.forward(row[:6]) - row[6:].reshape(4, 4)).max() for row in ref)
print(f"forward max error: {fk_err:.3e}")
assert fk_err < 1e-9, "FK mismatch"

# 2. Analytic IK: every returned solution reproduces the target pose.
ik_bad = 0
for row in ref[:300]:
    T = pc.forward(row[:6])
    for q in pc.ik_analytic(T):
        if np.abs(pc.forward(q) - T).max() > 1e-6:
            ik_bad += 1
print(f"analytic IK solutions failing FK: {ik_bad}")
assert ik_bad == 0, "analytic IK returned a bad solution"

# 3. Layout check: position column T03, T13, T23 is CSV columns 9, 13, 17.
T = pc.forward(ref[1000, :6])
assert np.allclose(T[:3, 3], ref[1000, [9, 13, 17]]), "transform layout mismatch"

print("ALL PASS")
