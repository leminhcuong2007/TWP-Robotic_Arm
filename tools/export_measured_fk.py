import pathlib, sys
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
from puma_sim.viewer import forward_joint_frames

rng = np.random.default_rng(0)
Q = rng.uniform(-np.pi, np.pi, size=(500, 6))
rows = [np.concatenate([q, forward_joint_frames(q)["joint7"].ravel()]) for q in Q]
header = "q1,q2,q3,q4,q5,q6," + ",".join(f"T{r}{c}" for r in range(4) for c in range(4))
np.savetxt(ROOT / "tests/data/measured_fk.csv", np.array(rows),
           delimiter=",", fmt="%.12f", header=header, comments="")
print("wrote tests/data/measured_fk.csv")