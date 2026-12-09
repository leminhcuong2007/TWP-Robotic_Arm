import pathlib
import numpy as np
import puma_core as pc
from puma_sim.scene import PLAN_MARGIN, inflate_scene, load_scene

SCENE = pathlib.Path("scenes") / "boss_scene_cluttered.yaml"
HOME = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
MARGIN_120 = 0.005  # m, required clearance at eta 1.20
STEPS = np.arange(0.005, 0.1001, 0.005)

spheres, boxes = inflate_scene(*load_scene(SCENE), PLAN_MARGIN)


def clearance_at(q, eta):
    pc.set_envelope_scale(eta)
    try:
        return pc.clearance(q, spheres, boxes)
    finally:
        pc.set_envelope_scale(1.0)


def main():
    print(f"HOME clearance: eta 1.00 = {1000*clearance_at(HOME, 1.0):.3f} mm, "
          f"eta 1.20 = {1000*clearance_at(HOME, 1.2):.3f} mm")
    best = None
    for joint in range(6):
        for sign in (+1.0, -1.0):
            for d in STEPS:
                q = HOME.copy()
                q[joint] += sign * d
                c10 = clearance_at(q, 1.0)
                c12 = clearance_at(q, 1.2)
                if c10 >= 0.0 and c12 >= MARGIN_120:
                    if best is None or d < best[0] - 1e-12:
                        best = (d, joint + 1, sign, q, c10, c12)
                    break  # smallest accepted step for this joint and sign
    if best is None:
        print("No single-joint nudge up to 0.1 rad meets the rule.")
        return
    d, j, sign, q, c10, c12 = best
    print(f"Accepted: joint {j}, offset {sign*d:+.3f} rad")
    print("q_nudged =", np.round(q, 6).tolist())
    print(f"clearance eta 1.00 = {1000*c10:.3f} mm, eta 1.20 = {1000*c12:.3f} mm")
    print(f"clearance of PICK at eta 1.20 = {1000*clearance_at(np.array([0.2,1.0,-0.8,0.3,0.5,0.1]),1.2):.3f} mm")


if __name__ == "__main__":
    main()