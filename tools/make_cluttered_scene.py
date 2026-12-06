"""Add one sphere to the boss scene so the direct HOME->PICK path is blocked.

Writes scenes/boss_scene_cluttered.yaml. boss_scene.yaml is not modified.
Selection rule (fixed before the run): candidate sphere centres on a 5 x 5 x 5 grid
of offsets (-0.2 to +0.2 m, step 0.1 m) around the midpoint of the flange positions,
radius 0.05 m. Scan in grid order. Accept the first candidate for which
  - HOME and PICK are collision-free on the inflated scene, and
  - the direct joint path is blocked on 10% to 90% of 400 samples.
The planner is not used for selection.

Run from the project root:
    PYTHONPATH="python;bindings_build" python tools/make_cluttered_scene.py
"""
import pathlib
import tempfile

import numpy as np
import puma_core as pc
import yaml

from puma_sim.scene import PLAN_MARGIN, inflate_scene, load_scene

ROOT = pathlib.Path(__file__).resolve().parents[1]
SRC = ROOT / "scenes" / "boss_scene.yaml"
OUT = ROOT / "scenes" / "boss_scene_cluttered.yaml"

HOME = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
PICK = np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1])
RADIUS = 0.05
STEPS = [-0.2, -0.1, 0.0, 0.1, 0.2]


def inflated_arrays(obstacles):
    """Write a candidate scene to a temporary file, then load it the way the benchmark does."""
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False, encoding="utf-8") as f:
        yaml.safe_dump({"obstacles": obstacles}, f)
        path = f.name
    try:
        return inflate_scene(*load_scene(pathlib.Path(path)), PLAN_MARGIN)
    finally:
        pathlib.Path(path).unlink()


def blocked_fraction(spheres, boxes):
    ts = np.linspace(0.0, 1.0, 400)
    samples = HOME + ts[:, None] * (PICK - HOME)
    clear = np.array([pc.clearance(q, spheres, boxes) for q in samples])
    return float((clear <= 0.0).mean())


def main():
    base = yaml.safe_load(SRC.read_text(encoding="utf-8"))["obstacles"]
    mid = 0.5 * (pc.forward(HOME)[:3, 3] + pc.forward(PICK)[:3, 3])
    print("flange midpoint (m):", np.round(mid, 4))

    tried = 0
    for dx in STEPS:
        for dy in STEPS:
            for dz in STEPS:
                centre = mid + np.array([dx, dy, dz])
                extra = {"type": "sphere", "center": [float(v) for v in centre], "radius": RADIUS}
                obstacles = base + [extra]
                spheres, boxes = inflated_arrays(obstacles)
                if pc.in_collision(HOME, spheres, boxes) or pc.in_collision(PICK, spheres, boxes):
                    continue
                tried += 1
                frac = blocked_fraction(spheres, boxes)
                if 0.10 <= frac <= 0.90:
                    print(f"accepted offset ({dx:+.1f}, {dy:+.1f}, {dz:+.1f}) m, "
                          f"blocked fraction {frac:.2f}")
                    OUT.write_text(yaml.safe_dump({"obstacles": obstacles}, sort_keys=False),
                                   encoding="utf-8")
                    print(f"wrote {OUT}")
                    print(f"candidates with clear endpoints examined: {tried}")
                    return 0

    print(f"no candidate met the rule; endpoint-clear candidates examined: {tried}")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())