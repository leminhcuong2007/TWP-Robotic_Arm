"""Independent check of the three-pose Cartesian demo: FK checkpoints,
joint continuity, and exact IK branch switches."""
import pathlib, sys
ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "bindings_build")]
import numpy as np
import puma_core as pc

poses = {
    "home":  np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0]),
    "pick":  np.array([0.2, 1.0, -0.8, 0.3, 0.5, 0.1]),
    "place": np.array([-0.4, 0.9, -0.6, 0.2, 0.4, -0.2]),
}
legs = [("home", "pick"), ("pick", "place"), ("place", "home")]

max_fk_err, max_step_all, failures, switches = 0.0, 0.0, 0, 0
for a, b in legs:
    target = pc.forward(poses[b])
    line = pc.cartesian_line(poses[a], target, 200, 0.2)
    if not line["ok"]:
        print(f"{a} -> {b}: FAILED ({line['reason']} at step {line['fail_step']})")
        failures += 1
        continue
    q = np.asarray(line["q"])
    start_err = np.abs(pc.forward(q[0]) - pc.forward(poses[a])).max()
    end_err = np.abs(pc.forward(q[-1]) - target).max()
    steps = np.abs(np.diff(q, axis=0)).max(axis=1)
    max_fk_err = max(max_fk_err, start_err, end_err)
    max_step_all = max(max_step_all, steps.max())
    switches += line["branch_switches"]
    print(f"{a} -> {b}: {len(q)} samples, endpoint err {end_err:.1e}, "
          f"largest step {steps.max():.3f} rad, branch switches {line['branch_switches']}")

print(f"\nmax FK error:          {max_fk_err:.3e}  (need < 1e-9)")
print(f"largest joint step:    {max_step_all:.3f} rad  (flip if near 0.2)")
print(f"branch switches:       {switches}  (need 0)")
print(f"failed legs:           {failures}")
ok = max_fk_err < 1e-9 and failures == 0 and max_step_all < 0.2 and switches == 0
print("PASS" if ok else "FAIL")
