import ast
import pathlib
import sys

p = pathlib.Path("python/puma_sim/viewer.py")
src = p.read_text(encoding="utf-8")
tree = ast.parse(src)

CONSTS = {
    "MM", "BASE_DISK", "LOWER_BODY", "UPPER_RING", "LINK2_ORIGIN_Z", "LINK2_PART1", "LINK2_PART2",
    "LINK2_PART3", "PART3_CENTER_XZ", "JOINT3_ORIGIN_Z", "PLATE", "PLATE_SPACING", "CONNECTOR",
    "JOINT4_ORIGIN_IN_J3", "JOINT4_PIVOT", "JOINT4_THICKNESS", "JOINT4_HOLE", "JOINT4_TRAPEZOID",
    "JOINT5_ORIGIN_IN_J4", "JOINT5_AXES", "JOINT5_CONNECTOR", "JOINT5_CUT_HALF", "JOINT5_BLOCK_X",
    "JOINT5_SHAPE2_HALF_Y", "JOINT5_HALF_Z", "JOINT5_PART3_R", "JOINT5_BORE_R", "JOINT5_PART3_CX",
    "JOINT6_ORIGIN_IN_J5", "JOINT7_ORIGIN_IN_J6",
}
FUNCS = {"_rot_x", "_rot_y", "_rot_z", "_trans_z", "_trans_xyz", "_pivot_rot_y",
         "forward_joint_frames", "_joint4_outline"}

drop, hits = set(), 0
for node in tree.body:
    if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id in CONSTS for t in node.targets):
        drop.update(range(node.lineno, node.end_lineno + 1))
        hits += 1
    elif isinstance(node, ast.FunctionDef) and node.name in FUNCS:
        drop.update(range(node.lineno, node.end_lineno + 1))
        hits += 1

out = []
for i, line in enumerate(src.splitlines(keepends=True), start=1):
    if i in drop:
        continue
    out.append(line)
    if line.startswith("from .scene import load_scene"):
        out.append("from .parts import *  # noqa: F401,F403  shared arm geometry\n")
        out.append("from .parts import (_rot_x, _rot_y, _rot_z, _trans_z, _trans_xyz, _pivot_rot_y,\n"
                   "                    _joint4_outline, forward_joint_frames)\n")

if hits != len(CONSTS) + len(FUNCS):
    sys.exit(f"expected {len(CONSTS) + len(FUNCS)} definitions, found {hits}. viewer.py not changed.")
p.write_text("".join(out), encoding="utf-8")
print(f"viewer.py now imports the shared geometry ({hits} definitions removed)")