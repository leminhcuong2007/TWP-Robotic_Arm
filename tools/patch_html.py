"""Patch the two entries that changes 1 and 2 affect in puma_model.html.

Usage:  python tools/patch_html.py puma_model.html puma_model_patched.html
Edits only the DATA JSON. The rest of the file is copied byte for byte.
"""
import json
import sys
import pathlib

src, dst = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
with src.open(encoding="utf-8", newline="") as f:
    txt = f.read()

key = "const DATA = "
start = txt.index(key) + len(key)
data, length = json.JSONDecoder().raw_decode(txt[start:])
parts = {p["name"]: p for p in data["parts"]}


def set_entry(name, edits):
    local = parts[name]["local"]
    for (r, c), (old, new) in edits.items():
        assert abs(local[r][c] - old) < 1e-9, (
            f"{name}[{r}][{c}] is {local[r][c]}, expected {old}. Already patched?")
        local[r][c] = new


# Change 2: CONNECTOR r 25 mm -> 50 mm (unit cylinder scaled by r in x and z).
set_entry("joint3/connector", {(0, 0): (0.025, 0.05), (2, 2): (0.025, 0.05)})

# Change 1: hand_local = _trans_xyz([cube / 2, 0, 0]), with cube = 7.5 mm.
set_entry("joint7/hand", {(0, 3): (-0.04375, 0.00375)})

out = txt[:start] + json.dumps(data) + txt[start + length:]
with dst.open("w", encoding="utf-8", newline="") as f:
    f.write(out)
print("wrote", dst)