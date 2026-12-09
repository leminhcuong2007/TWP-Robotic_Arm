"""Capsule figure with true radii (metres), for Section 2.4.

Draws each link capsule as its exact surface: points within r of the core segment.
Output: figures/capsules_home.png. Run from the project root:
    PYTHONPATH="python;bindings_build" python tools/render_capsules.py
"""
import pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import puma_core as pc

ROOT = pathlib.Path(__file__).resolve().parents[1]
OUT = ROOT / "figures" / "capsules_home.png"
OUT.parent.mkdir(exist_ok=True)
Q = np.array([0.0, np.pi / 2, -np.pi / 2, 0.0, 0.0, 0.0])
RADII = [0.08, 0.06, 0.06, 0.05, 0.04, 0.04]   # LINK_RADII, metres

def capsule_surface(a, b, r, n=24, m=12):
    """Surface of the capsule with core segment a-b and radius r."""
    axis = (b - a) / np.linalg.norm(b - a) if np.linalg.norm(b - a) > 1e-12 else np.array([0, 0, 1.0])
    u = np.cross(axis, [1, 0, 0] if abs(axis[0]) < 0.9 else [0, 1, 0]); u /= np.linalg.norm(u)
    w = np.cross(axis, u)
    th = np.linspace(0, 2 * np.pi, n)
    ph = np.linspace(0, np.pi / 2, m)
    X, Y, Z = [], [], []
    for end, sign in ((a, -1), (b, +1)):
        for p in ph:
            ring = np.cos(p) * r * (np.outer(np.cos(th), u) + np.outer(np.sin(th), w))
            ring += np.sin(p) * r * sign * axis
            pts = end + ring
            X.append(pts[:, 0]); Y.append(pts[:, 1]); Z.append(pts[:, 2])
    ring = (np.outer(np.cos(th), u) + np.outer(np.sin(th), w)) * r
    for s in (0, 1):
        pts = (a + s * (b - a)) + ring
        X.append(pts[:, 0]); Y.append(pts[:, 1]); Z.append(pts[:, 2])
    return np.array(X), np.array(Y), np.array(Z)

caps = pc.link_capsules(Q)
fig = plt.figure(figsize=(7, 7))
ax = fig.add_subplot(projection="3d")
colors = plt.cm.tab10(np.arange(6))
for k, r in enumerate(RADII):
    X, Y, Z = capsule_surface(caps[k, 0], caps[k, 1], r)
    ax.plot_surface(X, Y, Z, color=colors[k], alpha=0.5, linewidth=0, shade=True)
ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.set_zlabel("z (m)")
ax.set_box_aspect((1, 1, 1))
fig.savefig(OUT, dpi=300, bbox_inches="tight")
print("wrote", OUT)