import pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon

OUT = pathlib.Path(__file__).resolve().parent / "fig17a.png"
OUT.parent.mkdir(exist_ok=True)


def capsule_poly(a, b, r, n_arc=40):
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    v = b - a
    ang = np.arctan2(v[1], v[0])
    t1 = np.linspace(ang + 0.5 * np.pi, ang + 1.5 * np.pi, n_arc)
    t2 = np.linspace(ang - 0.5 * np.pi, ang + 0.5 * np.pi, n_arc)
    arc1 = a + r * np.column_stack([np.cos(t1), np.sin(t1)])
    arc2 = b + r * np.column_stack([np.cos(t2), np.sin(t2)])
    return np.vstack([arc1, arc2])


L = 3.2
r_cap = 0.22
th1 = np.deg2rad(68.0)
th2 = np.deg2rad(16.0)
th_mid = 0.5 * (th1 + th2)
u_rad = np.array([np.cos(th_mid), np.sin(th_mid)])

p1 = np.array([L * np.cos(th1), L * np.sin(th1)])
p2 = np.array([L * np.cos(th2), L * np.sin(th2)])
p_mid = np.array([L * np.cos(th_mid), L * np.sin(th_mid)])
p_chord_mid = 0.5 * (p1 + p2)
d_chord = np.linalg.norm(p_chord_mid)

# Obstacle placed outside the straight chord (d_discrete > 0) but clipped by the curved Cartesian arc
R_obs = 0.58
d_discrete = 0.16
c_obs = (d_chord + r_cap + d_discrete + R_obs) * u_rad

fig, ax = plt.subplots(figsize=(6.4, 4.4))

# Swept capsule fan along linear joint-space chord
ths = np.linspace(th2, th1, 140)
outer_arc = (L + r_cap) * np.column_stack([np.cos(ths), np.sin(ths)])
ax.add_patch(Polygon(np.vstack([[0.0, 0.0], outer_arc]), closed=True,
                     facecolor="#f4cccc", edgecolor="none", alpha=0.42, zorder=1))

# Intermediate link capsule clipping obstacle O_j
ax.add_patch(Polygon(capsule_poly([0, 0], p_mid, r_cap), closed=True,
                     facecolor="#ea9999", edgecolor="#cc0000", ls="--", lw=1.1, alpha=0.48, zorder=2))

# Valid discrete capsules at q(t_n) and q(t_{n+1})
ax.add_patch(Polygon(capsule_poly([0, 0], p1, r_cap), closed=True,
                     facecolor="#6fa8dc", edgecolor="#1f4e78", lw=1.2, alpha=0.38, zorder=3))
ax.add_patch(Polygon(capsule_poly([0, 0], p2, r_cap), closed=True,
                     facecolor="#6fa8dc", edgecolor="#1f4e78", lw=1.2, alpha=0.38, zorder=3))

# Link core segments
ax.plot([0, p1[0]], [0, p1[1]], color="#1f4e78", lw=2.1, zorder=4)
ax.plot([0, p2[0]], [0, p2[1]], color="#1f4e78", lw=2.1, zorder=4)
ax.plot([0, p_mid[0]], [0, p_mid[1]], color="#990000", lw=1.4, ls=":", zorder=4)
ax.scatter([0], [0], color="black", s=45, zorder=6)

# Curved Cartesian tip arc vs. straight chord
tip_arc = L * np.column_stack([np.cos(ths), np.sin(ths)])
ax.plot(tip_arc[:, 0], tip_arc[:, 1], color="#cc0000", lw=2.1, zorder=5, label="curved Cartesian arc")
ax.plot([p1[0], p2[0]], [p1[1], p2[1]], color="#222222", lw=1.5, ls="--", zorder=5, label="straight chord")
ax.scatter([p1[0], p2[0]], [p1[1], p2[1]], color="#1f4e78", edgecolor="black", s=34, zorder=6)

# Obstacle O_j and highlighted inter-sample penetration boundary
ax.add_patch(Circle(c_obs, R_obs, facecolor="#b8bec6", edgecolor="black", lw=1.2, zorder=3))
t_circ = np.linspace(0.0, 2.0 * np.pi, 300)
circ_pts = c_obs + R_obs * np.column_stack([np.cos(t_circ), np.sin(t_circ)])
inside_sweep = np.linalg.norm(circ_pts, axis=1) <= (L + r_cap)
if np.any(inside_sweep):
    ax.plot(circ_pts[inside_sweep, 0], circ_pts[inside_sweep, 1], color="#cc0000", lw=2.4, zorder=5)

# Labels and callouts
ax.text(0.5 * p1[0] - 0.25, 0.5 * p1[1] + 0.10, r"$L_k(q(t_n))$" + "\n(valid)",
        fontsize=8.8, color="#1f4e78", fontweight="bold", ha="right", va="center", zorder=6)
ax.text(p2[0] + 0.05, p2[1] - 0.34, r"$L_k(q(t_{n+1}))$ (valid)",
        fontsize=8.8, color="#1f4e78", fontweight="bold", ha="center", va="top", zorder=6)
ax.text(c_obs[0], c_obs[1], r"$O_j$", fontsize=10.5, fontweight="bold", ha="center", va="center", zorder=6)
ax.text(0.0, -0.22, "joint pivot", fontsize=8.5, ha="center", va="top", zorder=6)

p_outer_chord = (d_chord + r_cap) * u_rad
p_outer_arc = (L + r_cap) * u_rad
p_obs_near = (np.linalg.norm(c_obs) - R_obs) * u_rad

ax.annotate(
    r"$\Delta d_{\mathrm{gap}} > d_{\mathrm{discrete}}$" + "\n(inter-sample clip)",
    xy=0.5 * (p_outer_chord + p_outer_arc),
    xytext=(0.75, 3.38),
    fontsize=8.8,
    color="#990000",
    fontweight="bold",
    arrowprops=dict(arrowstyle="->", color="#990000", lw=1.1, shrinkA=0, shrinkB=2),
    zorder=7,
)
ax.annotate(
    r"$d_{\mathrm{discrete}} > 0$",
    xy=0.5 * (p_outer_chord + p_obs_near),
    xytext=(3.78, 1.85),
    fontsize=8.8,
    color="#222222",
    arrowprops=dict(arrowstyle="->", color="#222222", lw=1.0, shrinkA=0, shrinkB=2),
    zorder=7,
)

ax.set_xlim(-0.65, 4.95)
ax.set_ylim(-0.55, 3.95)
ax.set_aspect("equal")
ax.set_xticks([])
ax.set_yticks([])
for spine in ax.spines.values():
    spine.set_visible(True)
    spine.set_linewidth(1.2)
    spine.set_color("black")
ax.legend(fontsize=8.3, loc="lower right", framealpha=0.92)

fig.tight_layout(pad=0.3)
fig.savefig(OUT, dpi=300)
print("wrote", OUT)