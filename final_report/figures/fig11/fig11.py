import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle, Polygon, Rectangle
from matplotlib.transforms import Affine2D
import pathlib

OUT = pathlib.Path(__file__).resolve().parent / "fig11.png"
OUT.parent.mkdir(exist_ok=True)

# ==========================================
# FIGURE 2.3: Swept-Sphere Capsule & GJK Clearance
# ==========================================
def draw_capsule(ax, a, b, r, facecolor="#cfe2f3", edgecolor="#1f4e78", alpha=0.55, lw=1.6, zorder=2):
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    vec = b - a
    L = np.linalg.norm(vec)
    angle_deg = np.degrees(np.arctan2(vec[1], vec[0]))
    # Stadium shape: FancyBboxPatch with boxstyle="round,pad=r,rounding_size=r" on [0, L] x [0, 0]
    patch = FancyBboxPatch(
        (0.0, 0.0), L, 0.0,
        boxstyle=f"round,pad={r},rounding_size={r}",
        facecolor=facecolor, edgecolor=edgecolor, alpha=alpha, linewidth=lw, zorder=zorder
    )
    trans = Affine2D().rotate_deg(angle_deg).translate(a[0], a[1]) + ax.transData
    patch.set_transform(trans)
    ax.add_patch(patch)

fig, axes = plt.subplots(1, 2, figsize=(9.6, 4.0))

# --- Panel (a): Separated (d > 0) ---
ax = axes[0]
a = np.array([0.8, 0.9])
b = np.array([3.6, 1.5])
r_k = 0.38
draw_capsule(ax, a, b, r_k)

# Core segment S_k(q)
ax.plot([a[0], b[0]], [a[1], b[1]], "k-", lw=2.0, zorder=4, label=r"core segment $S_k(q) = \overline{a_k b_k}$")
ax.plot([a[0], b[0]], [a[1], b[1]], "ko", ms=5, zorder=5)
ax.text(a[0] - 0.12, a[1] - 0.18, r"$a_k(q)$", fontsize=8.5, ha="right")
ax.text(b[0] + 0.10, b[1] - 0.18, r"$b_k(q)$", fontsize=8.5, ha="left")
ax.text(1.55, 1.55, r"$L_k(q) = S_k(q) \oplus \mathcal{B}(0, r_k)$", fontsize=8.5, color="#1f4e78", fontweight="bold")

# Radius callout on left cap
theta_r = np.radians(135)
p_cap = a + r_k * np.array([np.cos(theta_r), np.sin(theta_r)])
ax.annotate("", xy=p_cap, xytext=a, arrowprops=dict(arrowstyle="->", color="#1f4e78", lw=1.2))
ax.text(p_cap[0] - 0.06, p_cap[1] + 0.05, r"$r_k$", fontsize=8.5, color="#1f4e78", ha="right")

# Sphere obstacle O_1 (separated)
c_sph = np.array([2.0, 2.75])
R_sph = 0.48
sph = Circle(c_sph, R_sph, facecolor="#e6b8af", edgecolor="#a61c00", lw=1.5, alpha=0.8, zorder=2)
ax.add_patch(sph)
ax.text(c_sph[0], c_sph[1], r"$O_1$", fontsize=9, ha="center", va="center", color="#660000", fontweight="bold")

# Closest point on segment S_k to c_sph
e = b - a
lam = np.clip(np.dot(c_sph - a, e) / np.dot(e, e), 0.0, 1.0)
u_star = a + lam * e
dir_vec = (c_sph - u_star) / np.linalg.norm(c_sph - u_star)
v_star = c_sph - R_sph * dir_vec
u_cap = u_star + r_k * dir_vec

ax.plot([u_star[0], v_star[0]], [u_star[1], v_star[1]], ":", color="#333333", lw=1.2, zorder=4)
ax.plot([u_star[0], v_star[0]], [u_star[1], v_star[1]], "o", color="#333333", ms=3.5, zorder=5)
# Highlight positive signed clearance d_{k,1} > 0
ax.annotate("", xy=v_star, xytext=u_cap, arrowprops=dict(arrowstyle="<->", color="#0b5394", lw=1.5))
mid_gap = 0.5 * (u_cap + v_star)
ax.text(mid_gap[0] + 0.10, mid_gap[1] - 0.02, r"$d_{k,1}(q) > 0$", fontsize=8.5, color="#0b5394", fontweight="bold")
ax.text(u_star[0] + 0.08, u_star[1] - 0.22, r"$u^*$", fontsize=8)
ax.text(v_star[0] + 0.08, v_star[1] + 0.03, r"$v^*$", fontsize=8)

# Rotated box obstacle O_2 (separated)
box_center = np.array([4.35, 2.55])
w, h, rot = 0.85, 0.65, 25.0
rect = Rectangle((-w/2, -h/2), w, h, facecolor="#fce5cd", edgecolor="#b45f06", lw=1.5, alpha=0.85, zorder=2)
rect.set_transform(Affine2D().rotate_deg(rot).translate(*box_center) + ax.transData)
ax.add_patch(rect)
ax.text(box_center[0], box_center[1], r"$O_2$", fontsize=9, ha="center", va="center", color="#783f04", fontweight="bold")

ax.set_title(r"(a) Separated Configuration ($d_{k,j}(q) = \mathrm{dist}_{\mathrm{GJK}}(S_k, O_j) - r_k > 0$)", fontsize=9.2)
ax.set_xlim(0.0, 5.2)
ax.set_ylim(0.1, 3.6)
ax.set_aspect("equal")
ax.set_xlabel(r"$x$ (workspace)")
ax.set_ylabel(r"$y$ (workspace)")
ax.grid(True, alpha=0.2)

# --- Panel (b): Penetrating (d < 0) ---
ax = axes[1]
draw_capsule(ax, a, b, r_k, facecolor="#f4cccc", edgecolor="#990000", alpha=0.55)
ax.plot([a[0], b[0]], [a[1], b[1]], "k-", lw=2.0, zorder=4)
ax.plot([a[0], b[0]], [a[1], b[1]], "ko", ms=5, zorder=5)
ax.text(a[0] - 0.12, a[1] - 0.18, r"$a_k(q)$", fontsize=8.5, ha="right")
ax.text(b[0] + 0.10, b[1] - 0.18, r"$b_k(q)$", fontsize=8.5, ha="left")

# Overlapping sphere obstacle
c_pen = np.array([2.35, 1.85])
R_pen = 0.52
sph_pen = Circle(c_pen, R_pen, facecolor="#ea9999", edgecolor="#990000", lw=1.6, alpha=0.75, zorder=3)
ax.add_patch(sph_pen)
ax.text(c_pen[0] + 0.18, c_pen[1] + 0.25, r"$O_j$", fontsize=9, color="#660000", fontweight="bold")

lam_p = np.clip(np.dot(c_pen - a, e) / np.dot(e, e), 0.0, 1.0)
u_p = a + lam_p * e
dir_p = (c_pen - u_p) / np.linalg.norm(c_pen - u_p)
v_p = c_pen - R_pen * dir_p

ax.plot([u_p[0], v_p[0]], [u_p[1], v_p[1]], "ko", ms=3.5, zorder=5)
ax.annotate("", xy=v_p, xytext=u_p, arrowprops=dict(arrowstyle="<->", color="#990000", lw=1.6))
ax.text(1.35, 2.35,
        r"$\mathrm{dist}_{\mathrm{GJK}}(S_k, O_j) < r_k$" + "\n" + r"$\Rightarrow d_{k,j}(q) < 0$ (collision)",
        fontsize=8.5, color="#990000", fontweight="bold",
        bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#990000", alpha=0.9))
ax.annotate("", xy=0.5*(u_p + v_p), xytext=(2.05, 2.25),
            arrowprops=dict(arrowstyle="->", color="#990000", lw=1.0, connectionstyle="arc3,rad=-0.15"))

ax.set_title(r"(b) Penetrating Configuration ($d_{k,j}(q) < 0$)", fontsize=9.2)
ax.set_xlim(0.0, 5.2)
ax.set_ylim(0.1, 3.6)
ax.set_aspect("equal")
ax.set_xlabel(r"$x$ (workspace)")
ax.grid(True, alpha=0.2)

fig.tight_layout()
fig.savefig(OUT, dpi=200)
print("Saved fig11.png", OUT)