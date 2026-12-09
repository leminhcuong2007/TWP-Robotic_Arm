import pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle

OUT = pathlib.Path(__file__).resolve().parent / "fig17b.png"
OUT.parent.mkdir(exist_ok=True)

q0 = np.array([2.4, 2.1])
dq1 = 1.45   # \Delta q_{1,stop} = \gamma \dot{q}_1^2 / (2 a_{1,brake})
dq2 = 0.90   # \Delta q_{2,stop} = \gamma \dot{q}_2^2 / (2 a_{2,brake})

fig, ax = plt.subplots(figsize=(6.2, 4.4))

# Inflated stopping hyper-rectangle B_stop(q, \dot{q})
ax.add_patch(Rectangle((q0[0] - dq1, q0[1] - dq2), 2.0 * dq1, 2.0 * dq2,
                       facecolor="#6fa8dc", edgecolor="#1f4e78", lw=1.6, alpha=0.30, zorder=2))
ax.add_patch(Rectangle((q0[0] - dq1, q0[1] - dq2), 2.0 * dq1, 2.0 * dq2,
                       facecolor="none", edgecolor="#1f4e78", lw=1.6, zorder=3))

# Nearby joint-space obstacle region \mathcal{C}_{obs} outside B_stop(q, \dot{q})
obs_x = np.linspace(3.55, 4.75, 120)
obs_y = 3.18 + 0.55 * (obs_x - 4.15)**2
obs_poly = np.vstack([np.column_stack([obs_x, obs_y]), [4.75, 4.0], [3.55, 4.0]])
ax.add_patch(Polygon(obs_poly, closed=True, facecolor="#b8bec6", edgecolor="black", lw=1.1, alpha=0.85, zorder=2))
ax.text(4.22, 3.66, r"$\mathcal{C}_{\mathrm{obs}}$", fontsize=10.5, fontweight="bold", ha="center", va="center", zorder=4)

# Dashed center crosshairs through q
ax.plot([q0[0] - dq1, q0[0] + dq1], [q0[1], q0[1]], color="#1f4e78", ls="--", lw=1.0, alpha=0.75, zorder=3)
ax.plot([q0[0], q0[0]], [q0[1] - dq2, q0[1] + dq2], color="#1f4e78", ls="--", lw=1.0, alpha=0.75, zorder=3)

# Center state q and velocity vector \dot{q}
ax.scatter(*q0, color="#1f77b4", edgecolor="black", s=52, zorder=5)
ax.text(q0[0] - 0.12, q0[1] - 0.14, r"$q = (q_1, q_2)$", fontsize=9.2, ha="right", va="top", zorder=6)

v_tip = q0 + np.array([0.85, 0.52])
ax.annotate("", xy=v_tip, xytext=q0,
            arrowprops=dict(arrowstyle="-|>,head_length=0.55,head_width=0.32", color="#d62728", lw=2.0), zorder=5)
ax.text(v_tip[0] + 0.06, v_tip[1] + 0.04, r"$\dot{q}$",
        fontsize=10.5, color="#d62728", fontweight="bold", ha="left", va="bottom", zorder=6)

# Horizontal half-width dimension arrow: \Delta q_{1,stop}
y_dim1 = q0[1] - dq2 - 0.24
ax.plot([q0[0], q0[0]], [q0[1] - dq2, y_dim1 - 0.06], color="#333333", ls=":", lw=0.9)
ax.plot([q0[0] + dq1, q0[0] + dq1], [q0[1] - dq2, y_dim1 - 0.06], color="#333333", ls=":", lw=0.9)
ax.annotate("", xy=(q0[0] + dq1, y_dim1), xytext=(q0[0], y_dim1),
            arrowprops=dict(arrowstyle="<->", color="black", lw=1.2))
ax.text(q0[0] + 0.5 * dq1, y_dim1 - 0.10,
        r"$\Delta q_{1,\mathrm{stop}} = \frac{\gamma \dot{q}_1^2}{2 a_{1,\mathrm{brake}}}$",
        fontsize=9.2, ha="center", va="top")

# Vertical half-width dimension arrow: \Delta q_{2,stop}
x_dim2 = q0[0] - dq1 - 0.24
ax.plot([q0[0] - dq1, x_dim2 - 0.06], [q0[1], q0[1]], color="#333333", ls=":", lw=0.9)
ax.plot([q0[0] - dq1, x_dim2 - 0.06], [q0[1] + dq2, q0[1] + dq2], color="#333333", ls=":", lw=0.9)
ax.annotate("", xy=(x_dim2, q0[1] + dq2), xytext=(x_dim2, q0[1]),
            arrowprops=dict(arrowstyle="<->", color="black", lw=1.2))
ax.text(x_dim2 - 0.08, q0[1] + 0.5 * dq2,
        r"$\Delta q_{2,\mathrm{stop}} = \frac{\gamma \dot{q}_2^2}{2 a_{2,\mathrm{brake}}}$",
        fontsize=9.2, ha="right", va="center")

# Box label inside upper-left corner
ax.text(q0[0] - dq1 + 0.12, q0[1] + dq2 - 0.12,
        r"$B_{\mathrm{stop}}(q, \dot{q}) \subset \mathcal{C}_{\mathrm{free}}$",
        fontsize=9.6, color="#1f4e78", fontweight="bold", ha="left", va="top")

ax.set_xlim(-0.55, 4.75)
ax.set_ylim(0.35, 3.85)
ax.set_xlabel(r"joint coordinate $q_1$", fontsize=10)
ax.set_ylabel(r"joint coordinate $q_2$", fontsize=10)
ax.set_xticks([])
ax.set_yticks([])
ax.set_aspect("equal")

fig.tight_layout(pad=0.35)
fig.savefig(OUT, dpi=300)
print("wrote", OUT)