import pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = pathlib.Path(__file__).resolve().parent / "fig16.png"
OUT.parent.mkdir(exist_ok=True)

s = np.linspace(0.0, 1.0, 600)

# Normalized rest-to-rest quintic polynomial and its first two time derivatives
q_norm = 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5
v_norm = 30.0 * s**2 * (1.0 - s)**2
a_norm = 60.0 * s * (1.0 - s) * (1.0 - 2.0 * s)

# Analytical extrema locations and normalized magnitudes
s_v_peak = 0.5
v_peak = 15.0 / 8.0

s_a_pos = 0.5 * (1.0 - 1.0 / np.sqrt(3.0))
s_a_neg = 0.5 * (1.0 + 1.0 / np.sqrt(3.0))
a_peak = 10.0 / np.sqrt(3.0)

fig, ax = plt.subplots(figsize=(6.4, 4.4))

# Faint dashed reference lines only for peak velocity, peak acceleration, and lowest acceleration
ax.axhline(v_peak, color="#2ca02c", ls="--", lw=1.0, alpha=0.35, zorder=1)
ax.axhline(a_peak, color="#d62728", ls="--", lw=1.0, alpha=0.35, zorder=1)
ax.axhline(-a_peak, color="#d62728", ls="--", lw=1.0, alpha=0.35, zorder=1)

# Simultaneous position, velocity, and acceleration curves
ax.plot(s, q_norm, color="#1f77b4", lw=2.2,
        label=r"normalized position $\frac{q(s) - q_0}{\Delta q}$", zorder=3)
ax.plot(s, v_norm, color="#2ca02c", lw=2.2,
        label=r"normalized velocity $\frac{\dot{q}(s)}{\Delta q / T_m}$", zorder=3)
ax.plot(s, a_norm, color="#d62728", lw=2.2,
        label=r"normalized acceleration $\frac{\ddot{q}(s)}{\Delta q / T_m^2}$", zorder=3)

# Extrema markers
ax.scatter([s_v_peak], [v_peak], color="#2ca02c", edgecolor="black", linewidth=0.7, s=36, zorder=4)
ax.scatter([s_a_pos, s_a_neg], [a_peak, -a_peak], color="#d62728", edgecolor="black", linewidth=0.7, s=36, zorder=4)

ax.set_xlim(0.0, 1.0)
ax.set_ylim(-6.8, 6.8)
ax.set_xlabel(r"normalized time $s = \tau / T_m \in [0, 1]$", fontsize=10)
ax.set_ylabel("normalized profile value", fontsize=10)

ax.set_yticks([-a_peak, 0.0, v_peak, a_peak])
ax.set_yticklabels([r"$-\frac{10}{\sqrt{3}}$", "0", r"$\frac{15}{8}$", r"$+\frac{10}{\sqrt{3}}$"])

ax.set_xticks([0.0, s_a_pos, 0.5, s_a_neg, 1.0])
ax.set_xticklabels([
    "0",
    r"$\frac{1}{2}\left(1 - \frac{1}{\sqrt{3}}\right)$",
    "0.5",
    r"$\frac{1}{2}\left(1 + \frac{1}{\sqrt{3}}\right)$",
    "1",
])

ax.grid(False)
ax.legend(fontsize=8.5, loc="upper right", framealpha=0.92)

fig.tight_layout()
fig.savefig(OUT, dpi=300)
print("wrote", OUT)