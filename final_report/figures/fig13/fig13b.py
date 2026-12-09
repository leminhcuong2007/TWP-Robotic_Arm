import pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = pathlib.Path(__file__).resolve().parents[3]  # for reference; no CSV is read
OUT = pathlib.Path(__file__).resolve().parent / "fig13b.png"
OUT.parent.mkdir(exist_ok=True)

scale = np.array([0.80, 1.00, 1.20])
# Table 3.8 values: (mean, SD, min) in mm
replan = {"mean": [10.755, 9.458, 2.803], "sd": [0.000, 7.634, 1.86], "min": [10.755, 1.169, 0.139]}
iters = ["0 iterations\n(direct path free)", "11.8 ± 12.1\n(searched)", "21.8 ± 18.0\n(searched)"]

fig, ax = plt.subplots(figsize=(4.6, 4.0))

ax.errorbar(scale, replan["mean"], yerr=replan["sd"], fmt="o", capsize=4, color="black",
            label="mean ± SD")
ax.scatter(scale, replan["min"], marker="x", color="firebrick", zorder=3, label="minimum")
ax.axhline(0.0, color="gray", linestyle=":", lw=1)

for x, y_min, t in zip(scale, replan["min"], iters):
    ax.annotate(t, (x, y_min), textcoords="offset points", xytext=(0, -24), ha="center", fontsize=7)

ax.set_xlabel(r"envelope scale $\eta$")
ax.set_ylabel(r"minimum sampled clearance $d_{\mathrm{discrete}}$ (mm)")
ax.set_xticks(scale)
ax.set_xlim(0.72, 1.28)
ax.set_ylim(-5.0, 36.5)
ax.grid(True, axis="y", alpha=0.3)
ax.legend(fontsize=8, loc="upper right")

fig.tight_layout()
fig.savefig(OUT, dpi=300)
print("wrote", OUT)