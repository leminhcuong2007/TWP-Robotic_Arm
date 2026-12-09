import pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = pathlib.Path(__file__).resolve().parents[3] 
OUT = pathlib.Path(__file__).resolve().parent / "fig13a.png"
OUT.parent.mkdir(exist_ok=True)

scale = np.array([0.80, 1.00, 1.20])
# Table 3.8 values: (mean, SD, min) in mm
fixed = {"mean": [27.594, 9.458, 0.076], "sd": [6.788, 7.634, 0.188], "min": [19.570, 1.169, 0.000]}

fig, ax = plt.subplots(figsize=(4.6, 4.0))

ax.errorbar(scale, fixed["mean"], yerr=fixed["sd"], fmt="o", capsize=4, color="black",
            label="mean ± SD")
ax.scatter(scale, fixed["min"], marker="x", color="firebrick", zorder=3, label="minimum")
ax.axhline(0.0, color="gray", linestyle=":", lw=1)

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