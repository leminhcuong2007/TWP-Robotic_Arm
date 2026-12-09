import csv
import pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = pathlib.Path(__file__).resolve().parents[3]
SRC = ROOT / "results_3_6_3_threshold.csv"
OUT = pathlib.Path(__file__).resolve().parent / "fig10.png"
OUT.parent.mkdir(exist_ok=True)

rows = list(csv.DictReader(SRC.open(encoding="utf-8")))
seeds = [int(r["seed"]) for r in rows]
gamma = np.array([float(r["gamma_star"]) for r in rows])
median = float(np.median(gamma))

# Sort descending while keeping each seed paired with its gamma_star
order = np.argsort(gamma)[::-1]
seeds = [seeds[i] for i in order]
gamma = gamma[order]

fig, (ax_top, ax_bot) = plt.subplots(
    2, 1, sharex=True, figsize=(6, 4.2),
    gridspec_kw={"height_ratios": [1, 4.5], "hspace": 0.08},
)

# Top panel: nominal gamma = 1.00 reference line
ax_top.bar([str(s) for s in seeds], gamma, color="steelblue", zorder=3)
line_nom = ax_top.axhline(1.00, color="firebrick", linestyle="--", lw=1.4, zorder=4,
                          label=r"nominal $\gamma = 1.00$ (no path reaches it)")
ax_top.set_yscale("log")
ax_top.set_ylim(0.88, 1.15)
ax_top.set_yticks([1.00])
ax_top.set_yticklabels(["1.00"])
ax_top.tick_params(axis="y", which="minor", labelleft=False, left=False)
ax_top.spines["bottom"].set_visible(False)
ax_top.tick_params(axis="x", which="both", bottom=False)
ax_top.grid(True, axis="y", alpha=0.3, zorder=0)

# Bottom panel: logarithmic scale across the measured bars
bars = ax_bot.bar([str(s) for s in seeds], gamma, color="steelblue", zorder=3)
line_med = ax_bot.axhline(median, color="gray", linestyle=":", lw=1.3, zorder=4,
                          label=f"median $\\gamma^* = {median:.3f}$")
ax_bot.set_yscale("log")
ax_bot.set_ylim(0.005, 0.32)
yticks = [0.2, 0.1, 0.05, 0.02, 0.01]
ax_bot.set_yticks(yticks)
ax_bot.set_yticklabels([f"{y:g}" for y in yticks])
ax_bot.tick_params(axis="y", which="minor", labelleft=False)
ax_bot.spines["top"].set_visible(False)
ax_bot.grid(True, axis="y", alpha=0.3, zorder=0)

for b, g in zip(bars, gamma):
    ax_bot.annotate(f"{g:.3f}", (b.get_x() + b.get_width() / 2, g),
                    textcoords="offset points", xytext=(0, 3), ha="center", va="bottom", fontsize=7)

ax_bot.legend([line_nom, line_med], [line_nom.get_label(), line_med.get_label()],
              fontsize=8, loc="upper right")

# Diagonal "//" axis-break marks
d = 0.012
kwargs = dict(color="k", clip_on=False, lw=1.0)
ax_top.plot((-d, +d), (-d * 4.5, +d * 4.5), transform=ax_top.transAxes, **kwargs)
ax_top.plot((1 - d, 1 + d), (-d * 4.5, +d * 4.5), transform=ax_top.transAxes, **kwargs)
ax_bot.plot((-d, +d), (1 - d, 1 + d), transform=ax_bot.transAxes, **kwargs)
ax_bot.plot((1 - d, 1 + d), (1 - d, 1 + d), transform=ax_bot.transAxes, **kwargs)

ax_bot.set_xlabel(r"seed (ordered by descending $\gamma^*$)")
fig.supylabel(r"largest passing inflation factor $\gamma^*$", fontsize=10)
fig.subplots_adjust(left=0.13, right=0.97, top=0.95, bottom=0.12)
fig.savefig(OUT, dpi=300)
print("wrote", OUT)