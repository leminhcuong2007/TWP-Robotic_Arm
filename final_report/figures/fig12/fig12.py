import csv
import pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

INCLUDE_FAILED = True

ROOT = pathlib.Path(__file__).resolve().parents[3]
SRC = ROOT / "results_3_4_planning.csv"
OUT = pathlib.Path(__file__).resolve().parent / "fig12.png"
OUT.parent.mkdir(exist_ok=True)

rows = [r for r in csv.DictReader(SRC.open(encoding="utf-8")) if r["planned"] == "True"]
if not INCLUDE_FAILED:
    rows = [r for r in rows if r["retimed"] == "True"]

seed = np.array([int(r["seed"]) for r in rows])
raw = np.array([float(r["raw_len"]) for r in rows])
smooth = np.array([float(r["smooth_len"]) for r in rows])
retimed = np.array([r["retimed"] == "True" for r in rows])


def summary(x):
    return x.mean(), x.std(ddof=1), x.min(), x.max()


basis = "all planned seeds" if INCLUDE_FAILED else "retimed seeds"
print(f"basis: {basis}, n = {len(seed)}")
for name, x in [("raw", raw), ("smoothed", smooth)]:
    m, s, lo, hi = summary(x)
    print(f"{name}: {m:.3f} ± {s:.3f} rad (min {lo:.3f}, max {hi:.3f})")

fig, ax = plt.subplots(figsize=(5.2, 4.2))
bp = ax.boxplot([raw, smooth], positions=[1, 2], widths=0.45,
                showfliers=False, patch_artist=True)
for patch in bp["boxes"]:
    patch.set_facecolor("#dbe7f3")
    patch.set_alpha(0.6)

for s_, r_, m_, ok in zip(seed, raw, smooth, retimed):
    ax.plot([1, 2], [r_, m_], color="gray", lw=0.8, alpha=0.6, zorder=1)
    ax.scatter([1, 2], [r_, m_], s=28, facecolors="black" if ok else "white",
               edgecolors="black", zorder=3)

    # Legend built from existing artists (no extra imports)
h_retimed = ax.scatter([], [], s=28, facecolors="black", edgecolors="black", label="retimed succeeded")
h_failed = ax.scatter([], [], s=28, facecolors="white", edgecolors="black", label="retimed failed")
h_pair = ax.plot([], [], color="gray", lw=0.8, alpha=0.6, label=r"same seed (raw $\rightarrow$ smoothed)")[0]
bp["boxes"][0].set_label("IQR (25th–75th pct)")
bp["medians"][0].set_label("median")

ax.set_xticks([1, 2])
ax.set_xticklabels(["raw", "smoothed"])
ax.set_ylabel(r"joint-space path length $L(\Sigma)$ (rad, $\ell_2$)")
ax.set_ylim(1.0, max(raw.max(), smooth.max()) * 1.06)
ax.grid(True, axis="y", alpha=0.3)
fig.tight_layout()
fig.savefig(OUT, dpi=300)
print("wrote", OUT)