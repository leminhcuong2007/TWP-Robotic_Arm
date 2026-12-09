"""Figure for Section 3.5.2: sampling gap versus joint step, boss scene.

Reads results_3_5_2_sweep.csv (written by tools/sample_count_sweep.py).
Plots the mean and the worst-case gap per N_s on log-log axes, with the
1 mm target as a reference line. Writes fig9.png beside this script.

Run from the project root:
    python final_report/figures/fig9/fig9.py
"""
import csv
import pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = pathlib.Path(__file__).resolve().parents[3]
SRC = ROOT / "results_3_5_2_sweep.csv"
OUT = pathlib.Path(__file__).resolve().parent / "fig9.png"
OUT.parent.mkdir(exist_ok=True)

rows = [r for r in csv.DictReader(SRC.open(encoding="utf-8")) if r["gap_mm"] not in ("", "nan")]
ns_values = sorted({int(r["N_s"]) for r in rows})
ns_plot = [ns for ns in ns_values if ns < 1000]

step_mean, step_max, gap_mean, gap_max = [], [], [], []
for ns in ns_plot:
    sub = [r for r in rows if int(r["N_s"]) == ns]
    steps = [float(r["joint_step"]) for r in sub]
    gaps = [float(r["gap_mm"]) for r in sub]
    step_mean.append(np.mean(steps))
    step_max.append(np.max(steps))
    gap_mean.append(np.mean(gaps))
    gap_max.append(np.max(gaps))

fig, ax = plt.subplots(figsize=(6, 4.2))
ax.loglog(step_mean, gap_mean, "o-", label="mean over seeds")
ax.loglog(step_max, gap_max, "s--", label="worst case over seeds")
ax.axhline(1.0, color="gray", linestyle=":", label="target margin 1 mm")
for ns, x, y in zip(ns_values, step_mean, gap_mean):
    ax.annotate(f"$N_s={ns}$",(x, y),textcoords="offset points",
        xytext=(-4, -3),ha="right",va="top",fontsize=7)
ax.set_xlabel(r"max inter-sample joint step $\Delta q_{\mathrm{step}}$ ($\times 10^{-2}$ rad, $\ell_\infty$)")
ax.set_ylabel(r"sampling gap $\Delta d_{\mathrm{gap}}$ (mm)")

ax.invert_xaxis()
left, right = ax.get_xlim()
ax.set_xlim(left * 1.25, right)

ax.set_xticks([0.06, 0.04, 0.02, 0.01, 0.005, 0.002])
ax.set_xticklabels(["6", "4", "2", "1", "0.5", "0.2"])
ax.tick_params(axis="x", which="minor", labelbottom=False)
ax.legend(fontsize=8)
fig.tight_layout()
fig.savefig(OUT, dpi=300)
print("wrote", OUT, "for N_s =", ns_values)