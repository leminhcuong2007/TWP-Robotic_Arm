import matplotlib.pyplot as plt
import numpy as np

# 1. DISCRETE STRUCTURAL COUNTS ONLY (2020–2025)
categories = [
    'Houses Collapsed / Damaged',
    'Schools Damaged',
    'Bridges & Culverts Damaged',
    'Medical Facilities Damaged'
]
counts = [3150392, 12828, 6676, 1950]
unit_label = 'Cumulative Affected Structures (2020–2025, Log Scale)'

# Sort ascending so the largest bar sits at the top
sorted_idx = np.argsort(counts)
categories = [categories[i] for i in sorted_idx]
counts = [counts[i] for i in sorted_idx]

# 2. STYLING FOR ACADEMIC THESIS (IEEE / WORD)
plt.rcParams.update({
    'font.family': 'serif',
    'font.serif': ['Times New Roman', 'DejaVu Serif'],
    'font.size': 10
})

fig, ax = plt.subplots(figsize=(7.5, 3.2))

colors = ['#386cb0' if 'Houses' in c else '#8da0cb' for c in categories]
bars = ax.barh(categories, counts, height=0.52, color=colors, edgecolor='#2b3e6b', linewidth=0.8)

# 3. LOGARITHMIC SCALE TO RESOLVE 3 ORDERS OF MAGNITUDE
ax.set_xscale('log')
ax.set_xlim(100, max(counts) * 12)  # Starts at 10^2 so 1,950 has a substantial bar width

# 4. EXACT INTEGER LABELS (Multiplicative offset for log axis)
for bar, val in zip(bars, counts):
    ax.text(
        val * 1.25,
        bar.get_y() + bar.get_height() / 2,
        f'{val:,}',
        va='center',
        ha='left',
        fontsize=9,
        color='#1a1a1a'
    )

ax.set_xlabel(unit_label, fontsize=10, labelpad=6)
ax.grid(axis='x', which='major', linestyle='--', alpha=0.5)
ax.set_axisbelow(True)
ax.spines['top'].set_visible(False)
ax.spines['right'].set_visible(False)

plt.tight_layout()
plt.savefig('structural_damage_2020_2025.png', dpi=300)
plt.savefig('structural_damage_2020_2025.pdf', format='pdf')
print("Saved structural_damage_2020_2025.png and .pdf")