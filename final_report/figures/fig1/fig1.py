import matplotlib.pyplot as plt
import numpy as np

years = ['2020', '2021', '2022', '2023', '2024', '2025']
econ_loss = [39.962, 5.785, 19.478, 8.679, 91.622, 104.732]
casualties = [1269, 203, 475, 295, 2738, 1295]
flood_casualties = [1020,75,291,74,2546,1048]

plt.rcParams.update({'font.family': 'serif', 'font.size': 10})
fig, ax1 = plt.subplots(figsize=(7.5, 3.8))

# Line for Economic Loss
ax2 = ax1.twinx()
line = ax2.plot(years, econ_loss, color='#d95f02', marker='o', linewidth=2, label='Economic Loss (Trillion VND)')
ax2.set_ylabel('Economic Loss (Trillion VND)', color='#a64800')
ax2.set_ylim(0, max(econ_loss) * 1.2)

# Bar for Casualties
bars = ax1.bar(years, casualties, width=0.45, color='#8da0cb',
               edgecolor='#4a6096', label='Casualties (Persons)')
ax1.set_ylabel('Casualties (Person)', color='#2b3e6b')
ax1.set_ylim(0,max(casualties)*1.2)
ax1.grid(axis='y', linestyle='--', alpha=0.5)

#Inner Bar for Casualties from Natural Disaster
mini_bars = ax1.bar(years, flood_casualties, width=0.45, color= "#E90C0C",
                    edgecolor="#490303", label='Casualties from ND (Person)')
ax1.set_ylim(0,max(flood_casualties)*1.2)

# Combined Legend
lines_1, labels_1 = ax1.get_legend_handles_labels()
lines_2, labels_2 = ax2.get_legend_handles_labels()
ax1.legend(lines_1 + lines_2, labels_1 + labels_2, loc='upper left', frameon=False)

plt.tight_layout()
plt.savefig('disaster_stats_2020_2025.pdf', format='pdf')