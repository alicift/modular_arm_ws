import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

gains = [0.1, 0.5, 1.0]
rmse = {
    'shoulder_yaw':   [0.01463, 0.00135, 0.00005],
    'shoulder_pitch': [0.01755, 0.00162, 0.00006],
    'elbow_pitch':    [0.02341, 0.00216, 0.00008],
    'wrist_pitch':    [0.00878, 0.00081, 0.00003],
}

fig, ax = plt.subplots(figsize=(7.2, 4.4))
for joint, vals in rmse.items():
    ax.plot(gains, vals, marker='o', linewidth=2, label=joint)

ax.axhline(0.015, color='r', linestyle='--', linewidth=1.2, label='Target (0.015 rad)')
ax.set_yscale('log')
ax.set_xticks(gains)
ax.set_xticklabels(['0.1\n(default)', '0.5', '1.0'])
ax.set_xlabel('position_proportional_gain')
ax.set_ylabel('Joint Tracking RMSE [rad] (log scale)')
ax.set_title('4-DoF Tracking RMSE vs. Proportional Gain (0 kg payload)')
ax.grid(True, which='both', linestyle=':', alpha=0.7)
ax.legend(fontsize=8.5)
plt.tight_layout()
plt.savefig('gain_rmse_comparison.png', dpi=200)
print('Saved: gain_rmse_comparison.png')
