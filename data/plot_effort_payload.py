import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return (
        [r['joint'].replace('_joint', '') for r in rows],
        np.array([float(r['rmse_rad']) for r in rows]),
        np.array([float(r['max_abs_torque_Nm']) for r in rows]),
    )

joints, rmse0, tau0 = load('effort_p00.csv')
_, rmse15, tau15 = load('effort_p15.csv')

x = np.arange(len(joints))
w = 0.36

fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.2))

# 1. RMSE
axes[0].bar(x - w/2, rmse0, w, label='0.0 kg Payload', color='#3498db')
axes[0].bar(x + w/2, rmse15, w, label='1.5 kg Payload', color='#e67e22')
axes[0].set_xticks(x)
axes[0].set_xticklabels(joints, rotation=25, ha='right', fontsize=8.5)
axes[0].set_ylabel('Tracking RMSE [rad]')
axes[0].set_title('Effort Mode: Tracking Error (0.0 vs 1.5 kg)')
axes[0].legend()
axes[0].grid(axis='y', linestyle=':', alpha=0.7)

# 2. Max |Torque|
axes[1].bar(x - w/2, tau0, w, label='0.0 kg Payload', color='#3498db')
axes[1].bar(x + w/2, tau15, w, label='1.5 kg Payload', color='#e67e22')
axes[1].set_xticks(x)
axes[1].set_xticklabels(joints, rotation=25, ha='right', fontsize=8.5)
axes[1].set_ylabel('Max |Torque| [N·m]')
axes[1].set_title('Effort Mode: Peak Joint Torque (0.0 vs 1.5 kg)')
axes[1].legend()
axes[1].grid(axis='y', linestyle=':', alpha=0.7)

plt.tight_layout()
plt.savefig('effort_payload_comparison.png', dpi=200)
print('Saved: effort_payload_comparison.png')
