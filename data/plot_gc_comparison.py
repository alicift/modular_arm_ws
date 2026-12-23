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

joints, rmse_off, tau_off = load('gc_test_gc_off.csv')
_, rmse_on, tau_on = load('gc_test_gc_on.csv')

x = np.arange(len(joints))
w = 0.36

fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.2))

axes[0].bar(x - w/2, rmse_off, w, label='PD Only (gc_off)', color='#e74c3c')
axes[0].bar(x + w/2, rmse_on, w, label='PD + Gravity Comp. (gc_on)', color='#2ecc71')
axes[0].set_xticks(x)
axes[0].set_xticklabels(joints, rotation=25, ha='right', fontsize=8.5)
axes[0].set_ylabel('Tracking RMSE [rad]')
axes[0].set_title('1.5 kg Payload: PD vs PD + Gravity Comp. (RMSE)')
axes[0].legend()
axes[0].grid(axis='y', linestyle=':', alpha=0.7)

axes[1].bar(x - w/2, tau_off, w, label='PD Only (gc_off)', color='#e74c3c')
axes[1].bar(x + w/2, tau_on, w, label='PD + Gravity Comp. (gc_on)', color='#2ecc71')
axes[1].axhline(35.0, color='k', linestyle='--', linewidth=1.0, label='Saturation (35 Nm)')
axes[1].set_xticks(x)
axes[1].set_xticklabels(joints, rotation=25, ha='right', fontsize=8.5)
axes[1].set_ylabel('Max |Torque| [N·m]')
axes[1].set_title('1.5 kg Payload: Peak Torque & Saturation')
axes[1].legend(fontsize=8)
axes[1].grid(axis='y', linestyle=':', alpha=0.7)

plt.tight_layout()
plt.savefig('gc_comparison.png', dpi=200)
print('Saved: gc_comparison.png')
