import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {
        'rmse': np.array([float(r['rmse_rad']) for r in rows]),
        'max_e': np.array([float(r['max_err_rad']) for r in rows]),
        'rtf': np.array([float(r['rtf']) for r in rows]),
    }

d4 = load('results_4dof.csv')
d6 = load('results_6dof.csv')

fig, axes = plt.subplots(1, 3, figsize=(10.5, 3.6))
labels = ['4-DoF', '6-DoF']
colors = ['#3498db', '#2ecc71']

# 1. Mean RMSE
means = [d4['rmse'].mean(), d6['rmse'].mean()]
stds = [d4['rmse'].std(), d6['rmse'].std()]
axes[0].bar(labels, means, yerr=stds, capsize=5, color=colors)
axes[0].set_ylabel('RMSE [rad]')
axes[0].set_title('Tracking RMSE (N=10)')
axes[0].grid(axis='y', linestyle=':', alpha=0.7)

# 2. Max |e|
means = [d4['max_e'].mean(), d6['max_e'].mean()]
stds = [d4['max_e'].std(), d6['max_e'].std()]
axes[1].bar(labels, means, yerr=stds, capsize=5, color=colors)
axes[1].set_ylabel('max |e| [rad]')
axes[1].set_title('Max Tracking Error (N=10)')
axes[1].grid(axis='y', linestyle=':', alpha=0.7)

# 3. RTF
means = [d4['rtf'].mean(), d6['rtf'].mean()]
stds = [d4['rtf'].std(), d6['rtf'].std()]
axes[2].bar(labels, means, yerr=stds, capsize=5, color=colors)
axes[2].axhline(0.90, color='r', linestyle='--', linewidth=1.2, label='Target (0.90)')
axes[2].set_ylim(0.85, 1.03)
axes[2].set_ylabel('RTF')
axes[2].set_title('Real-Time Factor (N=10)')
axes[2].legend(fontsize=8)
axes[2].grid(axis='y', linestyle=':', alpha=0.7)

plt.tight_layout()
plt.savefig('benchmark_4v6_comparison.png', dpi=200)
print('Saved: benchmark_4v6_comparison.png')
