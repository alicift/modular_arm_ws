import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

versions = ['v1\n(lam=0.05,\n3 restart)', 'v2\n(log-map, lam=0.02,\n8 restart)', 'v3\n(adaptive lam,\n15 restart)']
conv = [82.0, 92.0, 100.0]
pos_err = [0.06842, 0.04708, 0.02553]
avg_iter = [27.0, 27.5, 14.9]

fig, axes = plt.subplots(1, 3, figsize=(11, 3.8))

# 1. Yakinsama Orani
bars1 = axes[0].bar(versions, conv, color=['#7f8c8d', '#3498db', '#2ecc71'])
axes[0].axhline(98.0, color='r', linestyle='--', linewidth=1.2, label='Target (98%)')
axes[0].set_ylim(70, 105)
axes[0].set_ylabel('Convergence Rate [%]')
axes[0].set_title('IK Convergence (N=50)')
axes[0].legend(fontsize=8)
axes[0].grid(axis='y', linestyle=':', alpha=0.7)
for b in bars1:
    axes[0].text(b.get_x() + b.get_width()/2, b.get_height() + 1, f'{b.get_height():.1f}%',
                 ha='center', va='bottom', fontsize=8.5, fontweight='bold')

# 2. Ortalama Konum Hatasi
bars2 = axes[1].bar(versions, pos_err, color=['#7f8c8d', '#3498db', '#2ecc71'])
axes[1].set_ylabel('Mean Position Error [mm]')
axes[1].set_title('Mean Position Error')
axes[1].grid(axis='y', linestyle=':', alpha=0.7)
for b in bars2:
    axes[1].text(b.get_x() + b.get_width()/2, b.get_height() + 0.002, f'{b.get_height():.3f}',
                 ha='center', va='bottom', fontsize=8.5, fontweight='bold')

# 3. Ortalama Iterasyon
bars3 = axes[2].bar(versions, avg_iter, color=['#7f8c8d', '#3498db', '#2ecc71'])
axes[2].set_ylabel('Mean Iterations')
axes[2].set_title('Mean Iterations to Converge')
axes[2].grid(axis='y', linestyle=':', alpha=0.7)
for b in bars3:
    axes[2].text(b.get_x() + b.get_width()/2, b.get_height() + 0.6, f'{b.get_height():.1f}',
                 ha='center', va='bottom', fontsize=8.5, fontweight='bold')

plt.tight_layout()
plt.savefig('ik_benchmark_comparison.png', dpi=200)
print('Saved: ik_benchmark_comparison.png')
