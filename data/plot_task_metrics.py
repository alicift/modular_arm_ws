#!/usr/bin/env python3
"""Generate closed-loop and cooperative bimanual thesis figures from CSV logs."""
import csv, math
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

D = Path(__file__).resolve().parent

def load_rows(name):
    with (D / name).open(encoding='utf-8', newline='') as f:
        return list(csv.DictReader(f))

def plot_closed_loop():
    rows = load_rows('closed_loop_metrics.csv')
    errs = [float(r['place_err_mm']) for r in rows]
    oks = [r['success'] == '1' for r in rows]
    in_pl = [math.hypot(float(r['pick_x']) - float(r['dst_x']), float(r['pick_y']) - float(r['dst_y'])) < 0.02 for r in rows]
    lbls = [f"R{i+1}\n({'in-pl' if ip else ('fail' if not ok else 'pass')})" for i, (ok, ip) in enumerate(zip(oks, in_pl))]
    cols = ['#64748b' if ip else ('#2563eb' if ok else '#dc2626') for ok, ip in zip(oks, in_pl)]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.8))
    x = np.arange(len(rows))
    bars = ax1.bar(x, errs, color=cols, edgecolor='#1e293b', width=0.6)
    ax1.axhline(12.0, color='#b91c1c', ls='--', lw=1.3, label='Tolerance (12.0 mm)')
    for b, e in zip(bars, errs):
        ax1.text(b.get_x() + b.get_width() / 2, e + 0.5, f'{e:.2f}', ha='center', va='bottom', fontsize=8.5, fontweight='bold')
    ax1.set_xticks(x); ax1.set_xticklabels(lbls, fontsize=8.5)
    ax1.set_ylabel('Placement Error (mm)'); ax1.set_title('Closed-Loop Pick-and-Place Error (box_L)')
    ax1.set_ylim(0, max(errs) * 1.18); ax1.grid(axis='y', ls='--', alpha=0.4); ax1.legend(fontsize=8.5)
    dx = [(float(r['final_x']) - float(r['dst_x'])) * 1000.0 for r in rows]
    dy = [(float(r['final_y']) - float(r['dst_y'])) * 1000.0 for r in rows]
    th = np.linspace(0, 2 * np.pi, 200)
    ax2.plot(12.0 * np.cos(th), 12.0 * np.sin(th), 'r--', lw=1.2, label='12 mm circle')
    ax2.axhline(0, color='#94a3b8', lw=0.7); ax2.axvline(0, color='#94a3b8', lw=0.7)
    ax2.scatter(dx, dy, c=cols, s=75, edgecolors='#0f172a', zorder=4)
    offs = [(5, -2), (6, 6), (-18, -10), (6, 2), (5, 5), (6, -10)]
    for i, (px, py) in enumerate(zip(dx, dy)):
        ax2.annotate(f'R{i+1}', (px, py), xytext=(offs[i] if i < len(offs) else (5, 4)), textcoords='offset points', fontsize=8)
    ax2.set_aspect('equal', adjustable='box'); ax2.set_xlim(-22, 22); ax2.set_ylim(-24, 16)
    ax2.set_xlabel('X Error (mm)'); ax2.set_ylabel('Y Error (mm)')
    ax2.set_title('Final Placement Offset vs Target (0.30, -0.18 m)')
    ax2.grid(ls='--', alpha=0.4); ax2.legend(fontsize=8.5, loc='upper right')
    fig.tight_layout(); out = D / 'closed_loop_accuracy.png'
    fig.savefig(out, dpi=300, bbox_inches='tight'); plt.close(fig); print('Saved:', out)

def plot_coop():
    v1 = load_rows('coop_metrics_v1.csv') if (D / 'coop_metrics_v1.csv').exists() else []
    pre = [r for r in v1 if r['success'] == '0'][:1]
    v2 = load_rows('coop_metrics.csv')
    all_r = pre + v2
    lbls = (['v1\npre-fix'] if pre else []) + [f'T{i+1}' for i in range(len(v2))]
    errs = [float(r['place_err_mm']) for r in all_r]
    cols = ['#dc2626' if r['success'] == '0' else '#16a34a' for r in all_r]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.2, 4.6))
    x = np.arange(len(all_r))
    b1 = ax1.bar(x, errs, color=cols, edgecolor='#1e293b', width=0.62)
    ax1.axhline(12.0, color='#b91c1c', ls='--', lw=1.3, label='Tolerance (12.0 mm)')
    for b, e in zip(b1, errs):
        ax1.text(b.get_x() + b.get_width()/2, e + 1.4, f'{e:.2f}', ha='center', va='bottom', fontsize=7.5)
    ax1.set_xticks(x); ax1.set_xticklabels(lbls, fontsize=8)
    ax1.set_ylabel('Placement Error (mm)'); ax1.set_title('Cooperative Transport Error (v1 Pre-Fix vs v2)')
    ax1.set_ylim(0, max(errs) * 1.18 if errs else 1.0); ax1.grid(axis='y', ls='--', alpha=0.4); ax1.legend(fontsize=8.5)
    pe = [float(r['place_err_mm']) for r in v2]
    pr = max((float(r['max_roll_deg']) for r in v2), default=0.0)
    pp = max((float(r['max_pitch_deg']) for r in v2), default=0.0)
    px = np.arange(len(v2))
    ax2.bar(px, pe, color='#16a34a', edgecolor='#14532d', width=0.55)
    ax2.axhline(np.mean(pe) if pe else 0.0, color='#0f766e', ls='--', lw=1.2, label=f'Mean {np.mean(pe) if pe else 0.0:.2f} mm')
    ax2.set_xticks(px); ax2.set_xticklabels([f'T{i+1}' for i in range(len(v2))], fontsize=8)
    ax2.set_ylabel('Placement Error (mm)'); ax2.set_title(f'v2 Repeatability (n={len(v2)}, max roll {pr:.2f}°, pitch {pp:.2f}°)')
    ax2.set_ylim(0, max(pe) * 1.7 if pe else 1.0); ax2.grid(axis='y', ls='--', alpha=0.4); ax2.legend(fontsize=8.5)
    fig.tight_layout(); out = D / 'coop_performance.png'
    fig.savefig(out, dpi=300, bbox_inches='tight'); plt.close(fig); print('Saved:', out)

if __name__ == '__main__':
    plot_closed_loop()
    plot_coop()
