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
    rows = load_rows('coop_metrics.csv')
    errs = [float(r['place_err_mm']) for r in rows]
    oks = [r['success'] == '1' for r in rows]
    rolls = [float(r['max_roll_deg']) for r in rows]
    lifts = [float(r['lift_rise_mm']) for r in rows]
    lbls = ['R1\n(direct\nhome)' if not ok else f'R{i+1}\n(Retract\nUp)' for i, ok in enumerate(oks)]
    cols = ['#dc2626' if not ok else '#16a34a' for ok in oks]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.2, 4.6))
    x = np.arange(len(rows))
    b1 = ax1.bar(x, errs, color=cols, edgecolor='#1e293b', width=0.58)
    ax1.axhline(12.0, color='#b91c1c', ls='--', lw=1.3, label='Tolerance (12.0 mm)')
    for b, e in zip(b1, errs):
        ax1.text(b.get_x() + b.get_width() / 2, e + 1.8, f'{e:.2f}', ha='center', va='bottom', fontsize=8.5, fontweight='bold')
    ax1.set_xticks(x); ax1.set_xticklabels(lbls, fontsize=8.5)
    ax1.set_ylabel('Placement Error (mm)'); ax1.set_title('Cooperative Transport Error (All Runs)')
    ax1.set_ylim(0, max(errs) * 1.18); ax1.grid(axis='y', ls='--', alpha=0.4); ax1.legend(fontsize=8.5)
    idx = [i for i, ok in enumerate(oks) if ok]
    px = np.arange(len(idx))
    pe, pr, pl = [errs[i] for i in idx], [rolls[i] for i in idx], [lifts[i] for i in idx]
    b2 = ax2.bar(px, pe, color='#16a34a', edgecolor='#14532d', width=0.5)
    for b, e, r, lf in zip(b2, pe, pr, pl):
        ax2.text(b.get_x() + b.get_width() / 2, e + 0.008, f'{e:.2f} mm\nroll {r:.2f} deg\nlift {lf:.1f}', ha='center', va='bottom', fontsize=7.8)
    ax2.set_xticks(px); ax2.set_xticklabels([f'Run {i+1}' for i in idx], fontsize=9)
    ax2.set_ylabel('Placement Error (mm)'); ax2.set_title(f'Post-Fix Repeatability (Zoomed, n={len(idx)})')
    ax2.set_ylim(0, max(pe) * 1.65 if pe else 1.0); ax2.grid(axis='y', ls='--', alpha=0.4)
    fig.tight_layout(); out = D / 'coop_performance.png'
    fig.savefig(out, dpi=300, bbox_inches='tight'); plt.close(fig); print('Saved:', out)

if __name__ == '__main__':
    plot_closed_loop()
    plot_coop()
