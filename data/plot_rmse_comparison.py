#!/usr/bin/env python3
"""Compare joint-tracking RMSE between baseline and sim-time-synced mirror CSV logs."""

import csv
import math
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

ARM_JOINTS = [
    ("shoulder_yaw_joint", "Shoulder\nYaw"),
    ("shoulder_pitch_joint", "Shoulder\nPitch"),
    ("elbow_pitch_joint", "Elbow\nPitch"),
    ("wrist_pitch_joint", "Wrist\nPitch"),
    ("wrist_roll_joint", "Wrist\nRoll"),
    ("wrist_yaw_joint", "Wrist\nYaw"),
]
FINGER_JOINTS = [
    ("left_finger_joint", "Left Finger"),
    ("right_finger_joint", "Right Finger"),
]


def load_joint_rmse(csv_path: Path):
    """Return dict of {joint_name: rmse} directly from error columns or cmd/meas pairs."""
    with csv_path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        rows = list(reader)
    if not rows:
        raise ValueError(f"CSV dosyasi bos: {csv_path}")

    cols = set(rows[0].keys())
    rmse = {}
    for jname, _ in ARM_JOINTS + FINGER_JOINTS:
        err_col = next(
            (c for c in (f"{jname}_err", f"err_{jname}", f"{jname}_error") if c in cols),
            None,
        )
        if err_col is not None:
            vals = [float(r[err_col]) for r in rows if r.get(err_col, "") != ""]
        else:
            # cmd / tgt / ref ile meas / act / fb sutun ciftini ara
            c_ref = next(
                (c for c in (f"{jname}_cmd", f"{jname}_tgt", f"{jname}_target", f"l_{jname}", f"cmd_{jname}") if c in cols),
                None,
            )
            c_act = next(
                (c for c in (f"{jname}_meas", f"{jname}_act", f"{jname}_actual", f"r_{jname}", f"act_{jname}") if c in cols),
                None,
            )
            if c_ref is None or c_act is None:
                continue
            vals = [
                float(r[c_ref]) - float(r[c_act])
                for r in rows
                if r.get(c_ref, "") != "" and r.get(c_act, "") != ""
            ]

        if vals:
            rmse[jname] = math.sqrt(sum(v * v for v in vals) / len(vals))
    return rmse, len(rows)


def main():
    data_dir = Path(__file__).resolve().parent
    old_csv = data_dir / "leader_follower_mirror.csv"
    new_csv = data_dir / "cl_leader_follower_mirror.csv"
    out_png = data_dir / "rmse_comparison.png"

    old_rmse, n_old = load_joint_rmse(old_csv)
    new_rmse, n_new = load_joint_rmse(new_csv)

    # 6 kol eklemi (radyandan dereceye)
    arm_labels = [lbl for j, lbl in ARM_JOINTS if j in old_rmse and j in new_rmse]
    old_deg = [math.degrees(old_rmse[j]) for j, _ in ARM_JOINTS if j in old_rmse and j in new_rmse]
    new_deg = [math.degrees(new_rmse[j]) for j, _ in ARM_JOINTS if j in old_rmse and j in new_rmse]

    # Konsol ozeti
    print(f"Eski: {old_csv.name} ({n_old} ornek) | Yeni: {new_csv.name} ({n_new} ornek)")
    for (j, lbl), o, n in zip([x for x in ARM_JOINTS if x[0] in old_rmse and x[0] in new_rmse], old_deg, new_deg):
        pct = ((n - o) / o * 100.0) if o > 1e-6 else 0.0
        print(f"  {j:22s}: {o:5.2f} deg -> {n:5.2f} deg ({pct:+.1f}%)")

    # Parmak eklemleri (metreden mm'ye)
    fing_items = [(j, lbl) for j, lbl in FINGER_JOINTS if j in old_rmse and j in new_rmse]
    has_fingers = len(fing_items) > 0

    fig, axes = plt.subplots(
        1, 2 if has_fingers else 1,
        figsize=(12.5 if has_fingers else 9.0, 5.2),
        gridspec_kw={"width_ratios": [3.2, 1.2]} if has_fingers else None,
    )
    ax_arm = axes[0] if has_fingers else axes

    x = np.arange(len(arm_labels))
    w = 0.36
    b1 = ax_arm.bar(x - w / 2, old_deg, w, label="Before (/clock unsynced)", color="#94a3b8", edgecolor="#475569")
    b2 = ax_arm.bar(x + w / 2, new_deg, w, label="After (/clock + 0.003 m floor)", color="#2563eb", edgecolor="#1e3a8a")

    ax_arm.set_title("Mirror Leader–Follower Joint Tracking RMSE (deg)", fontsize=12, fontweight="bold", pad=12)
    ax_arm.set_ylabel("RMSE (degrees)", fontsize=10)
    ax_arm.set_xticks(x)
    ax_arm.set_xticklabels(arm_labels, fontsize=9)
    ax_arm.grid(axis="y", linestyle="--", alpha=0.4)
    ax_arm.legend(frameon=True, fontsize=9)

    for rect in b1:
        h = rect.get_height()
        ax_arm.text(rect.get_x() + rect.get_width() / 2, h + 0.18, f"{h:.2f}°", ha="center", va="bottom", fontsize=8, color="#334155")
    for rect, o_val in zip(b2, old_deg):
        h = rect.get_height()
        pct = f"\n({(h - o_val) / o_val * 100:.0f}%)" if o_val > 0.05 else ""
        ax_arm.text(rect.get_x() + rect.get_width() / 2, h + 0.18, f"{h:.2f}°{pct}", ha="center", va="bottom", fontsize=8, fontweight="bold", color="#1e3a8a")

    ax_arm.set_ylim(0, max(max(old_deg), max(new_deg)) * 1.25)

    if has_fingers:
        ax_f = axes[1]
        fx = np.arange(len(fing_items))
        f_old_mm = [old_rmse[j] * 1000.0 for j, _ in fing_items]
        f_new_mm = [new_rmse[j] * 1000.0 for j, _ in fing_items]
        fb1 = ax_f.bar(fx - w / 2, f_old_mm, w, color="#94a3b8", edgecolor="#475569")
        fb2 = ax_f.bar(fx + w / 2, f_new_mm, w, color="#16a34a", edgecolor="#14532d")
        ax_f.set_title("Gripper RMSE (mm)", fontsize=12, fontweight="bold", pad=12)
        ax_f.set_ylabel("RMSE (mm)", fontsize=10)
        ax_f.set_xticks(fx)
        ax_f.set_xticklabels([lbl for _, lbl in fing_items], fontsize=9)
        ax_f.grid(axis="y", linestyle="--", alpha=0.4)
        for rect in list(fb1) + list(fb2):
            h = rect.get_height()
            ax_f.text(rect.get_x() + rect.get_width() / 2, h + 0.04, f"{h:.2f}", ha="center", va="bottom", fontsize=8)
        ax_f.set_ylim(0, max(max(f_old_mm), max(f_new_mm)) * 1.28)

    fig.tight_layout()
    fig.savefig(out_png, dpi=300, bbox_inches="tight")
    print(f"Grafik kaydedildi: {out_png}")


if __name__ == "__main__":
    main()
