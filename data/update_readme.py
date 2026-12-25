import csv, math, statistics
from pathlib import Path

root = Path.home() / 'modular_arm_ws'
d, bt = root / 'data', chr(96) * 3
JOINTS = ['shoulder_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint', 'wrist_pitch_joint', 'wrist_roll_joint']
read_csv = lambda p: list(csv.DictReader(p.open(encoding='utf-8', newline=''))) if p.exists() else []
def rmse_deg(rows):
    if not rows: return {}
    cols, out = set(rows[0]), {}
    for j in JOINTS:
        ec = next((c for c in (f'{j}_err', f'err_{j}', f'{j}_error') if c in cols), None)
        if ec: vs = [float(r[ec]) for r in rows if r.get(ec, '') != '']
        else:
            cr = next((c for c in (f'{j}_cmd', f'{j}_tgt', f'{j}_target', f'l_{j}', f'cmd_{j}') if c in cols), None)
            ca = next((c for c in (f'{j}_meas', f'{j}_act', f'{j}_actual', f'r_{j}', f'act_{j}') if c in cols), None)
            vs = [float(r[cr]) - float(r[ca]) for r in rows if cr and ca and r.get(cr, '') != '' and r.get(ca, '') != '']
        if vs: out[j] = math.degrees(math.sqrt(sum(v * v for v in vs) / len(vs)))
    return out
def ms(rows, k):
    vs = [float(r[k]) for r in rows if r.get(k, '') != '']
    return (statistics.mean(vs), statistics.stdev(vs) if len(vs) > 1 else 0.0, max(vs)) if vs else (0.0, 0.0, 0.0)

old_r = rmse_deg(read_csv(d / 'leader_follower_mirror.csv'))
new_rows = read_csv(d / 'cl_leader_follower_mirror.csv')
new_r = rmse_deg(new_rows)
cl_rows = read_csv(d / 'closed_loop_metrics.csv')
v1_rows, v2_rows = read_csv(d / 'coop_metrics_v1.csv'), read_csv(d / 'coop_metrics.csv')
j_lines = [f"| `{j}` | {old_r.get(j, float('nan')):.2f}° | {new_r.get(j, float('nan')):.2f}° |" for j in JOINTS]
cl_ok = sum(1 for r in cl_rows if r.get('success') == '1')
cl_last = cl_rows[-1] if cl_rows else {}
co_pre = [r for r in v1_rows if r.get('success') == '0']
co_ok = [r for r in v2_rows if r.get('success') == '1']
g_ok = sum(1 for r in v2_rows if r.get('grasp_ok') == '1')
drops = sum(1 for r in v2_rows if r.get('dropped') == '1')
em, es, emx = ms(v2_rows, 'place_err_mm')
lm, ls, _ = ms(v2_rows, 'lift_rise_mm')
_, _, sag_mx = ms(v2_rows, 'lift_sag_mm')
_, _, rl_mx = ms(v2_rows, 'max_roll_deg')
_, _, pt_mx = ms(v2_rows, 'max_pitch_deg')
_, _, ez_mx = ms(v2_rows, 'end_z_err_mm')
_, _, et_mx = ms(v2_rows, 'end_tilt_deg')
_, _, yw_mx = ms(v2_rows, 'yaw_err_deg')
pre_s = f"{float(co_pre[0]['place_err_mm']):.2f} mm" if co_pre else "N/A"

img = lambda pfx, fn, alt: f"\n![{alt}]({pfx}{fn})\n" if (d / fn).exists() else ""
def build(pfx):
    return (
        "# Modular Robotic Manipulator System — Dual-Arm 6-DoF\n\n"
        "ROS 2 Jazzy & Gazebo Harmonic (`gz-sim 8`): namespaced dual 6-DoF arms, mirror leader-follower, "
        "`gz.transport13` closed-loop pick-and-place, and cooperative bimanual transport "
        "(`shared_box`, 55 mm (X) x 540 mm (Y) x 55 mm (Z), 0.20 kg).\n\n"
        "## Project Scope & Maturity\n\n| Capability | Status | Notes |\n| :--- | :--- | :--- |\n"
        "| Single-arm 4/6-DoF | Implemented | URDF/Xacro, IK, `ros2_control` |\n"
        "| Dual-arm namespaced infra | Implemented | Independent `/left_arm` & `/right_arm` controllers & TF prefixes |\n"
        "| Mirror leader-follower | Logged | Joint-space mirroring (`q1 -> -q1`, `q5 -> -q5`, swapped fingers) |\n"
        "| Closed-loop pick-and-place | Logged | Direct `gz.transport13` pose, `/clock` sync, 3-state retry, 12 mm tol |\n"
        "| Cooperative bimanual transport | Logged (v2) | Sync Cartesian trajectory, joint-state grasp proxy, lift/carry drop & tilt checks |\n"
        "| Force/impedance, contact sensors & hardware | Future work | Position-controlled fingers; simulation-only |\n\n"
        f"## Quick Start\n\n{bt}bash\ncd ~/modular_arm_ws && colcon build --symlink-install\n"
        "source /opt/ros/jazzy/setup.bash && source ~/modular_arm_ws/install/setup.bash\n"
        "ros2 launch modular_arm_description dual_arm.launch.py world:=mirror\n"
        "ros2 launch modular_arm_description dual_arm.launch.py world:=coop\n"
        f"python3 ~/modular_arm_ws/data/coop_bimanual.py --grip-yaw 90\n{bt}\n\n"
        "## Verified Metrics (CSV-Backed)\n\n"
        f"### 1. Mirror Leader-Follower RMSE (`{len(new_rows)}` samples)\n\n"
        "| Joint | Before (`leader_follower_mirror.csv`) | After (`cl_leader_follower_mirror.csv`) |\n| :--- | :---: | :---: |\n"
        + "\n".join(j_lines) + "\n" + img(pfx, 'rmse_comparison.png', 'Mirror RMSE Comparison') +
        f"\n### 2. Closed-Loop Pick-and-Place (`closed_loop_metrics.csv`, <= 12.0 mm)\n\n"
        f"- **Pass rate:** `{cl_ok}/{len(cl_rows)}` | **Latest:** `{cl_last.get('model','N/A')}`, lift `{cl_last.get('lift_rise_mm','N/A')} mm`, err `{cl_last.get('place_err_mm','N/A')} mm`, success `{cl_last.get('success','N/A')}`\n"
        + img(pfx, 'closed_loop_accuracy.png', 'Closed-Loop Pick-and-Place Accuracy') +
        "\n### 3. Cooperative Bimanual Transport (`coop_metrics.csv` v2, <= 12.0 mm)\n\n"
        f"- **Archived v1 pre-fix (`coop_metrics_v1.csv`, direct `Retract_Home`):** err `{pre_s}` (`success=0`)\n"
        f"- **v2 (`Retract_Up` + dual checks):** pass `{len(co_ok)}/{len(v2_rows)}`, grasp proxy `{g_ok}/{len(v2_rows)}`, drops `{drops}`\n"
        f"- **Motion & pose:** lift `{lm:.2f} ± {ls:.2f} mm` (max sag `{sag_mx:.2f} mm`), XY err `{em:.2f} ± {es:.2f} mm` (max `{emx:.2f} mm`)\n"
        f"- **Tilt & end error:** max roll `{rl_mx:.2f}°`, max pitch `{pt_mx:.2f}°`, max `z_err` `{ez_mx:.2f} mm`, max tilt `{et_mx:.2f}°`, max `yaw_err` `{yw_mx:.2f}°`\n"
        + img(pfx, 'coop_performance.png', 'Cooperative Transport Performance') +
        "\n## Future Work\n\n- Migrate finger joints to `effort_controllers/JointGroupEffortController` and add contact sensors.\n"
        "- Add closed-loop roll/height leveling and impedance control during bimanual transport.\n"
        "- Validate control pipelines on physical hardware.\n"
    )
(root / 'README.md').write_text(build('data/'), encoding='utf-8')
(d / 'README.md').write_text(build(''), encoding='utf-8')
print('README.md ve data/README.md v2 olarak guncellendi!')
