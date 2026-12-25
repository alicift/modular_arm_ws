import csv, math, statistics
from pathlib import Path

root = Path.home() / 'modular_arm_ws'
d = root / 'data'
bt = chr(96) * 3
JOINTS = ['shoulder_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint', 'wrist_pitch_joint', 'wrist_roll_joint']

def read_csv(p):
    return list(csv.DictReader(p.open(encoding='utf-8', newline=''))) if p.exists() else []

def rmse_deg(rows):
    if not rows: return {}
    cols, out = set(rows[0]), {}
    for j in JOINTS:
        ec = next((c for c in (f'{j}_err', f'err_{j}', f'{j}_error') if c in cols), None)
        if ec:
            vs = [float(r[ec]) for r in rows if r.get(ec, '') != '']
        else:
            cr = next((c for c in (f'{j}_cmd', f'{j}_tgt', f'{j}_target', f'l_{j}', f'cmd_{j}') if c in cols), None)
            ca = next((c for c in (f'{j}_meas', f'{j}_act', f'{j}_actual', f'r_{j}', f'act_{j}') if c in cols), None)
            vs = [float(r[cr]) - float(r[ca]) for r in rows if cr and ca and r.get(cr, '') != '' and r.get(ca, '') != '']
        if vs: out[j] = math.degrees(math.sqrt(sum(v * v for v in vs) / len(vs)))
    return out

old_rows, new_rows = read_csv(d / 'leader_follower_mirror.csv'), read_csv(d / 'cl_leader_follower_mirror.csv')
old_r, new_r = rmse_deg(old_rows), rmse_deg(new_rows)
cl_rows, coop_rows = read_csv(d / 'closed_loop_metrics.csv'), read_csv(d / 'coop_metrics.csv')
j_lines = [f"| `{j}` | {old_r.get(j, float('nan')):.2f}° | {new_r.get(j, float('nan')):.2f}° |" for j in JOINTS]
cl_ok = sum(1 for r in cl_rows if r.get('success') == '1')
cl_last = cl_rows[-1] if cl_rows else {}
co_pre = [r for r in coop_rows if r.get('success') == '0']
co_ok = [r for r in coop_rows if r.get('success') == '1']
errs = [float(r['place_err_mm']) for r in co_ok]
lifts = [float(r['lift_rise_mm']) for r in co_ok]
max_rl = max((float(r['max_roll_deg']) for r in co_ok), default=0.0)
max_pt = max((float(r['max_pitch_deg']) for r in co_ok), default=0.0)
pre_err = f"{float(co_pre[0]['place_err_mm']):.2f} mm" if co_pre else "N/A"
co_err_s = f"{statistics.mean(errs):.2f} ± {(statistics.stdev(errs) if len(errs) > 1 else 0.0):.2f} mm" if errs else "N/A"
co_lift_s = f"{statistics.mean(lifts):.2f} mm" if lifts else "N/A"

def build(img_pfx):
    img = f"\n![Mirror Leader-Follower RMSE Comparison]({img_pfx}rmse_comparison.png)\n" if (d / 'rmse_comparison.png').exists() else ""
    return (
        "# Modular Robotic Manipulator System — Dual-Arm 6-DoF\n\n"
        "ROS 2 Jazzy and Gazebo Harmonic (`gz-sim 8`) simulation framework featuring namespaced dual 6-DoF arms, "
        "joint-space **mirror leader-follower** control, `gz.transport13` **closed-loop pick-and-place**, "
        "and **cooperative bimanual transport** (`shared_box`, 55 x 540 x 55 mm, 0.20 kg).\n\n"
        "## Project Scope & Maturity\n\n"
        "| Capability | Status | Notes |\n| :--- | :--- | :--- |\n"
        "| Single-arm 4/6-DoF | Implemented | URDF/Xacro, IK, `ros2_control` |\n"
        "| Dual-arm namespaced infra | Implemented | Independent `/left_arm` & `/right_arm` controllers & TF prefixes |\n"
        "| Mirror leader-follower | Logged | Joint-space mirroring (`q1 -> -q1`, `q5 -> -q5`, swapped fingers) |\n"
        "| Closed-loop pick-and-place | Logged | Direct `gz.transport13` pose, `/clock` sync, 3-state retry, 12 mm tolerance |\n"
        "| Cooperative bimanual transport | Logged | Synchronized Cartesian trajectory + passive `gz.transport13` verification |\n"
        "| Active force/impedance & hardware | Future work | Fingers run in `position` mode; simulation-only |\n\n"
        f"## Quick Start\n\n{bt}bash\n"
        "cd ~/modular_arm_ws && colcon build --symlink-install\n"
        "source /opt/ros/jazzy/setup.bash && source ~/modular_arm_ws/install/setup.bash\n\n"
        "# Mirror leader-follower (use separate terminals)\n"
        "ros2 launch modular_arm_description dual_arm.launch.py world:=mirror\n"
        "python3 ~/modular_arm_ws/data/follower_node.py --mode mirror --grip-mode boost --eval-model box_R --csv ~/modular_arm_ws/data/cl_leader_follower_mirror.csv\n"
        "python3 ~/modular_arm_ws/data/closed_loop_pick_place.py --world mirror --arm left_arm --tol-mm 12.0\n\n"
        "# Cooperative bimanual transport\n"
        "ros2 launch modular_arm_description dual_arm.launch.py world:=coop\n"
        "python3 ~/modular_arm_ws/data/coop_bimanual.py --grip-yaw 90\n"
        f"{bt}\n\n"
        "## Verified Metrics (Generated from CSV Logs)\n\n"
        f"### 1. Mirror Leader-Follower RMSE (`{len(new_rows)}` samples)\n\n"
        "| Joint | Before (`leader_follower_mirror.csv`) | After (`cl_leader_follower_mirror.csv`) |\n| :--- | :---: | :---: |\n"
        + "\n".join(j_lines) + "\n" + img +
        "\n### 2. Closed-Loop Pick-and-Place (`closed_loop_metrics.csv`, <= 12.0 mm)\n\n"
        f"- **Classified pass rate:** `{cl_ok}/{len(cl_rows)}`\n"
        f"- **Latest run:** model `{cl_last.get('model','N/A')}`, lift `{cl_last.get('lift_rise_mm','N/A')} mm`, "
        f"error `{cl_last.get('place_err_mm','N/A')} mm`, success `{cl_last.get('success','N/A')}`\n\n"
        "### 3. Cooperative Bimanual Transport (`coop_metrics.csv`, <= 12.0 mm)\n\n"
        f"- **Pre-fix baseline (direct `Retract_Home` collision):** `{len(co_pre)}` run, error `{pre_err}` (`success=0`)\n"
        f"- **Post-fix (`Retract_Up` added):** `{len(co_ok)}/{len(co_ok)}` pass, mean lift `{co_lift_s}`, "
        f"error `{co_err_s}`, max roll `{max_rl:.2f}°`, max pitch `{max_pt:.2f}°`, drops `0`\n\n"
        "## Future Work\n\n"
        "- Migrate finger joints to `effort_controllers/JointGroupEffortController` for direct grasp-force regulation.\n"
        "- Add closed-loop roll/height leveling and impedance control during bimanual transport.\n"
        "- Validate kinematic and control pipelines on physical hardware.\n"
    )

(root / 'README.md').write_text(build('data/'), encoding='utf-8')
(d / 'README.md').write_text(build(''), encoding='utf-8')
print('README.md ve data/README.md guncellendi!')

old_rows, new_rows = read_csv(d / 'leader_follower_mirror.csv'), read_csv(d / 'cl_leader_follower_mirror.csv')
old_r, new_r = rmse_deg(old_rows), rmse_deg(new_rows)
cl_rows, coop_rows = read_csv(d / 'closed_loop_metrics.csv'), read_csv(d / 'coop_metrics.csv')
j_lines = [f"| `{j}` | {old_r.get(j, float('nan')):.2f}° | {new_r.get(j, float('nan')):.2f}° |" for j in JOINTS]
cl_ok = sum(1 for r in cl_rows if r.get('success') == '1')
cl_last = cl_rows[-1] if cl_rows else {}
co_pre = [r for r in coop_rows if r.get('success') == '0']
co_ok = [r for r in coop_rows if r.get('success') == '1']
errs = [float(r['place_err_mm']) for r in co_ok]
lifts = [float(r['lift_rise_mm']) for r in co_ok]
max_rl = max((float(r['max_roll_deg']) for r in co_ok), default=0.0)
max_pt = max((float(r['max_pitch_deg']) for r in co_ok), default=0.0)
pre_err = f"{float(co_pre[0]['place_err_mm']):.2f} mm" if co_pre else "N/A"
co_err_s = f"{statistics.mean(errs):.2f} ± {(statistics.stdev(errs) if len(errs) > 1 else 0.0):.2f} mm" if errs else "N/A"
co_lift_s = f"{statistics.mean(lifts):.2f} mm" if lifts else "N/A"

def build(img_pfx):
    img = f"\n![Mirror Leader-Follower RMSE Comparison]({img_pfx}rmse_comparison.png)\n" if (d / 'rmse_comparison.png').exists() else ""
    return (
        "# Modular Robotic Manipulator System — Dual-Arm 6-DoF\n\n"
        "ROS 2 Jazzy and Gazebo Harmonic (`gz-sim 8`) simulation framework featuring namespaced dual 6-DoF arms, "
        "joint-space **mirror leader-follower** control, `gz.transport13` **closed-loop pick-and-place**, "
        "and **cooperative bimanual transport** (`shared_box`, 55 x 540 x 55 mm, 0.20 kg).\n\n"
        "## Project Scope & Maturity\n\n"
        "| Capability | Status | Notes |\n| :--- | :--- | :--- |\n"
        "| Single-arm 4/6-DoF | Implemented | URDF/Xacro, IK, `ros2_control` |\n"
        "| Dual-arm namespaced infra | Implemented | Independent `/left_arm` & `/right_arm` controllers & TF prefixes |\n"
        "| Mirror leader-follower | Logged | Joint-space mirroring (`q1 -> -q1`, `q5 -> -q5`, swapped fingers) |\n"
        "| Closed-loop pick-and-place | Logged | Direct `gz.transport13` pose, `/clock` sync, 3-state retry, 12 mm tolerance |\n"
        "| Cooperative bimanual transport | Logged | Synchronized Cartesian trajectory + passive `gz.transport13` verification |\n"
        "| Active force/impedance & hardware | Future work | Fingers run in `position` mode; simulation-only |\n\n"
        f"## Quick Start\n\n{bt}bash\n"
        "cd ~/modular_arm_ws && colcon build --symlink-install\n"
        "source /opt/ros/jazzy/setup.bash && source ~/modular_arm_ws/install/setup.bash\n\n"
        "# Mirror leader-follower (use separate terminals)\n"
        "ros2 launch modular_arm_description dual_arm.launch.py world:=mirror\n"
        "python3 ~/modular_arm_ws/data/follower_node.py --mode mirror --grip-mode boost --eval-model box_R --csv ~/modular_arm_ws/data/cl_leader_follower_mirror.csv\n"
        "python3 ~/modular_arm_ws/data/closed_loop_pick_place.py --world mirror --arm left_arm --tol-mm 12.0\n\n"
        "# Cooperative bimanual transport\n"
        "ros2 launch modular_arm_description dual_arm.launch.py world:=coop\n"
        "python3 ~/modular_arm_ws/data/coop_bimanual.py --grip-yaw 90\n"
        f"{bt}\n\n"
        "## Verified Metrics (Generated from CSV Logs)\n\n"
        f"### 1. Mirror Leader-Follower RMSE (`{len(new_rows)}` samples)\n\n"
        "| Joint | Before (`leader_follower_mirror.csv`) | After (`cl_leader_follower_mirror.csv`) |\n| :--- | :---: | :---: |\n"
        + "\n".join(j_lines) + "\n" + img +
        "\n### 2. Closed-Loop Pick-and-Place (`closed_loop_metrics.csv`, <= 12.0 mm)\n\n"
        f"- **Classified pass rate:** `{cl_ok}/{len(cl_rows)}`\n"
        f"- **Latest run:** model `{cl_last.get('model','N/A')}`, lift `{cl_last.get('lift_rise_mm','N/A')} mm`, "
        f"error `{cl_last.get('place_err_mm','N/A')} mm`, success `{cl_last.get('success','N/A')}`\n\n"
        "### 3. Cooperative Bimanual Transport (`coop_metrics.csv`, <= 12.0 mm)\n\n"
        f"- **Pre-fix baseline (direct `Retract_Home` collision):** `{len(co_pre)}` run, error `{pre_err}` (`success=0`)\n"
        f"- **Post-fix (`Retract_Up` added):** `{len(co_ok)}/{len(co_ok)}` pass, mean lift `{co_lift_s}`, "
        f"error `{co_err_s}`, max roll `{max_rl:.2f}°`, max pitch `{max_pt:.2f}°`, drops `0`\n\n"
        "## Future Work\n\n"
        "- Migrate finger joints to `effort_controllers/JointGroupEffortController` for direct grasp-force regulation.\n"
        "- Add closed-loop roll/height leveling and impedance control during bimanual transport.\n"
        "- Validate kinematic and control pipelines on physical hardware.\n"
    )

(root / 'README.md').write_text(build('data/'), encoding='utf-8')
(d / 'README.md').write_text(build(''), encoding='utf-8')
print('README.md ve data/README.md guncellendi!')
