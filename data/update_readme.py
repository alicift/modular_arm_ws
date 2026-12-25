import csv, math, statistics
from pathlib import Path

root = Path.home() / 'modular_arm_ws'
d, bt = root / 'data', chr(96) * 3
JOINTS = ['shoulder_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint', 'wrist_pitch_joint', 'wrist_roll_joint']
read_csv = lambda p: list(csv.DictReader(p.open(encoding='utf-8', newline=''))) if p.exists() else []
img = lambda pfx, fn, alt: f"\n![{alt}]({pfx}{fn})\n" if (d / fn).exists() else ""

def ms(rows, k):
    vs = [float(r[k]) for r in rows if r.get(k, '') != '']
    return (statistics.mean(vs), statistics.stdev(vs) if len(vs) > 1 else 0.0, max(vs)) if vs else (0.0, 0.0, 0.0)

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

r4, r6 = read_csv(d / 'results_4dof.csv'), read_csv(d / 'results_6dof.csv')
r4_rm, r4_rs, _ = ms(r4, 'rmse_rad'); r4_rtf, _, _ = ms(r4, 'rtf')
r6_rm, r6_rs, _ = ms(r6, 'rmse_rad'); r6_rtf, _, _ = ms(r6, 'rtf')
e0 = {r['joint']: r for r in read_csv(d / 'effort_p00.csv')}
e1 = {r['joint']: r for r in read_csv(d / 'effort_p15.csv')}
eff_tbl = [f"| `{j}` | {float(e0[j]['rmse_rad']):.4f} | {float(e1[j]['rmse_rad']):.4f} | {float(e0[j]['max_abs_torque_Nm']):.2f} | {float(e1[j]['max_abs_torque_Nm']):.2f} |" for j in JOINTS if j in e0 and j in e1]
g0 = {r['joint']: r for r in read_csv(d / 'gc_test_gc_off.csv')}
g1 = {r['joint']: r for r in read_csv(d / 'gc_test_gc_on.csv')}
gc_tbl = [f"| `{j}` | {float(g0[j]['rmse_rad']):.4f} | {float(g1[j]['rmse_rad']):.4f} | {(1.0 - float(g1[j]['rmse_rad'])/float(g0[j]['rmse_rad']))*100:.1f}% | {float(g1[j]['max_abs_torque_Nm']):.2f} |" for j in JOINTS if j in g0 and j in g1]

old_r, new_rows = rmse_deg(read_csv(d / 'leader_follower_mirror.csv')), read_csv(d / 'cl_leader_follower_mirror.csv')
new_r = rmse_deg(new_rows)
j_lines = [f"| `{j}` | {old_r.get(j, float('nan')):.2f}° | {new_r.get(j, float('nan')):.2f}° |" for j in JOINTS]

cl_rows = read_csv(d / 'closed_loop_metrics.csv')
cl_ok = sum(1 for r in cl_rows if r.get('success') == '1')
cl_fail = [r for r in cl_rows if r.get('success') == '0']
cl_inp = [r for r in cl_rows if math.hypot(float(r['pick_x'])-float(r['dst_x']), float(r['pick_y'])-float(r['dst_y'])) < 0.02]
cl_mv_ok = [float(r['place_err_mm']) for r in cl_rows if r.get('success') == '1' and r not in cl_inp]
cl_mv_s = f"{statistics.mean(cl_mv_ok):.2f} mm (range {min(cl_mv_ok):.2f}-{max(cl_mv_ok):.2f} mm, n={len(cl_mv_ok)})" if cl_mv_ok else "N/A"
cl_fail_s = f"{float(cl_fail[0]['place_err_mm']):.2f} mm" if cl_fail else "N/A"
cl_last_s = f"{float(cl_rows[-1]['place_err_mm']):.2f} mm" if cl_rows else "N/A"

v1_rows, v2_rows, rob_rows = read_csv(d / 'coop_metrics_v1.csv'), read_csv(d / 'coop_metrics.csv'), read_csv(d / 'coop_robustness.csv')
co_pre = [r for r in v1_rows if r.get('success') == '0']
co_ok = [r for r in v2_rows if r.get('success') == '1']
g_ok, drops = sum(1 for r in v2_rows if r.get('grasp_ok') == '1'), sum(1 for r in v2_rows if r.get('dropped') == '1')
em, es, emx = ms(v2_rows, 'place_err_mm'); lm, ls, _ = ms(v2_rows, 'lift_rise_mm')
_, _, sag_mx = ms(v2_rows, 'lift_sag_mm'); _, _, rl_mx = ms(v2_rows, 'max_roll_deg')
_, _, pt_mx = ms(v2_rows, 'max_pitch_deg'); _, _, ez_mx = ms(v2_rows, 'end_z_err_mm')
_, _, et_mx = ms(v2_rows, 'end_tilt_deg'); _, _, yw_mx = ms(v2_rows, 'yaw_err_deg')
pre_s = f"{float(co_pre[0]['place_err_mm']):.2f} mm" if co_pre else "N/A"
rob_un = [r for r in rob_rows if not r.get('case','').endswith('_comp')]
rob_co = [r for r in rob_rows if r.get('case','').endswith('_comp')]
rob_un_ok, rob_co_ok = sum(1 for r in rob_un if r.get('success') == '1'), sum(1 for r in rob_co if r.get('success') == '1')
rob_tbl = [f"| `{r['case']}` | `{r['l_state']}/{r['r_state']}` | {r['lift_rise_mm']} | {r['carry_sag_mm']} | {r['max_roll_deg']} | {r['place_err_mm']} | {r['success']} |" for r in rob_rows]

def build(pfx):
    return (
        "# Modular Robotic Manipulator System\n\n"
        "Senior graduation project in **ROS 2 Jazzy** and **Gazebo Harmonic (`gz-sim 8`)**. "
        "The **original thesis scope** covers a parametric 4/6-DoF modular single-arm manipulator (kinematics, `ros2_control`, payload & gravity compensation). "
        "Dual-arm mirror leader-follower, `gz.transport13` closed-loop pick-and-place, and cooperative bimanual transport are documented below under **Extended Work**.\n\n"
        "## Original Thesis Scope — Single-Arm Core\n\n"
        "> **Update since interim report:** The parallel gripper (listed as future work in the interim report) is now implemented in position-control mode. "
        "Effort/force-controlled grasping, tactile/contact sensors, and collision-free motion planning (e.g., MoveIt 2) remain future work.\n\n"
        f"### Reproducing Single-Arm Experiments\n\n{bt}bash\ncd ~/modular_arm_ws && colcon build --symlink-install\n"
        "source /opt/ros/jazzy/setup.bash && source ~/modular_arm_ws/install/setup.bash\n\n"
        "# RViz URDF inspection (default dof=4)\nros2 launch modular_arm_description view.launch.py dof:=4\n\n"
        "# Gazebo single-arm (dof: 4|6, ctrl_mode: position|effort, world: pick_place|empty, payload in kg)\n"
        "ros2 launch modular_arm_description gazebo.launch.py dof:=4 gain:=1.0 ctrl_mode:=position world:=empty\n"
        "ros2 launch modular_arm_description gazebo.launch.py dof:=6 gain:=1.0 payload:=1.5 ctrl_mode:=effort world:=empty\n"
        f"ros2 launch modular_arm_description gazebo.launch.py dof:=6 payload:=0.0 ctrl_mode:=position world:=pick_place\n{bt}\n\n"
        "### Single-Arm Benchmarks (CSV-Backed)\n\n"
        f"- **4-DoF nominal (`results_4dof.csv`, n={len(r4)}):** RMSE `{r4_rm:.2e} ± {r4_rs:.2e} rad`, mean RTF `{r4_rtf:.3f}`\n"
        f"- **6-DoF nominal (`results_6dof.csv`, n={len(r6)}):** RMSE `{r6_rm:.2e} ± {r6_rs:.2e} rad`, mean RTF `{r6_rtf:.3f}`\n"
        + img(pfx, 'benchmark_4v6_comparison.png', '4-DoF vs 6-DoF Benchmark') +
        "\n**Effort mode — 0.0 kg vs 1.5 kg payload (`effort_p00.csv` / `effort_p15.csv`):**\n\n"
        "| Joint | RMSE 0 kg (rad) | RMSE 1.5 kg (rad) | Max |Torque| 0 kg (Nm) | Max |Torque| 1.5 kg (Nm) |\n| :--- | :---: | :---: | :---: | :---: |\n"
        + "\n".join(eff_tbl) + "\n" + img(pfx, 'effort_payload_comparison.png', 'Effort Payload Comparison') +
        "\n**Gravity compensation (`gc_test_gc_off.csv` / `gc_test_gc_on.csv`, run via `gravity_comp_benchmark.py`):**\n\n"
        "| Joint | GC OFF RMSE (rad) | GC ON RMSE (rad) | Change | GC ON Max |Torque| (Nm) |\n| :--- | :---: | :---: | :---: | :---: |\n"
        + "\n".join(gc_tbl) + "\n" + img(pfx, 'gc_comparison.png', 'Gravity Compensation Comparison') +
        "\n*Note (WP 4):* `effort_p*.csv` and `gc_test_*.csv` store summary metrics (RMSE, max error, torque) only; step-response overshoot and settling time are not logged in these summary CSVs (position-mode time-series `.mcap` bags are stored under `data/run_*`).\n\n"
    )

def build_ext(pfx):
    return (
        "## Extended Work — Dual-Arm & Cooperative Manipulation\n\n"
        "Run Mirror (Session A) and Cooperative (Session B) as **separate simulation sessions**; stop the active launch with `Ctrl+C` before switching worlds.\n\n"
        f"### Session A — Mirror Leader-Follower & Closed-Loop Pick-and-Place\n{bt}bash\n"
        "# Terminal 1 (Gazebo)\nros2 launch modular_arm_description dual_arm.launch.py world:=mirror\n"
        "# Terminal 2 (Follower logger)\npython3 ~/modular_arm_ws/data/follower_node.py --mode mirror --grip-mode boost --eval-model box_R --csv ~/modular_arm_ws/data/cl_leader_follower_mirror.csv\n"
        f"# Terminal 3 (Closed-loop leader)\npython3 ~/modular_arm_ws/data/closed_loop_pick_place.py --world mirror --arm left_arm --tol-mm 12.0\n{bt}\n\n"
        f"### Session B — Cooperative Bimanual Transport (`shared_box`, 55 mm (X) x 540 mm (Y) x 55 mm (Z), 0.20 kg)\n{bt}bash\n"
        "# Terminal 1 (Gazebo)\nros2 launch modular_arm_description dual_arm.launch.py world:=coop\n"
        f"# Terminal 2 (Bimanual runner)\npython3 ~/modular_arm_ws/data/coop_bimanual.py --grip-yaw 90\n{bt}\n\n"
        f"### 1. Mirror Leader-Follower RMSE (`{len(new_rows)}` samples)\n\n"
        "| Joint | Before (`leader_follower_mirror.csv`) | After (`cl_leader_follower_mirror.csv`) |\n| :--- | :---: | :---: |\n"
        + "\n".join(j_lines) + "\n" + img(pfx, 'rmse_comparison.png', 'Mirror RMSE Comparison') +
        "\n### 2. Closed-Loop Pick-and-Place (`closed_loop_metrics.csv`, `box_L`)\n\n"
        "| Metric / Criterion | Threshold / Definition | Logged Value |\n| :--- | :---: | :---: |\n"
        f"| **Task-level placement pass rate** | `<= 12.0 mm` acceptance gate | **`{cl_ok}/{len(cl_rows)}`** (R1 failed at `{cl_fail_s}`) |\n"
        f"| **WP 5 endpoint precision target** | `<= 2.0 mm` endpoint target (separate from 12 mm gate) | Moving passes: `{cl_mv_s}`; latest R6: `{cl_last_s}` |\n"
        f"| **In-place lift/drop run (R5)** | `pick` within 20 mm of `dst` | Excluded from moving mean (`n={len(cl_inp)}`) |\n"
        + img(pfx, 'closed_loop_accuracy.png', 'Closed-Loop Pick-and-Place Accuracy') +
        "\n### 3. Cooperative Bimanual Transport (Chronological Development)\n\n"
        f"- **v1 pre-fix (`coop_metrics_v1.csv`, direct `Retract_Home`):** `0/1` pass, `{pre_s}` push error (fixed by adding vertical `Retract_Up`).\n"
        f"- **v2 nominal repeatability (`coop_metrics.csv`, n={len(v2_rows)}):** `{len(co_ok)}/{len(v2_rows)}` pass, joint-state-based grasp verification (indirect proxy, non-contact) `{g_ok}/{len(v2_rows)}`, drops `{drops}`, lift `{lm:.2f} ± {ls:.2f} mm` (max sag `{sag_mx:.2f} mm`), XY err `{em:.2f} ± {es:.2f} mm` (max `{emx:.2f} mm`), max roll `{rl_mx:.2f}°`, max pitch `{pt_mx:.2f}°`, max `z_err` `{ez_mx:.2f} mm`, max tilt `{et_mx:.2f}°`, max `yaw_err` `{yw_mx:.2f}°`.\n"
        f"- **Robustness (`coop_robustness.csv`, 8/10 total):** uncompensated `{rob_un_ok}/{len(rob_un)}` (logged pre-`c0078f5`, max passing `carry_sag_mm = 0.24 mm`, safe `JAM` abort on `yaw±3°`); with `--use-box-yaw` full-trajectory propagation (`c0078f5`, `carry_sag_tol = 10.0 mm`) `{rob_co_ok}/{len(rob_co)}`. `yaw_err_deg` logs `|end_yaw - start_yaw|`. Kinematic reach limit for `--use-box-yaw` at `dst_x=0.35 m` is ~`±11°` (`L2+L3=0.550 m`).\n\n"
        "| Case | Grasp (`L/R`) | Lift (mm) | CarrySag (mm) | Max Roll (°) | XY Err (mm) | Pass |\n| :--- | :---: | :---: | :---: | :---: | :---: | :---: |\n"
        + "\n".join(rob_tbl) + "\n" + img(pfx, 'coop_performance.png', 'Cooperative Transport Performance') +
        "\n## Repository Guide (`data/` kept flat to preserve script paths)\n\n"
        "| Category | Examples |\n| :--- | :--- |\n"
        "| Single-arm scripts & bags | `analyze.py`, `benchmark_4v6.py`, `effort_payload_test.py`, `gravity_comp_benchmark.py`, `run_*/*.mcap` |\n"
        "| Extended-work scripts | `follower_node.py`, `closed_loop_pick_place.py`, `coop_bimanual.py`, `update_readme.py` |\n"
        "| Experiment CSV logs | `results_4dof/6dof.csv`, `effort_p00/p15.csv`, `gc_test_*.csv`, `closed_loop_metrics.csv`, `coop_metrics*.csv`, `coop_robustness.csv` |\n"
        "| Thesis figures (300 DPI) | `benchmark_4v6_comparison.png`, `effort_payload_comparison.png`, `gc_comparison.png`, `rmse_comparison.png`, `closed_loop_accuracy.png`, `coop_performance.png` |\n\n"
        "*Note:* `src/modular_arm_description/src/` is an empty default directory from the `ament_cmake` template.\n\n"
        "## Future Work\n\n"
        "- Add contact/tactile sensors and migrate finger joints to `effort_controllers/JointGroupEffortController` for direct force regulation.\n"
        "- Add closed-loop roll/height leveling and impedance control during bimanual transport.\n"
        "- Integrate collision-free motion planning (e.g., MoveIt 2) and validate on physical hardware.\n"
    )

(root / 'README.md').write_text(build('data/') + build_ext('data/'), encoding='utf-8')
(d / 'README.md').write_text(build('') + build_ext(''), encoding='utf-8')
print('Final README.md ve data/README.md olusturuldu!')
