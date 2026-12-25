# Modular Robotic Manipulator System

Senior graduation project in **ROS 2 Jazzy** and **Gazebo Harmonic (`gz-sim 8`)**. The **original thesis scope** covers a parametric 4/6-DoF modular single-arm manipulator (kinematics, `ros2_control`, payload & gravity compensation). Dual-arm mirror leader-follower, `gz.transport13` closed-loop pick-and-place, and cooperative bimanual transport are documented below under **Extended Work**.

## Original Thesis Scope — Single-Arm Core

> **Update since interim report:** The parallel gripper (listed as future work in the interim report) is now implemented in position-control mode. Effort/force-controlled grasping, tactile/contact sensors, and collision-free motion planning (e.g., MoveIt 2) remain future work.

### Reproducing Single-Arm Experiments

```bash
cd ~/modular_arm_ws && colcon build --symlink-install
source /opt/ros/jazzy/setup.bash && source ~/modular_arm_ws/install/setup.bash

# RViz URDF inspection (default dof=4)
ros2 launch modular_arm_description view.launch.py dof:=4

# Gazebo single-arm (dof: 4|6, ctrl_mode: position|effort, world: pick_place|empty, payload in kg)
ros2 launch modular_arm_description gazebo.launch.py dof:=4 gain:=1.0 ctrl_mode:=position world:=empty
ros2 launch modular_arm_description gazebo.launch.py dof:=6 gain:=1.0 payload:=1.5 ctrl_mode:=effort world:=empty
ros2 launch modular_arm_description gazebo.launch.py dof:=6 payload:=0.0 ctrl_mode:=position world:=pick_place
```

### Single-Arm Benchmarks (CSV-Backed)

- **4-DoF nominal (`results_4dof.csv`, n=10):** RMSE `3.12e-05 ± 1.23e-05 rad`, mean RTF `0.999`
- **6-DoF nominal (`results_6dof.csv`, n=10):** RMSE `2.78e-05 ± 1.26e-05 rad`, mean RTF `0.999`

![4-DoF vs 6-DoF Benchmark](data/benchmark_4v6_comparison.png)

**Effort mode — 0.0 kg vs 1.5 kg payload (`effort_p00.csv` / `effort_p15.csv`):**

| Joint | RMSE 0 kg (rad) | RMSE 1.5 kg (rad) | Max |Torque| 0 kg (Nm) | Max |Torque| 1.5 kg (Nm) |
| :--- | :---: | :---: | :---: | :---: |
| `shoulder_yaw_joint` | 0.0140 | 0.0142 | 9.61 | 8.04 |
| `shoulder_pitch_joint` | 0.0298 | 0.0598 | 12.27 | 16.30 |
| `elbow_pitch_joint` | 0.0769 | 0.1058 | 4.35 | 6.65 |
| `wrist_pitch_joint` | 0.0509 | 0.0706 | 1.19 | 3.83 |
| `wrist_roll_joint` | 0.1573 | 0.0447 | 0.06 | 0.54 |

![Effort Payload Comparison](data/effort_payload_comparison.png)

**Gravity compensation (`gc_test_gc_off.csv` / `gc_test_gc_on.csv`, run via `gravity_comp_benchmark.py`):**

| Joint | GC OFF RMSE (rad) | GC ON RMSE (rad) | Change | GC ON Max |Torque| (Nm) |
| :--- | :---: | :---: | :---: | :---: |
| `shoulder_yaw_joint` | 0.0683 | 0.0815 | -19.4% | 30.52 |
| `shoulder_pitch_joint` | 0.0734 | 0.0693 | 5.5% | 35.00 |
| `elbow_pitch_joint` | 0.1763 | 0.0976 | 44.6% | 35.00 |
| `wrist_pitch_joint` | 0.1734 | 0.1040 | 40.0% | 27.31 |
| `wrist_roll_joint` | 0.2525 | 0.1574 | 37.7% | 19.71 |

![Gravity Compensation Comparison](data/gc_comparison.png)

*Note (WP 4):* `effort_p*.csv` and `gc_test_*.csv` store summary metrics (RMSE, max error, torque) only; step-response overshoot and settling time are not logged in these summary CSVs (position-mode time-series `.mcap` bags are stored under `data/run_*`).

## Extended Work — Dual-Arm & Cooperative Manipulation

Run Mirror (Session A) and Cooperative (Session B) as **separate simulation sessions**; stop the active launch with `Ctrl+C` before switching worlds.

### Session A — Mirror Leader-Follower & Closed-Loop Pick-and-Place
```bash
# Terminal 1 (Gazebo)
ros2 launch modular_arm_description dual_arm.launch.py world:=mirror
# Terminal 2 (Follower logger)
python3 ~/modular_arm_ws/data/follower_node.py --mode mirror --grip-mode boost --eval-model box_R --csv ~/modular_arm_ws/data/cl_leader_follower_mirror.csv
# Terminal 3 (Closed-loop leader)
python3 ~/modular_arm_ws/data/closed_loop_pick_place.py --world mirror --arm left_arm --tol-mm 12.0
```

### Session B — Cooperative Bimanual Transport (`shared_box`, 55 mm (X) x 540 mm (Y) x 55 mm (Z), 0.20 kg)
```bash
# Terminal 1 (Gazebo)
ros2 launch modular_arm_description dual_arm.launch.py world:=coop
# Terminal 2 (Bimanual runner)
python3 ~/modular_arm_ws/data/coop_bimanual.py --grip-yaw 90
```

### 1. Mirror Leader-Follower RMSE (`4593` samples)

| Joint | Before (`leader_follower_mirror.csv`) | After (`cl_leader_follower_mirror.csv`) |
| :--- | :---: | :---: |
| `shoulder_yaw_joint` | 1.21° | 0.77° |
| `shoulder_pitch_joint` | 0.92° | 0.59° |
| `elbow_pitch_joint` | 1.96° | 1.46° |
| `wrist_pitch_joint` | 4.83° | 3.41° |
| `wrist_roll_joint` | 1.21° | 0.77° |

![Mirror RMSE Comparison](data/rmse_comparison.png)

### 2. Closed-Loop Pick-and-Place (`closed_loop_metrics.csv`, `box_L`)

| Metric / Criterion | Threshold / Definition | Logged Value |
| :--- | :---: | :---: |
| **Task-level placement pass rate** | `<= 12.0 mm` acceptance gate | **`5/6`** (R1 failed at `21.41 mm`) |
| **WP 5 endpoint precision target** | `<= 2.0 mm` endpoint target (separate from 12 mm gate) | Moving passes: `1.60 mm (range 0.90-1.97 mm, n=4)`; latest R6: `1.90 mm` |
| **In-place lift/drop run (R5)** | `pick` within 20 mm of `dst` | Excluded from moving mean (`n=1`) |

![Closed-Loop Pick-and-Place Accuracy](data/closed_loop_accuracy.png)

### 3. Cooperative Bimanual Transport (Chronological Development)

- **v1 pre-fix (`coop_metrics_v1.csv`, direct `Retract_Home`):** `0/1` pass, `82.04 mm` push error (fixed by adding vertical `Retract_Up`).
- **v2 nominal repeatability (`coop_metrics.csv`, n=10):** `10/10` pass, joint-state-based grasp verification (indirect proxy, non-contact) `10/10`, drops `0`, lift `70.08 ± 0.01 mm` (max sag `0.00 mm`), XY err `0.09 ± 0.08 mm` (max `0.28 mm`), max roll `0.04°`, max pitch `0.00°`, max `z_err` `0.00 mm`, max tilt `0.00°`, max `yaw_err` `0.00°`.
- **Robustness (`coop_robustness.csv`, 8/10 total):** uncompensated `6/8` (logged pre-`c0078f5`, max passing `carry_sag_mm = 0.24 mm`, safe `JAM` abort on `yaw±3°`); with `--use-box-yaw` full-trajectory propagation (`c0078f5`, `carry_sag_tol = 10.0 mm`) `2/2`. `yaw_err_deg` logs `|end_yaw - start_yaw|`. Kinematic reach limit for `--use-box-yaw` at `dst_x=0.35 m` is ~`±11°` (`L2+L3=0.550 m`).

| Case | Grasp (`L/R`) | Lift (mm) | CarrySag (mm) | Max Roll (°) | XY Err (mm) | Pass |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `nominal` | `OK/OK` | 70.08 | 0.07 | 0.02 | 0.16 | 1 |
| `dx+5_dy+5` | `OK/OK` | 70.08 | 0.07 | 0.02 | 0.06 | 1 |
| `dx-5_dy-5` | `OK/OK` | 70.09 | 0.08 | 0.03 | 0.11 | 1 |
| `yaw+3deg` | `JAM/JAM` | 0.0 | 0.0 | 0.0 | 100.08 | 0 |
| `yaw-3deg` | `JAM/OK` | 0.0 | 0.0 | 0.0 | 106.21 | 0 |
| `short_0.30` | `OK/OK` | 70.02 | 0.01 | 0.02 | 0.02 | 1 |
| `far_0.38` | `OK/OK` | 70.26 | 0.24 | 0.02 | 2.05 | 1 |
| `lat_y+0.04` | `OK/OK` | 70.1 | 0.09 | 0.02 | 0.08 | 1 |
| `yaw3.0_comp` | `OK/OK` | 70.09 | 0.08 | 0.02 | 0.11 | 1 |
| `yaw-3.0_comp` | `OK/OK` | 70.09 | 0.08 | 0.02 | 0.03 | 1 |

![Cooperative Transport Performance](data/coop_performance.png)

## Repository Guide (`data/` kept flat to preserve script paths)

| Category | Examples |
| :--- | :--- |
| Single-arm scripts & bags | `analyze.py`, `benchmark_4v6.py`, `effort_payload_test.py`, `gravity_comp_benchmark.py`, `run_*/*.mcap` |
| Extended-work scripts | `follower_node.py`, `closed_loop_pick_place.py`, `coop_bimanual.py`, `update_readme.py` |
| Experiment CSV logs | `results_4dof/6dof.csv`, `effort_p00/p15.csv`, `gc_test_*.csv`, `closed_loop_metrics.csv`, `coop_metrics*.csv`, `coop_robustness.csv` |
| Thesis figures (300 DPI) | `benchmark_4v6_comparison.png`, `effort_payload_comparison.png`, `gc_comparison.png`, `rmse_comparison.png`, `closed_loop_accuracy.png`, `coop_performance.png` |

*Note:* `src/modular_arm_description/src/` is an empty default directory from the `ament_cmake` template.

## Future Work

- Add contact/tactile sensors and migrate finger joints to `effort_controllers/JointGroupEffortController` for direct force regulation.
- Add closed-loop roll/height leveling and impedance control during bimanual transport.
- Integrate collision-free motion planning (e.g., MoveIt 2) and validate on physical hardware.
