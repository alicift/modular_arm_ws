# Modular Robotic Manipulator System — Dual-Arm 6-DoF

ROS 2 Jazzy & Gazebo Harmonic (`gz-sim 8`): namespaced dual 6-DoF arms, mirror leader-follower, `gz.transport13` closed-loop pick-and-place, and cooperative bimanual transport (`shared_box`, 55 mm (X) x 540 mm (Y) x 55 mm (Z), 0.20 kg).

## Project Scope & Maturity

| Capability | Status | Notes |
| :--- | :--- | :--- |
| Single-arm 4/6-DoF | Implemented | URDF/Xacro, IK, `ros2_control` |
| Dual-arm namespaced infra | Implemented | Independent `/left_arm` & `/right_arm` controllers & TF prefixes |
| Mirror leader-follower | Logged | Joint-space mirroring (`q1 -> -q1`, `q5 -> -q5`, swapped fingers) |
| Closed-loop pick-and-place | Logged | Direct `gz.transport13` pose, `/clock` sync, 3-state retry, 12 mm tol |
| Cooperative bimanual transport | Logged (v2) | Sync Cartesian trajectory, joint-state-based grasp verification (indirect proxy, non-contact), lift/carry drop, carry_sag_tol & tilt checks |
| Force/impedance, contact sensors & hardware | Future work | Position-controlled fingers; simulation-only |

## Quick Start

Run mirror and coop as **separate simulation sessions** (stop the active launch with `Ctrl+C` before switching worlds).

### Session A — Mirror Leader-Follower & Closed-Loop
```bash
# Terminal 1 (Gazebo)
ros2 launch modular_arm_description dual_arm.launch.py world:=mirror
# Terminal 2 (Follower logger)
python3 ~/modular_arm_ws/data/follower_node.py --mode mirror --grip-mode boost --eval-model box_R --csv ~/modular_arm_ws/data/cl_leader_follower_mirror.csv
# Terminal 3 (Closed-loop leader)
python3 ~/modular_arm_ws/data/closed_loop_pick_place.py --world mirror --arm left_arm --tol-mm 12.0
```

### Session B — Cooperative Bimanual Transport (stop Session A first)
```bash
# Terminal 1 (Gazebo)
ros2 launch modular_arm_description dual_arm.launch.py world:=coop
# Terminal 2 (Bimanual runner)
python3 ~/modular_arm_ws/data/coop_bimanual.py --grip-yaw 90
```

## Verified Metrics (CSV-Backed)

### 1. Mirror Leader-Follower RMSE (`4593` samples)

| Joint | Before (`leader_follower_mirror.csv`) | After (`cl_leader_follower_mirror.csv`) |
| :--- | :---: | :---: |
| `shoulder_yaw_joint` | 1.21° | 0.77° |
| `shoulder_pitch_joint` | 0.92° | 0.59° |
| `elbow_pitch_joint` | 1.96° | 1.46° |
| `wrist_pitch_joint` | 4.83° | 3.41° |
| `wrist_roll_joint` | 1.21° | 0.77° |

![Mirror RMSE Comparison](data/rmse_comparison.png)

### 2. Closed-Loop Pick-and-Place (`closed_loop_metrics.csv`, <= 12.0 mm)

- **Pass rate:** `5/6` | **Latest:** `box_L`, lift `85.5 mm`, err `1.9 mm`, success `1`

![Closed-Loop Pick-and-Place Accuracy](data/closed_loop_accuracy.png)

### 3. Cooperative Bimanual Transport (`coop_metrics.csv` v2, <= 12.0 mm)

- **Archived v1 pre-fix (`coop_metrics_v1.csv`, direct `Retract_Home`):** err `82.04 mm` (`success=0`)
- **v2 (`Retract_Up` + dual checks):** pass `10/10`, grasp proxy `10/10`, drops `0`
- **Motion & pose:** lift `70.08 ± 0.01 mm` (max sag `0.00 mm`), XY err `0.09 ± 0.08 mm` (max `0.28 mm`)
- **Tilt & end error:** max roll `0.04°`, max pitch `0.00°`, max `z_err` `0.00 mm`, max tilt `0.00°`, max `yaw_err` `0.00°`

![Cooperative Transport Performance](data/coop_performance.png)

### 4. Cooperative Robustness Sweep (`coop_robustness.csv`)

- **Uncompensated:** `6/8` pass (`yaw±3°` triggered safe `JAM` abort before lift)
- **With `--use-box-yaw` (full trajectory propagation):** `2/2` pass (`yaw_err_deg` logs `|end_yaw - start_yaw|`)

Note: the 8 uncompensated rows were logged prior to `c0078f5` (max passing `carry_sag_mm` = 0.24 mm, well below the 10.0 mm gate added in `c0078f5`), while the 2 `*_comp` rows were re-run on `c0078f5`.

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

## Future Work

- Migrate finger joints to `effort_controllers/JointGroupEffortController` and add contact sensors.
- Add closed-loop roll/height leveling and impedance control during bimanual transport.
- Validate control pipelines on physical hardware.
