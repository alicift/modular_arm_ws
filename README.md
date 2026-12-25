# Modular Robotic Manipulator System — Dual-Arm 6-DoF

ROS 2 Jazzy and Gazebo Harmonic (`gz-sim 8`) simulation framework featuring namespaced dual 6-DoF arms, joint-space **mirror leader-follower** control, `gz.transport13` **closed-loop pick-and-place**, and **cooperative bimanual transport** (`shared_box`, 55 x 540 x 55 mm, 0.20 kg).

## Project Scope & Maturity

| Capability | Status | Notes |
| :--- | :--- | :--- |
| Single-arm 4/6-DoF | Implemented | URDF/Xacro, IK, `ros2_control` |
| Dual-arm namespaced infra | Implemented | Independent `/left_arm` & `/right_arm` controllers & TF prefixes |
| Mirror leader-follower | Logged | Joint-space mirroring (`q1 -> -q1`, `q5 -> -q5`, swapped fingers) |
| Closed-loop pick-and-place | Logged | Direct `gz.transport13` pose, `/clock` sync, 3-state retry, 12 mm tolerance |
| Cooperative bimanual transport | Logged | Synchronized Cartesian trajectory + passive `gz.transport13` verification |
| Active force/impedance & hardware | Future work | Fingers run in `position` mode; simulation-only |

## Quick Start

```bash
cd ~/modular_arm_ws && colcon build --symlink-install
source /opt/ros/jazzy/setup.bash && source ~/modular_arm_ws/install/setup.bash

# Mirror leader-follower (use separate terminals)
ros2 launch modular_arm_description dual_arm.launch.py world:=mirror
python3 ~/modular_arm_ws/data/follower_node.py --mode mirror --grip-mode boost --eval-model box_R --csv ~/modular_arm_ws/data/cl_leader_follower_mirror.csv
python3 ~/modular_arm_ws/data/closed_loop_pick_place.py --world mirror --arm left_arm --tol-mm 12.0

# Cooperative bimanual transport
ros2 launch modular_arm_description dual_arm.launch.py world:=coop
python3 ~/modular_arm_ws/data/coop_bimanual.py --grip-yaw 90
```

## Verified Metrics (Generated from CSV Logs)

### 1. Mirror Leader-Follower RMSE (`4593` samples)

| Joint | Before (`leader_follower_mirror.csv`) | After (`cl_leader_follower_mirror.csv`) |
| :--- | :---: | :---: |
| `shoulder_yaw_joint` | 1.21° | 0.77° |
| `shoulder_pitch_joint` | 0.92° | 0.59° |
| `elbow_pitch_joint` | 1.96° | 1.46° |
| `wrist_pitch_joint` | 4.83° | 3.41° |
| `wrist_roll_joint` | 1.21° | 0.77° |

![Mirror Leader-Follower RMSE Comparison](data/rmse_comparison.png)

### 2. Closed-Loop Pick-and-Place (`closed_loop_metrics.csv`, <= 12.0 mm)

- **Classified pass rate:** `5/6`
- **Latest run:** model `box_L`, lift `85.5 mm`, error `1.9 mm`, success `1`

### 3. Cooperative Bimanual Transport (`coop_metrics.csv`, <= 12.0 mm)

- **Pre-fix baseline (direct `Retract_Home` collision):** `1` run, error `82.04 mm` (`success=0`)
- **Post-fix (`Retract_Up` added):** `3/3` pass, mean lift `70.08 mm`, error `0.10 ± 0.04 mm`, max roll `0.03°`, max pitch `0.00°`, drops `0`

## Future Work

- Migrate finger joints to `effort_controllers/JointGroupEffortController` for direct grasp-force regulation.
- Add closed-loop roll/height leveling and impedance control during bimanual transport.
- Validate kinematic and control pipelines on physical hardware.
