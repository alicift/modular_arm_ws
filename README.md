# Modular Robotic Manipulator System — Dual-Arm 6-DoF & Closed-Loop Control

**Design, Development, and Control of a Modular Robotic Manipulator System**
A ROS 2 Jazzy and Gazebo Harmonic (`gz-sim 8`) simulation environment featuring namespaced dual 6-DoF manipulators, joint-space **mirror leader–follower** control, and **closed-loop pick-and-place** via direct `gz.transport13` pose tracking.

## Key Features

- **Dual-Arm Namespaced Architecture:** Independent `/left_arm` and `/right_arm` namespaces with dedicated `controller_manager`, `joint_trajectory_controller`, `joint_state_broadcaster`, and TF prefixes.
- **Mirror Leader–Follower:** `follower_node.py` reads `/left_arm/joint_states` at `~22.7–25 Hz`, applies a low-pass filter (`alpha=0.85`), and mirrors the motion (`q1 -> -q1`, `q5 -> -q5`, swapped fingers) onto `/right_arm`.
- **Direct Gazebo Pose Tracking (`gz.transport13`):** Subscribes directly to `/world/dual_arm_world/dynamic_pose/info` for real-time object pose and yaw feedback.
- **Sim-Time (`/clock`) Synchronization:** Prevents premature trajectory cut-offs under reduced real-time factor (`RTF ≈ 0.497`).
- **3-State Smart Retry (`JAM` / `MISS` / `SLIP`):** Uses a `FINGER_OPEN = 0.003 m` floor to avoid the `lower=0.0` + `q5 != 0` solver lock, re-reads pose on miss, and steps grip force up on slip.
- **Tolerance-Based Success:** `closed_loop_pick_place.py` evaluates CSV `success` against `--tol-mm` (default `12.0 mm`) instead of lift-only completion.

## Build & Run

```bash
cd ~/modular_arm_ws && colcon build --symlink-install
source /opt/ros/jazzy/setup.bash && source ~/modular_arm_ws/install/setup.bash

# Terminal 1: Mirror simulation world
ros2 launch modular_arm_description dual_arm.launch.py world:=mirror

# Terminal 2: Mirror Follower (with passive box_R evaluation)
python3 ~/modular_arm_ws/data/follower_node.py --mode mirror --grip-mode boost --eval-model box_R --csv ~/modular_arm_ws/data/cl_leader_follower_mirror.csv

# Terminal 3: Closed-Loop Leader
python3 ~/modular_arm_ws/data/closed_loop_pick_place.py --world mirror --arm left_arm
### 2) Sonuç tablosunu ve kapanışı ekle (`>>`):

```bash
cat << 'EOF' >> ~/modular_arm_ws/README.md

## Verified Performance Metrics

| Joint / Metric | Before (`leader_follower_mirror.csv`) | After (`cl_leader_follower_mirror.csv`) | Change |
| :--- | :---: | :---: | :---: |
| `shoulder_yaw_joint` RMSE | `3.21°` | **`1.28°`** (`0.0223 rad`) | **-60%** |
| `shoulder_pitch_joint` RMSE | `2.44°` | **`1.08°`** (`0.0188 rad`) | **-56%** |
| `elbow_pitch_joint` RMSE | `5.22°` | **`2.99°`** (`0.0522 rad`) | **-43%** |
| `wrist_pitch_joint` RMSE | `12.84°` | **`6.70°`** (`0.1170 rad`) | **-48%** |
| `wrist_roll_joint` RMSE | `3.21°` | **`1.28°`** (`0.0223 rad`) | **-60%** |
| `box_R` Lift Height | `~52.7 mm` | **`85.5 mm`** (`0.277 -> 0.363 m`) | Full lift |
| `box_R` Placement Error | `~21–23 mm` | **`0.5 mm`** (`0.300, 0.181`) | **~44× reduction** |

## Roadmap

- Migrate finger joints from `position` mode to `effort_controllers/JointGroupEffortController` for direct grasp-force control.
- Implement **cooperative bimanual manipulation** (both arms grasping and transporting a shared object together).
