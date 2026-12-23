# Modular Robotic Manipulator System (ROS 2 Jazzy & Gazebo Harmonic)

Design, development, and control of a parametric modular robotic manipulator supporting **4-DoF** and **6-DoF** configurations from a single Xacro/URDF codebase, validated in **Gazebo Harmonic** with `ros2_control`.

## Key Features
- **Modular Xacro/URDF:** Switch between `dof:=4` and `dof:=6`, configure end-effector `payload` (0.0-1.5 kg), and toggle control modes (`position` vs. `effort`/PID) via launch arguments.
- **Kinematics:** Analytical 6-DoF FK verified against TF2 (`0.000000 mm` max error) and Damped Least-Squares IK achieving **50/50 (100%)** convergence.
- **Control & Benchmarking:** Automated tracking error, RTF, and peak joint torque analysis under kinematic and dynamic interfaces.

## Benchmark Summary
| Metric | Result | Target |
|---|---|---|
| 6-DoF FK - TF2 Max Error | `0.000000 mm` | `< 0.1 mm` |
| 6-DoF DLS-IK Convergence (N=50) | `50/50 (100.0%)` | `>= 98%` |
| 4-DoF vs 6-DoF Mean RMSE (N=10) | `0.000031 / 0.000028 rad` | `< 0.015 rad` |
| Real-Time Factor (RTF) | `0.999 +/- 0.000` | `>= 0.90` |
| Control Loop Stability (>15 ms gaps) | `0` (~100 Hz) | `0` |

## Dynamic Payload Test (Effort / PID Mode)
- `shoulder_pitch_joint`: RMSE `0.02985 -> 0.05980 rad`, peak torque `12.27 -> 16.30 Nm` (+32.8%)
- `elbow_pitch_joint`: RMSE `+37.6%`, peak torque `4.35 -> 6.65 Nm` (+52.9%)
- `wrist_pitch_joint`: RMSE `+38.7%`, peak torque `1.19 -> 3.83 Nm` (3.2x)

## Generated Figures
- `data/ik_benchmark_comparison.png`
- `data/benchmark_4v6_comparison.png`
- `data/effort_payload_comparison.png`
- `data/workspace_4v6_3d.png`
- `data/quintic_path_3d.png`

## Quick Start
`colcon build --packages-select modular_arm_description && source install/setup.bash`
`ros2 launch modular_arm_description gazebo.launch.py dof:=6 gain:=1.0 payload:=1.5 ctrl_mode:=position headless:=false`
