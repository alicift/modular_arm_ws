# Modular Robotic Manipulator System — Dual-Arm 6-DoF

ROS 2 Jazzy & Gazebo Harmonic (gz-sim 8) dual 6-DoF workspace with mirror leader-follower and direct gz.transport13 closed-loop pick-and-place.

## Status
- Single-arm 4/6-DoF: Advanced | Dual-arm infra: Implemented | Mirror leader-follower: Logged | Closed-loop pick-and-place: Verified | Cooperative bimanual & hardware: Pending

## Run
1. ros2 launch modular_arm_description dual_arm.launch.py world:=mirror
2. python3 ~/modular_arm_ws/data/follower_node.py --mode mirror --grip-mode boost --eval-model box_R --csv ~/modular_arm_ws/data/cl_leader_follower_mirror.csv
3. python3 ~/modular_arm_ws/data/closed_loop_pick_place.py --world mirror --arm left_arm --tol-mm 12.0

## Metrics (CSV-Backed)
- cl_leader_follower_mirror.csv RMSE: shoulder_yaw 1.28 deg, shoulder_pitch 1.08 deg, elbow_pitch 2.99 deg, wrist_pitch 6.70 deg, wrist_roll 1.28 deg (vs legacy 3.21, 2.44, 5.22, 12.84, 3.21 deg).
- closed_loop_metrics.csv (<= 12.0 mm): latest box_R rise 85.5 mm, error 0.9 mm, success=1; legacy 21.41 mm reclassified as success=0.
