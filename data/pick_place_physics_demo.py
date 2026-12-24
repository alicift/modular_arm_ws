#!/usr/bin/env python3
import math
import time

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINT_NAMES = [
    'shoulder_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint',
    'wrist_pitch_joint', 'wrist_roll_joint', 'wrist_yaw_joint',
    'left_finger_joint', 'right_finger_joint',
]

L_BASE, L2, L3, L_EE = 0.300, 0.300, 0.250, 0.312
FINGER_OPEN = 0.000
FINGER_CLOSE = 0.0195  # 0.0170 temas + 2.5 mm sikistirma hedefi


def solve_ik(x: float, y: float, z: float, phi_deg: float = 180.0):
    q1 = math.atan2(y, x)
    r = math.hypot(x, y)
    phi = math.radians(phi_deg)
    rw = r - L_EE * math.sin(phi)
    zw = z - L_EE * math.cos(phi)
    dz = zw - L_BASE
    d = math.hypot(rw, dz)
    if d > (L2 + L3 - 1e-4) or d < abs(L2 - L3) + 1e-4:
        raise ValueError(f"Hedef erisim disinda: d={d:.3f} m")
    cos_q3 = max(-1.0, min(1.0, (d * d - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)))
    q3 = math.acos(cos_q3)
    alpha = math.atan2(rw, dz)
    beta = math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3))
    q2 = alpha - beta
    q4 = phi - q2 - q3
    return [q1, q2, q3, q4, q1, 0.0]


class PhysicsPickPlace(Node):
    def __init__(self):
        super().__init__('pick_place_physics_demo')
        self.pub = self.create_publisher(
            JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10
        )

    def wait_for_subscriber(self):
        while self.pub.get_subscription_count() == 0 and rclpy.ok():
            self.get_logger().info('joint_trajectory_controller bekleniyor...')
            rclpy.spin_once(self, timeout_sec=0.3)

    def move_to(self, name: str, arm_q, finger_q: float, duration_s: float, settle_s: float = 0.5):
        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        pt = JointTrajectoryPoint()
        pt.positions = list(arm_q) + [finger_q, finger_q]
        sec = int(duration_s)
        nsec = int((duration_s - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        msg.points = [pt]

        self.get_logger().info(f'-> {name} | grip={finger_q:.4f}')
        self.pub.publish(msg)
        end = time.time() + duration_s + settle_s
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)


def main():
    q_home   = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    q_a_app  = solve_ik(0.32, -0.18, 0.365, phi_deg=180.0)
    q_a_pick = solve_ik(0.32, -0.18, 0.2775, phi_deg=180.0)
    q_b_app  = solve_ik(0.32,  0.18, 0.365, phi_deg=180.0)
    q_b_put  = solve_ik(0.32,  0.18, 0.281, phi_deg=180.0)

    rclpy.init()
    node = PhysicsPickPlace()
    node.wait_for_subscriber()
    try:
        node.move_to('Home',       q_home,   FINGER_OPEN,  2.0)
        node.move_to('A_Approach', q_a_app,  FINGER_OPEN,  2.5)
        node.move_to('A_Pick',     q_a_pick, FINGER_OPEN,  2.5)
        node.move_to('A_Close',    q_a_pick, FINGER_CLOSE, 1.5, settle_s=0.8)
        node.move_to('A_Lift',     q_a_app,  FINGER_CLOSE, 3.0)
        node.move_to('B_Approach', q_b_app,  FINGER_CLOSE, 3.5)
        node.move_to('B_Place',    q_b_put,  FINGER_CLOSE, 2.5)
        node.move_to('B_Open',     q_b_put,  FINGER_OPEN,  1.2)
        node.move_to('B_Lift',     q_b_app,  FINGER_OPEN,  2.0)
        node.move_to('Home_End',   q_home,   FINGER_OPEN,  2.5)
        node.get_logger().info('Saf fiziksel Pick & Place tamamlandi.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
