#!/usr/bin/env python3
import math
import sys
import time

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from rosgraph_msgs.msg import Clock
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINT_NAMES = [
    'shoulder_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint',
    'wrist_pitch_joint', 'wrist_roll_joint', 'wrist_yaw_joint',
    'left_finger_joint', 'right_finger_joint',
]

L_BASE, L2, L3, L_EE = 0.300, 0.300, 0.250, 0.312
FINGER_OPEN = 0.000
FINGER_CLOSE = float(sys.argv[1]) if len(sys.argv) > 1 else 0.024


def solve_ik(x: float, y: float, z: float, phi_deg: float = 180.0):
    q1 = math.atan2(y, x)
    r = math.hypot(x, y)
    phi = math.radians(phi_deg)
    rw = r - L_EE * math.sin(phi)
    zw = z - L_EE * math.cos(phi)
    dz = zw - L_BASE
    d = math.hypot(rw, dz)
    if d > (L2 + L3 - 1e-4) or d < abs(L2 - L3) + 1e-4:
        raise ValueError(f'Hedef erisim disinda: d={d:.3f} m')
    cos_q3 = max(-1.0, min(1.0, (d * d - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)))
    q3 = math.acos(cos_q3)
    alpha = math.atan2(rw, dz)
    beta = math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3))
    q2 = alpha - beta
    q4 = phi - q2 - q3
    return [q1, q2, q3, q4, q1, 0.0]


class LeaderNode(Node):
    def __init__(self):
        super().__init__('leader_pick_place')
        # Yalnizca left_arm'a yayin yapar; right_arm tamamen bagimsiz follower node'da calisir
        self.sim_t = None
        self.create_subscription(Clock, '/clock', self._cb_clock, 20)
        self.pub = self.create_publisher(
            JointTrajectory, '/left_arm/joint_trajectory_controller/joint_trajectory', 10
        )

    def _cb_clock(self, msg: Clock):
        self.sim_t = msg.clock.sec + msg.clock.nanosec * 1e-9

    def wait_ready(self):
        while (self.pub.get_subscription_count() == 0 or self.sim_t is None) and rclpy.ok():
            self.get_logger().info('/left_arm controller ve /clock bekleniyor...')
            rclpy.spin_once(self, timeout_sec=0.3)

    def move_to(self, name: str, arm_q, finger_q: float, duration_s: float, settle_s: float = 0.6):
        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        pt = JointTrajectoryPoint()
        pt.positions = list(arm_q) + [finger_q, finger_q]
        sec = int(duration_s)
        nsec = int(round((duration_s - sec) * 1e9))
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        msg.points = [pt]
        self.get_logger().info(f'Lider -> {name} | grip={finger_q:.4f}')
        self.pub.publish(msg)
        end_sim = self.sim_t + duration_s + settle_s
        while self.sim_t < end_sim and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    q_home = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    l_app  = solve_ik(0.30, -0.16, 0.365)
    l_pick = solve_ik(0.30, -0.16, 0.2775)
    l_dapp = solve_ik(0.30,  0.12, 0.365)
    l_put  = solve_ik(0.30,  0.12, 0.281)

    rclpy.init()
    node = LeaderNode()
    node.wait_ready()
    try:
        node.move_to('Home',     q_home, FINGER_OPEN,  2.0)
        node.move_to('Approach', l_app,  FINGER_OPEN,  2.8)
        node.move_to('Descend',  l_pick, FINGER_OPEN,  2.8)
        node.move_to('Close',    l_pick, FINGER_CLOSE, 1.5, settle_s=1.2)
        node.move_to('Lift',     l_app,  FINGER_CLOSE, 4.0)
        node.move_to('Move_Dst', l_dapp, FINGER_CLOSE, 4.0)
        node.move_to('Place',    l_put,  FINGER_CLOSE, 2.8)
        node.move_to('Open',     l_put,  FINGER_OPEN,  1.4, settle_s=0.8)
        node.move_to('Retract',  l_dapp, FINGER_OPEN,  2.2)
        node.move_to('Home_End', q_home, FINGER_OPEN,  2.8)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
