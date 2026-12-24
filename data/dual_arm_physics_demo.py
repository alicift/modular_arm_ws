#!/usr/bin/env python3
import math
import sys
import time

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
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
        raise ValueError(f"Hedef erisim disinda: d={d:.3f} m")
    cos_q3 = max(-1.0, min(1.0, (d * d - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)))
    q3 = math.acos(cos_q3)
    alpha = math.atan2(rw, dz)
    beta = math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3))
    q2 = alpha - beta
    q4 = phi - q2 - q3
    return [q1, q2, q3, q4, q1, 0.0]


def make_traj(arm_q, finger_q: float, duration_s: float) -> JointTrajectory:
    msg = JointTrajectory()
    msg.joint_names = JOINT_NAMES
    pt = JointTrajectoryPoint()
    pt.positions = list(arm_q) + [finger_q, finger_q]
    sec = int(duration_s)
    nsec = int(round((duration_s - sec) * 1e9))
    pt.time_from_start = Duration(sec=sec, nanosec=nsec)
    msg.points = [pt]
    return msg


class DualArmPhysicsDemo(Node):
    def __init__(self):
        super().__init__('dual_arm_physics_demo')
        self.pub_l = self.create_publisher(
            JointTrajectory, '/left_arm/joint_trajectory_controller/joint_trajectory', 10
        )
        self.pub_r = self.create_publisher(
            JointTrajectory, '/right_arm/joint_trajectory_controller/joint_trajectory', 10
        )
        self.fingers = {'left_arm': None, 'right_arm': None}
        self.create_subscription(JointState, '/left_arm/joint_states', lambda m: self._js_cb('left_arm', m), 10)
        self.create_subscription(JointState, '/right_arm/joint_states', lambda m: self._js_cb('right_arm', m), 10)

    def _js_cb(self, ns: str, msg: JointState):
        idx = {n: i for i, n in enumerate(msg.name)}
        if 'left_finger_joint' in idx and 'right_finger_joint' in idx:
            self.fingers[ns] = (
                msg.position[idx['left_finger_joint']],
                msg.position[idx['right_finger_joint']],
            )

    def wait_for_ready(self):
        while rclpy.ok():
            subs_ok = self.pub_l.get_subscription_count() > 0 and self.pub_r.get_subscription_count() > 0
            js_ok = self.fingers['left_arm'] is not None and self.fingers['right_arm'] is not None
            if subs_ok and js_ok:
                return
            self.get_logger().info('Her iki kolun controller ve joint_states baglantisi bekleniyor...')
            rclpy.spin_once(self, timeout_sec=0.3)

    def move_both(self, name: str, q_l, f_l: float, q_r, f_r: float, duration_s: float, settle_s: float = 0.5):
        self.get_logger().info(f'-> {name} | grip L={f_l:.4f} R={f_r:.4f}')
        self.pub_l.publish(make_traj(q_l, f_l, duration_s))
        self.pub_r.publish(make_traj(q_r, f_r, duration_s))
        end = time.time() + duration_s + settle_s
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def log_fingers(self, stage: str):
        fl = self.fingers['left_arm']
        fr = self.fingers['right_arm']
        self.get_logger().info(
            f'[{stage}] olculen parmaklar | L=({fl[0]:.4f}, {fl[1]:.4f}) | R=({fr[0]:.4f}, {fr[1]:.4f})'
        )


def main():
    q_home = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    # Dunya -> lokal donusum: left_arm origin (0, -0.30, 0), right_arm origin (0, +0.30, 0)
    l_app  = solve_ik(0.30, -0.16, 0.365)
    l_pick = solve_ik(0.30, -0.16, 0.2775)
    l_dapp = solve_ik(0.30,  0.12, 0.365)
    l_put  = solve_ik(0.30,  0.12, 0.281)

    r_app  = solve_ik(0.30, -0.12, 0.365)
    r_pick = solve_ik(0.30, -0.12, 0.2775)
    r_dapp = solve_ik(0.30,  0.16, 0.365)
    r_put  = solve_ik(0.30,  0.16, 0.281)

    rclpy.init()
    node = DualArmPhysicsDemo()
    node.wait_for_ready()
    try:
        node.move_both('Home',       q_home, FINGER_OPEN,  q_home, FINGER_OPEN,  2.0)
        node.move_both('Approach',   l_app,  FINGER_OPEN,  r_app,  FINGER_OPEN,  2.5)
        node.move_both('Descend',    l_pick, FINGER_OPEN,  r_pick, FINGER_OPEN,  2.5)
        node.move_both('Close',      l_pick, FINGER_CLOSE, r_pick, FINGER_CLOSE, 1.5, settle_s=1.2)
        node.log_fingers('Sikistirma Sonrasi')
        node.move_both('Lift',       l_app,  FINGER_CLOSE, r_app,  FINGER_CLOSE, 4.0)
        node.log_fingers('Kaldirma Sonrasi')
        node.move_both('Move_Dst',   l_dapp, FINGER_CLOSE, r_dapp, FINGER_CLOSE, 3.5)
        node.move_both('Place',      l_put,  FINGER_CLOSE, r_put,  FINGER_CLOSE, 2.5)
        node.move_both('Open',       l_put,  FINGER_OPEN,  r_put,  FINGER_OPEN,  1.2)
        node.move_both('Retract',    l_dapp, FINGER_OPEN,  r_dapp, FINGER_OPEN,  2.0)
        node.move_both('Home_End',   q_home, FINGER_OPEN,  q_home, FINGER_OPEN,  2.5)
        node.get_logger().info('Cift kollu saf fizik Pick & Place tamamlandi.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
