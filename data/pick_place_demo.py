#!/usr/bin/env python3
import math
import subprocess
import time

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINT_NAMES = [
    'shoulder_yaw_joint',
    'shoulder_pitch_joint',
    'elbow_pitch_joint',
    'wrist_pitch_joint',
    'wrist_roll_joint',
    'wrist_yaw_joint',
    'left_finger_joint',
    'right_finger_joint',
]

# URDF olculeri (metre)
L_BASE = 0.300   # 0.10 (base_link) + 0.20 (shoulder_yaw)
L2 = 0.300       # shoulder_pitch -> elbow_pitch
L3 = 0.250       # elbow_pitch -> wrist_pitch
L_EE = 0.312     # wrist_pitch -> turuncu ped merkezi (0.10+0.08+0.06+0.072)

# Parmak origin y = +-0.055 -> q=0.0'da ped acikligi 0.089 m, q=0.017'de 0.055 m (kutuya tam temas)
FINGER_OPEN = 0.000
FINGER_CLOSE = 0.017


def gz_topic_empty(topic: str, repeats: int = 3, interval_s: float = 0.25, logger=None):
    """Tek atista Gazebo Transport kesfi kacabildigi icin komutu tekrarli gonder."""
    for i in range(repeats):
        res = subprocess.run(
            ['gz', 'topic', '-t', topic, '-m', 'gz.msgs.Empty', '-p', ' '],
            capture_output=True,
            text=True,
            check=False,
        )
        if res.returncode != 0 and logger is not None:
            logger.warn(f'{topic} deneme {i+1}/{repeats} hata ({res.returncode}): {res.stderr.strip()}')
        if i < repeats - 1:
            time.sleep(interval_s)


def solve_ik(x: float, y: float, z: float, phi_deg: float = 180.0):
    """Duzlemsel analitik IK (dirsek yukari). phi_deg=180 tam dik asagi."""
    q1 = math.atan2(y, x)
    r = math.hypot(x, y)
    phi = math.radians(phi_deg)

    rw = r - L_EE * math.sin(phi)
    zw = z - L_EE * math.cos(phi)
    dz = zw - L_BASE

    d = math.hypot(rw, dz)
    if d > (L2 + L3 - 1e-4) or d < abs(L2 - L3) + 1e-4:
        raise ValueError(f"Hedef erisim disinda: d={d:.3f} m (max {L2 + L3:.3f} m)")

    cos_q3 = max(-1.0, min(1.0, (d * d - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)))
    q3 = math.acos(cos_q3)

    alpha = math.atan2(rw, dz)
    beta = math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3))
    q2 = alpha - beta
    q4 = phi - q2 - q3

    # Parmak yuzeylerini dunya Y eksenine (kutu yan yuzlerine) paralel tut
    q5 = q1
    return [q1, q2, q3, q4, q5, 0.0]


class PickPlaceDemo(Node):
    def __init__(self):
        super().__init__('pick_place_demo')
        self.pub = self.create_publisher(
            JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10
        )

    def wait_for_subscriber(self):
        while self.pub.get_subscription_count() == 0 and rclpy.ok():
            self.get_logger().info('joint_trajectory_controller baglantisi bekleniyor...')
            rclpy.spin_once(self, timeout_sec=0.3)

    def move_to(self, name: str, arm_q, finger_q: float, duration_s: float):
        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        pt = JointTrajectoryPoint()
        pt.positions = list(arm_q) + [finger_q, finger_q]
        sec = int(duration_s)
        nsec = int((duration_s - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        msg.points = [pt]

        self.get_logger().info(f'-> {name} | q={[round(v, 3) for v in arm_q]} | grip={finger_q:.3f}')
        self.pub.publish(msg)
        end = time.time() + duration_s + 0.5
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)


def main():
    q_home   = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    q_a_app  = solve_ik(0.32, -0.18, 0.360, phi_deg=180.0)
    q_a_pick = solve_ik(0.32, -0.18, 0.2775, phi_deg=180.0)
    q_b_app  = solve_ik(0.32,  0.18, 0.360, phi_deg=180.0)
    q_b_put  = solve_ik(0.32,  0.18, 0.280, phi_deg=180.0)

    rclpy.init()
    node = PickPlaceDemo()
    node.wait_for_subscriber()

    try:
        # Gazebo ve controller'lar tamamen aktifken kutuyu once kesin olarak serbest birak
        node.get_logger().info('*** Baslangic /gripper/detach gonderiliyor (6x) ***')
        gz_topic_empty('/gripper/detach', repeats=6, interval_s=0.35, logger=node.get_logger())
        time.sleep(0.8)

        node.move_to('Home',       q_home,   FINGER_OPEN,  2.0)
        node.move_to('A_Approach', q_a_app,  FINGER_OPEN,  2.5)
        node.move_to('A_Pick',     q_a_pick, FINGER_OPEN,  2.0)
        node.move_to('A_Close',    q_a_pick, FINGER_CLOSE, 1.0)

        node.get_logger().info('*** /gripper/attach gonderiliyor (3x) ***')
        gz_topic_empty('/gripper/attach', repeats=3, interval_s=0.15, logger=node.get_logger())
        time.sleep(0.4)

        node.move_to('A_Lift',     q_a_app,  FINGER_CLOSE, 2.0)
        node.move_to('B_Approach', q_b_app,  FINGER_CLOSE, 2.8)
        node.move_to('B_Place',    q_b_put,  FINGER_CLOSE, 2.0)

        node.get_logger().info('*** /gripper/detach gonderiliyor (4x) ***')
        gz_topic_empty('/gripper/detach', repeats=4, interval_s=0.15, logger=node.get_logger())
        time.sleep(0.4)

        node.move_to('B_Open',     q_b_put,  FINGER_OPEN,  1.0)
        node.move_to('B_Lift',     q_b_app,  FINGER_OPEN,  2.0)
        node.move_to('Home_End',   q_home,   FINGER_OPEN,  2.5)
        node.get_logger().info('Pick & Place tamamlandi.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
