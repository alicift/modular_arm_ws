#!/usr/bin/env python3
import math
import select
import sys
import termios
import tty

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
STEP = 0.02

HELP = """
=== Canli Klavye Lider Teleoperasyon (/left_arm) ===
  w / s : +X / -X  (2 cm)
  a / d : +Y / -Y  (2 cm)
  r / f : +Z / -Z  (2 cm)
  o     : Gripper ac (0.000)
  c     : Gripper kapat (0.024)
  h     : Home pozisyonu
  q     : Cikis
"""


def solve_ik(x: float, y: float, z: float, phi_deg: float = 180.0):
    q1 = math.atan2(y, x)
    r = math.hypot(x, y)
    phi = math.radians(phi_deg)
    rw = r - L_EE * math.sin(phi)
    zw = z - L_EE * math.cos(phi)
    dz = zw - L_BASE
    d = math.hypot(rw, dz)
    if d > (L2 + L3 - 1e-4) or d < abs(L2 - L3) + 1e-4:
        raise ValueError(f'Erisim disinda: d={d:.3f} m')
    cos_q3 = max(-1.0, min(1.0, (d * d - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)))
    q3 = math.acos(cos_q3)
    alpha = math.atan2(rw, dz)
    beta = math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3))
    q2 = alpha - beta
    q4 = phi - q2 - q3
    return [q1, q2, q3, q4, q1, 0.0]


def get_key(timeout=0.1):
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    if rlist:
        return sys.stdin.read(1)
    return ''


class TeleopLeader(Node):
    def __init__(self):
        super().__init__('teleop_leader')
        self.pub = self.create_publisher(
            JointTrajectory, '/left_arm/joint_trajectory_controller/joint_trajectory', 10
        )

    def send(self, arm_q, finger_q: float, duration_s: float = 0.25):
        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        pt = JointTrajectoryPoint()
        pt.positions = list(arm_q) + [finger_q, finger_q]
        sec = int(duration_s)
        nsec = int(round((duration_s - sec) * 1e9))
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        msg.points = [pt]
        self.pub.publish(msg)


def main():
    x, y, z, grip = 0.30, -0.02, 0.365, 0.0
    rclpy.init()
    node = TeleopLeader()
    settings = termios.tcgetattr(sys.stdin)
    print(HELP)

    try:
        tty.setraw(sys.stdin.fileno())
        q = solve_ik(x, y, z)
        node.send(q, grip, duration_s=1.5)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            k = get_key(0.1).lower()
            if not k:
                continue
            if k == 'q' or k == '\x03':
                break
            nx, ny, nz, ng, dur = x, y, z, grip, 0.25
            if k == 'w': nx += STEP
            elif k == 's': nx -= STEP
            elif k == 'a': ny += STEP
            elif k == 'd': ny -= STEP
            elif k == 'r': nz += STEP
            elif k == 'f': nz -= STEP
            elif k == 'o': ng = 0.0; dur = 0.8
            elif k == 'c': ng = 0.024; dur = 0.8
            elif k == 'h':
                node.send([0.0]*6, 0.0, duration_s=2.0)
                print('\rHome gonderildi.                                ', end='', flush=True)
                continue
            else:
                continue

            if not (0.18 <= nx <= 0.48 and -0.28 <= ny <= 0.28 and 0.275 <= nz <= 0.48):
                print(f'\rSinir disi: ({nx:.2f}, {ny:.2f}, {nz:.2f})          ', end='', flush=True)
                continue
            try:
                q = solve_ik(nx, ny, nz)
            except ValueError as e:
                print(f'\r{e}                                  ', end='', flush=True)
                continue
            x, y, z, grip = nx, ny, nz, ng
            node.send(q, grip, duration_s=dur)
            print(f'\rHedef -> x={x:.2f} y={y:.2f} z={z:.3f} grip={grip:.3f}   ', end='', flush=True)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
