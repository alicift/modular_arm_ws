#!/usr/bin/env python3
"""Synchronized bimanual cooperative grasping & Cartesian transport with gz.transport13."""
import argparse, csv, math, threading, time
from pathlib import Path
import rclpy
from builtin_interfaces.msg import Duration, Time
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

NAMES = ['shoulder_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint',
         'wrist_pitch_joint', 'wrist_roll_joint', 'wrist_yaw_joint',
         'left_finger_joint', 'right_finger_joint']
BASE_L, BASE_R = (0.0, -0.30), (0.0, 0.30)
L_BASE, L2, L3, L_EE = 0.300, 0.300, 0.250, 0.312
FINGER_OPEN = 0.003  # Avoids lower=0.0 + q5!=0 DART lock

def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))

def solve_ik(base_xy, wx, wy, wz, grip_yaw_deg=0.0):
    lx, ly = wx - base_xy[0], wy - base_xy[1]
    q1 = math.atan2(ly, lx)
    r, dz = math.hypot(lx, ly), (wz + L_EE) - L_BASE
    d = math.hypot(r, dz)
    if d >= (L2 + L3 - 0.002):
        raise ValueError(f'Erisim disi: d={d:.3f} m @ ({wx:.3f},{wy:.3f},{wz:.3f})')
    c3 = max(-1.0, min(1.0, (d * d - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)))
    q3 = math.acos(c3)
    q2 = math.atan2(r, dz) - math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3))
    return [q1, q2, q3, math.pi - q2 - q3, wrap_pi(q1 - math.radians(grip_yaw_deg)), 0.0]

def quat_to_rpy_deg(q):
    sr = 2.0 * (q.w * q.x + q.y * q.z)
    cr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    sp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
    sy = 2.0 * (q.w * q.z + q.x * q.y)
    cy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.degrees(math.atan2(sr, cr)), math.degrees(math.asin(sp)), math.degrees(math.atan2(sy, cy))

class CoopNode(Node):
    def __init__(self, args):
        super().__init__('coop_bimanual_node')
        self.args = args
        self._lock = threading.Lock()
        self.clk, self.js_l, self.js_r, self.box = None, None, None, None
        self.rec, self.max_z, self.min_cz, self.max_roll, self.max_pitch = False, -1e9, 1e9, 0.0, 0.0
        self.pub_l = self.create_publisher(JointTrajectory, '/left_arm/joint_trajectory_controller/joint_trajectory', 10)
        self.pub_r = self.create_publisher(JointTrajectory, '/right_arm/joint_trajectory_controller/joint_trajectory', 10)
        self.create_subscription(Clock, '/clock', lambda m: setattr(self, 'clk', m.clock.sec + m.clock.nanosec * 1e-9), 10)
        self.create_subscription(JointState, '/left_arm/joint_states', lambda m: setattr(self, 'js_l', dict(zip(m.name, m.position))), 10)
        self.create_subscription(JointState, '/right_arm/joint_states', lambda m: setattr(self, 'js_r', dict(zip(m.name, m.position))), 10)
        self.gz = GzNode()
        if not self.gz.subscribe(Pose_V, args.pose_topic, self._cb_gz):
            raise RuntimeError(f'GZ aboneligi basarisiz: {args.pose_topic}')

    def _cb_gz(self, msg):
        for po in msg.pose:
            if po.name == self.args.model:
                r, p, y = quat_to_rpy_deg(po.orientation)
                st = (float(po.position.x), float(po.position.y), float(po.position.z), r, p, y)
                with self._lock:
                    self.box = st
                    if self.rec:
                        self.max_z = max(self.max_z, st[2])
                        self.min_cz = min(self.min_cz, st[2])
                        self.max_roll = max(self.max_roll, abs(r))
                        self.max_pitch = max(self.max_pitch, abs(p))

    def _mk_traj(self, wps, durs):
        msg = JointTrajectory()
        msg.header.stamp = Time(sec=0, nanosec=0)
        msg.joint_names = NAMES
        for (q, f), t in zip(wps, durs):
            sec = int(t)
            ns = int(round((t - sec) * 1e9))
            if ns >= 1000000000:
                sec += 1
                ns -= 1000000000
            pt = JointTrajectoryPoint()
            pt.positions = list(q) + [f, f]
            pt.time_from_start = Duration(sec=sec, nanosec=ns)
            msg.points.append(pt)
        return msg

    def wait_ready(self):
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            with self._lock:
                has_box = self.box is not None
            if self.pub_l.get_subscription_count() > 0 and self.pub_r.get_subscription_count() > 0 and self.clk is not None and self.js_l and self.js_r and has_box:
                return

    def wait_sim(self, dur_s):
        t_end = self.clk + dur_s
        while self.clk < t_end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.03)

    def send_pair(self, tag, ql, qr, f, dur, wait=0.4):
        ml = self._mk_traj([(ql, f)], [dur])
        mr = self._mk_traj([(qr, f)], [dur])
        self.pub_l.publish(ml)
        self.pub_r.publish(mr)
        self.get_logger().info(f'[{tag}] dur={dur:.1f}s f={f:.4f}')
        self.wait_sim(dur + wait)

    def send_cart_line(self, tag, p0, p1, half_span, f, dur, steps=10, wait=0.4):
        gy = self.args.grip_yaw
        wl, wr, ts = [], [], []
        for i in range(1, steps + 1):
            a = i / steps
            x, y, z = (p0[k] + (p1[k] - p0[k]) * a for k in range(3))
            wl.append((solve_ik(BASE_L, x, y - half_span, z, gy), f))
            wr.append((solve_ik(BASE_R, x, y + half_span, z, gy), f))
            ts.append(dur * a)
        ml, mr = self._mk_traj(wl, ts), self._mk_traj(wr, ts)
        self.pub_l.publish(ml)
        self.pub_r.publish(mr)
        self.get_logger().info(f'[{tag}] {steps} nokta | dur={dur:.1f}s | {p0}->{p1}')
        self.wait_sim(dur + wait)

    def get_box(self):
        with self._lock:
            return self.box

    def run_task(self):
        a = self.args
        self.wait_ready()
        b0 = self.get_box()
        bx, by, z_rest = b0[0], b0[1], b0[2]
        z_grasp, z_lift, z_app = z_rest + a.z_off, z_rest + a.z_off + a.lift, z_rest + a.z_off + 0.08
        hs, gy, H = a.half_span, a.grip_yaw, [0.0] * 6
        self.get_logger().info(f'Baslangic {a.model}: ({bx:.3f}, {by:.3f}, {z_rest:.3f}) roll={b0[3]:.1f} deg | yaw_cmd={gy:.1f}')
        self.send_pair('PreOpen_Home', H, H, FINGER_OPEN, 1.5, 0.3)
        self.send_pair('Approach', solve_ik(BASE_L, bx, by - hs, z_app, gy), solve_ik(BASE_R, bx, by + hs, z_app, gy), FINGER_OPEN, 2.2, 0.5)
        self.send_pair('Descend', solve_ik(BASE_L, bx, by - hs, z_grasp, gy), solve_ik(BASE_R, bx, by + hs, z_grasp, gy), FINGER_OPEN, 1.8, 0.5)
        self.send_pair('Grasp', solve_ik(BASE_L, bx, by - hs, z_grasp, gy), solve_ik(BASE_R, bx, by + hs, z_grasp, gy), a.grip, 1.5, 1.0)
        with self._lock:
            self.rec, self.max_z, self.min_cz, self.max_roll, self.max_pitch = True, z_rest, 1e9, 0.0, 0.0
        self.send_cart_line('Lift', (bx, by, z_grasp), (bx, by, z_lift), hs, a.grip, 2.2, steps=6, wait=0.5)
        with self._lock:
            self.min_cz = self.box[2]
        self.send_cart_line('Carry', (bx, by, z_lift), (a.dst_x, a.dst_y, z_lift), hs, a.grip, 3.6, steps=10, wait=0.6)
        with self._lock:
            self.rec = False
            lift_mm = (self.max_z - z_rest) * 1000.0
            min_cz, max_r, max_p = self.min_cz, self.max_roll, self.max_pitch
        b_ca = self.get_box(); self.get_logger().info(f'  [POSE Carry]   ({b_ca[0]:.3f}, {b_ca[1]:.3f}, {b_ca[2]:.3f})')
        self.send_cart_line('Lower', (a.dst_x, a.dst_y, z_lift), (a.dst_x, a.dst_y, z_grasp), hs, a.grip, 2.2, steps=6, wait=0.5)
        b_lo = self.get_box(); self.get_logger().info(f'  [POSE Lower]   ({b_lo[0]:.3f}, {b_lo[1]:.3f}, {b_lo[2]:.3f})')
        self.send_pair('Release', solve_ik(BASE_L, a.dst_x, a.dst_y - hs, z_grasp, gy), solve_ik(BASE_R, a.dst_x, a.dst_y + hs, z_grasp, gy), FINGER_OPEN, 1.2, 0.6)
        b_re = self.get_box(); self.get_logger().info(f'  [POSE Release] ({b_re[0]:.3f}, {b_re[1]:.3f}, {b_re[2]:.3f})')
        self.send_cart_line('Retract_Up', (a.dst_x, a.dst_y, z_grasp), (a.dst_x, a.dst_y, z_app), hs, FINGER_OPEN, 1.8, steps=5, wait=0.4)
        b_up = self.get_box(); self.get_logger().info(f'  [POSE Retract] ({b_up[0]:.3f}, {b_up[1]:.3f}, {b_up[2]:.3f})')
        self.send_pair('Retract_Home', H, H, FINGER_OPEN, 2.2, 0.8)
        b_end = self.get_box()
        err_mm = math.hypot(b_end[0] - a.dst_x, b_end[1] - a.dst_y) * 1000.0
        dropped = 1 if min_cz < (z_rest + 0.025) else 0
        ok = 1 if (lift_mm >= 45.0 and not dropped and max_r <= 8.0 and err_mm <= a.tol_mm) else 0
        print(f'\n=== COOP SONUC ({"BASARILI" if ok else "BASARISIZ"}) ===\n  Kalkis: {lift_mm:.1f} mm | Dusme: {dropped}\n  Max roll: {max_r:.2f} deg | Max pitch: {max_p:.2f} deg\n  Son: ({b_end[0]:.3f}, {b_end[1]:.3f}, {b_end[2]:.3f}) | Sapma: {err_mm:.1f} mm (esik={a.tol_mm:.1f} mm)')
        cp = Path.home() / 'modular_arm_ws/data/coop_metrics.csv'
        hdr = not cp.exists()
        with cp.open('a', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            if hdr:
                w.writerow(['ts', 'model', 'success', 'grip_cmd', 'z_off_mm', 'lift_rise_mm', 'min_carry_z', 'max_roll_deg', 'max_pitch_deg', 'dst_x', 'dst_y', 'end_x', 'end_y', 'place_err_mm', 'dropped'])
            w.writerow([round(time.time(), 2), a.model, ok, a.grip, round(a.z_off * 1000, 1), round(lift_mm, 2), round(min_cz, 4), round(max_r, 2), round(max_p, 2), a.dst_x, a.dst_y, round(b_end[0], 4), round(b_end[1], 4), round(err_mm, 2), dropped])

def main():
    p = argparse.ArgumentParser()
    p.add_argument('--model', default='shared_box')
    p.add_argument('--pose-topic', default='/world/dual_arm_world/dynamic_pose/info')
    p.add_argument('--dst-x', type=float, default=0.35)
    p.add_argument('--dst-y', type=float, default=0.0)
    p.add_argument('--half-span', type=float, default=0.22)
    p.add_argument('--z-off', type=float, default=0.012)
    p.add_argument('--lift', type=float, default=0.070)
    p.add_argument('--grip', type=float, default=0.0235)
    p.add_argument('--grip-yaw', type=float, default=0.0)
    p.add_argument('--tol-mm', type=float, default=12.0)
    args = p.parse_args()
    rclpy.init()
    n = CoopNode(args)
    try:
        n.run_task()
    finally:
        n.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
