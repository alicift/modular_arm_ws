#!/usr/bin/env python3
import argparse
import csv
import math
import threading
import time
from collections import deque
from pathlib import Path

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration, Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINT_NAMES = [
    'shoulder_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint',
    'wrist_pitch_joint', 'wrist_roll_joint', 'wrist_yaw_joint',
    'left_finger_joint', 'right_finger_joint',
]

ARM_ORIGINS = {
    'left_arm':  (0.0, -0.30, 0.0),
    'right_arm': (0.0,  0.30, 0.0),
}

WORLD_DSTS = {
    'mirror': {
        'left_arm':  (0.30, -0.18),  # pad_L_dst
        'right_arm': (0.30,  0.18),  # pad_R_dst
    },
    'dual_arm': {
        'left_arm':  (0.30, -0.18),
        'right_arm': (0.30,  0.46),
    },
}
DEFAULT_MODELS = {
    'left_arm':  'box_L',
    'right_arm': 'box_R',
}

L_BASE, L2, L3, L_EE = 0.300, 0.300, 0.250, 0.312
BOX_REST_Z = 0.2775
FINGER_OPEN = 0.003  # lower=0.0 limit + q5 kilitlenmesini onlemek icin 3 mm pay


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_box_yaw(yaw: float) -> float:
    return ((yaw + math.pi / 4.0) % (math.pi / 2.0)) - math.pi / 4.0


def angle_diff(a: float, b: float) -> float:
    return abs((a - b + math.pi) % (2.0 * math.pi) - math.pi)


def solve_ik_world(arm_ns: str, wx: float, wy: float, wz: float, box_yaw: float = 0.0, phi_deg: float = 180.0):
    ox, oy, oz = ARM_ORIGINS[arm_ns]
    lx, ly, lz = wx - ox, wy - oy, wz - oz
    q1 = math.atan2(ly, lx)
    r = math.hypot(lx, ly)
    phi = math.radians(phi_deg)
    rw = r - L_EE * math.sin(phi)
    zw = lz - L_EE * math.cos(phi)
    dz = zw - L_BASE
    d = math.hypot(rw, dz)
    if d > (L2 + L3 - 0.005) or d < abs(L2 - L3) + 0.005:
        raise ValueError(f'Erisim disinda (r={r:.3f}, z={wz:.3f}, d={d:.3f})')
    cos_q3 = max(-1.0, min(1.0, (d * d - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)))
    q3 = math.acos(cos_q3)
    alpha = math.atan2(rw, dz)
    beta = math.atan2(L3 * math.sin(q3), L2 + L3 * math.cos(q3))
    q2 = alpha - beta
    q4 = phi - q2 - q3
    q5 = q1 - wrap_box_yaw(box_yaw)
    return [q1, q2, q3, q4, q5, 0.0]


def choose_approach_z(arm_ns: str, wx: float, wy: float, z_pick: float, box_yaw: float):
    for z_app in (0.375, 0.365, 0.355):
        if z_app <= z_pick + 0.04:
            continue
        try:
            q_app = solve_ik_world(arm_ns, wx, wy, z_app, box_yaw)
            q_pick = solve_ik_world(arm_ns, wx, wy, z_pick, box_yaw)
            return z_app, q_app, q_pick
        except ValueError:
            continue
    return None, None, None


class ClosedLoopPickPlace(Node):
    def __init__(self, args):
        super().__init__('closed_loop_pick_place')
        self.arm_ns = args.arm
        self.model = args.model
        self.dst_x = args.dst_x
        self.dst_y = args.dst_y
        self.base_grip = args.grip
        self.grip_max = args.grip_max
        self.z_offset = args.z_offset
        self.tol_mm = args.tol_mm
        self.watch = args.watch
        self.max_retries = args.retries
        self.csv_path = Path(args.csv) if args.csv else (
            Path(__file__).resolve().parent / 'closed_loop_metrics.csv'
        )

        self._lock = threading.Lock()
        self.gz_node = None
        self.pose = None
        self.pose_hist = deque(maxlen=15)
        self.seen_frames = set()
        self.warned_missing = False
        self.fingers = (0.0, 0.0)
        self.finger_vel = (0.0, 0.0)
        self.q_arm = None
        self.got_js = False
        self.sim_t = None

        self.pub = self.create_publisher(
            JointTrajectory, f'/{self.arm_ns}/joint_trajectory_controller/joint_trajectory', 10
        )
        if args.pose_source == 'gz':
            from gz.transport13 import Node as GzNode
            from gz.msgs10.pose_v_pb2 import Pose_V
            self.gz_node = GzNode()
            if not self.gz_node.subscribe(Pose_V, args.pose_topic, self._cb_gz_pose):
                raise RuntimeError(f'GZ topic aboneligi basarisiz: {args.pose_topic}')
            self.get_logger().info(f'GZ pose aboneligi acildi: {args.pose_topic}')
        else:
            self.create_subscription(TFMessage, args.pose_topic, self._cb_pose, 20)

        self.create_subscription(JointState, f'/{self.arm_ns}/joint_states', self._cb_js, 20)
        self.create_subscription(Clock, '/clock', self._cb_clock, 20)

    def _record_pose(self, x: float, y: float, z: float, yaw: float):
        now = time.monotonic()
        with self._lock:
            self.pose = (x, y, z, yaw)
            self.pose_hist.append((now, x, y, z, yaw))

    def _cb_gz_pose(self, msg):
        for po in msg.pose:
            cid = po.name
            if len(self.seen_frames) < 25:
                with self._lock:
                    self.seen_frames.add(cid)
            if cid == self.model:
                o = po.orientation
                yaw = quat_to_yaw(o.x, o.y, o.z, o.w)
                self._record_pose(float(po.position.x), float(po.position.y), float(po.position.z), yaw)

    def _cb_pose(self, msg: TFMessage):
        for tf in msg.transforms:
            cid = tf.child_frame_id
            if len(self.seen_frames) < 25:
                with self._lock:
                    self.seen_frames.add(cid)
            if cid == self.model:
                tr = tf.transform.translation
                rot = tf.transform.rotation
                yaw = quat_to_yaw(rot.x, rot.y, rot.z, rot.w)
                self._record_pose(float(tr.x), float(tr.y), float(tr.z), yaw)

    def _cb_clock(self, msg: Clock):
        self.sim_t = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _cb_js(self, msg: JointState):
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(n in idx for n in JOINT_NAMES[:6]):
            self.q_arm = [float(msg.position[idx[n]]) for n in JOINT_NAMES[:6]]
        if 'left_finger_joint' in idx and 'right_finger_joint' in idx:
            il, ir = idx['left_finger_joint'], idx['right_finger_joint']
            self.fingers = (float(msg.position[il]), float(msg.position[ir]))
            if len(msg.velocity) >= len(msg.name):
                self.finger_vel = (float(msg.velocity[il]), float(msg.velocity[ir]))
            self.got_js = True

    def _publish(self, arm_q, finger_q: float, duration_s: float):
        msg = JointTrajectory()
        msg.header.stamp = Time(sec=0, nanosec=0)
        msg.joint_names = JOINT_NAMES
        pt = JointTrajectoryPoint()
        pt.positions = list(arm_q) + [finger_q, finger_q]
        sec = int(duration_s)
        nsec = int(round((duration_s - sec) * 1e9))
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        msg.points = [pt]
        self.pub.publish(msg)

    def spin_sleep(self, seconds: float):
        if self.sim_t is None:
            end = time.monotonic() + seconds
            while time.monotonic() < end and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
            return
        end_sim = self.sim_t + seconds
        while self.sim_t < end_sim and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_ready(self):
        t0 = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.pub.get_subscription_count() > 0 and self.got_js and self.pose is not None and self.sim_t is not None:
                self.get_logger().info(
                    f'Hazir! {self.model} = ({self.pose[0]:.3f}, {self.pose[1]:.3f}, '
                    f'{self.pose[2]:.3f}, yaw={math.degrees(self.pose[3]):.1f} deg) | '
                    f'z_offset={self.z_offset*1000:.0f} mm | grip={self.base_grip:.3f}..{self.grip_max:.3f}'
                )
                return
            if not self.warned_missing and time.monotonic() - t0 > 3.0 and self.pose is None:
                self.warned_missing = True
                with self._lock:
                    seen = sorted(self.seen_frames)[:12]
                self.get_logger().warning(f'{self.model} pose henuz gelmedi. Gorulen frameler: {seen}')

    def is_settled(self, window_s: float = 0.9, max_move: float = 0.004) -> bool:
        with self._lock:
            hist = list(self.pose_hist)
        if len(hist) < 3:
            return False
        now = time.monotonic()
        recent = [h for h in hist if now - h[0] <= window_s]
        if len(recent) < 2:
            return False
        span = max(math.hypot(h[1] - recent[0][1], h[2] - recent[0][2]) for h in recent)
        zspan = max(abs(h[3] - recent[0][3]) for h in recent)
        return span < max_move and zspan < max_move

    def wait_for_settled_box(self):
        while rclpy.ok():
            self.spin_sleep(0.15)
            if self.pose is not None and self.is_settled():
                return self.pose

    def move_fixed(self, label: str, arm_q, finger_q: float, duration_s: float, settle_s: float = 0.4):
        self.get_logger().info(f'-> {label} | grip={finger_q:.4f}')
        self._publish(arm_q, finger_q, duration_s)
        self.spin_sleep(duration_s + settle_s)
        if self.q_arm is not None and self.sim_t is not None:
            extra_end = self.sim_t + 1.0
            err = max(abs(a - b) for a, b in zip(arm_q, self.q_arm))
            while err >= 0.015 and self.sim_t < extra_end and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
                err = max(abs(a - b) for a, b in zip(arm_q, self.q_arm))
            if err >= 0.015:
                self.get_logger().warning(
                    f'   [SETTLE] {label} kalan max eklem hatasi: {math.degrees(err):.2f} deg'
                )

    def wait_fingers_settled(self, max_extra_sim_s: float = 1.2):
        end_sim = self.sim_t + max_extra_sim_s
        while self.sim_t < end_sim and rclpy.ok():
            if max(abs(self.finger_vel[0]), abs(self.finger_vel[1])) < 0.002:
                return
            rclpy.spin_once(self, timeout_sec=0.05)

    def move_tracking(self, label: str, target_mode: str, z_offset: float, finger_q: float, duration_s: float):
        p_plan = self.pose
        z_pick = p_plan[2] + z_offset
        z_app, q_app, q_pick = choose_approach_z(self.arm_ns, p_plan[0], p_plan[1], z_pick, p_plan[3])
        if q_app is None:
            self.get_logger().warning(f'{self.model} erisim disinda: ({p_plan[0]:.3f}, {p_plan[1]:.3f}, z={z_pick:.3f})')
            return False, p_plan, None

        q_cmd = q_app if target_mode == 'approach' else q_pick
        z_tgt = z_app if target_mode == 'approach' else z_pick
        self.get_logger().info(f'-> {label} ({p_plan[0]:.3f}, {p_plan[1]:.3f}, z_tgt={z_tgt:.3f})')
        self._publish(q_cmd, finger_q, duration_s)
        end_sim = self.sim_t + duration_s + 0.35

        while self.sim_t < end_sim and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            p_now = self.pose
            dist = math.hypot(p_now[0] - p_plan[0], p_now[1] - p_plan[1])
            dyaw = angle_diff(wrap_box_yaw(p_now[3]), wrap_box_yaw(p_plan[3]))
            if dist > 0.015 or dyaw > math.radians(10.0):
                self.get_logger().info(
                    f'   [REPLAN] {self.model} kaydi: d={dist*1000:.1f} mm, dyaw={math.degrees(dyaw):.1f} deg'
                )
                return False, p_now, None

        return True, p_plan, (z_app, q_app, q_pick)

    def move_transport_monitored(self, label: str, arm_q, finger_q: float, duration_s: float, z_hold_ref: float, z_rest: float):
        self.get_logger().info(f'-> {label}')
        self._publish(arm_q, finger_q, duration_s)
        end_sim = self.sim_t + duration_s + 0.35
        max_drop = 0.0
        while self.sim_t < end_sim and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            drop = z_hold_ref - self.pose[2]
            if drop > max_drop:
                max_drop = drop
            if self.pose[2] < z_rest + 0.025:
                self.get_logger().warning(
                    f'   [DROP DETECTED] Kutu tasima sirasinda dustu (z={self.pose[2]:.3f} m)!'
                )
                return False, max_drop
        return True, max_drop

    def append_csv(self, row):
        exists = self.csv_path.exists()
        with open(self.csv_path, 'a', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            if not exists:
                w.writerow([
                    'timestamp', 'arm', 'model', 'success', 'attempts',
                    'pick_x', 'pick_y', 'pick_yaw_deg',
                    'lift_rise_mm', 'max_slip_mm',
                    'dst_x', 'dst_y', 'final_x', 'final_y', 'place_err_mm',
                ])
            w.writerow(row)

    def run_cycle(self):
        q_home = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        dst_app = solve_ik_world(self.arm_ns, self.dst_x, self.dst_y, 0.365, 0.0)
        cur_grip = self.base_grip
        cur_z_offset = self.z_offset

        for attempt in range(1, self.max_retries + 1):
            if min(self.fingers) < 0.0018:
                self.move_fixed('PreOpen_Home', q_home, FINGER_OPEN, 1.5, settle_s=0.3)

            p_start = self.wait_for_settled_box()
            z_rest = p_start[2]
            dst_put = solve_ik_world(self.arm_ns, self.dst_x, self.dst_y, BOX_REST_Z + cur_z_offset + 0.001, 0.0)

            self.get_logger().info(
                f'=== Deneme {attempt}/{self.max_retries} | {self.model} @ '
                f'({p_start[0]:.3f}, {p_start[1]:.3f}, {z_rest:.3f}, yaw={math.degrees(p_start[3]):.1f} deg) '
                f'| z_off={cur_z_offset*1000:.0f} mm | grip={cur_grip:.4f} ==='
            )

            ok, _, plan = self.move_tracking('Approach', 'approach', cur_z_offset, FINGER_OPEN, 2.2)
            if not ok:
                self.spin_sleep(0.3)
                continue

            ok, p_pick, plan = self.move_tracking('Descend', 'pick', cur_z_offset, FINGER_OPEN, 2.2)
            if not ok:
                self.spin_sleep(0.3)
                continue
            z_app, q_app, q_pick = plan

            if math.hypot(self.pose[0] - p_pick[0], self.pose[1] - p_pick[1]) > 0.015:
                self.get_logger().info('   [REPLAN] Kapatma oncesi kutu hareket etti, yeniden yaklasiliyor.')
                continue

            # Parmaklar tamamen durana kadar bekle (kapanmadan kalkisi engelle)
            self.move_fixed('Close', q_pick, cur_grip, 1.8, settle_s=1.0)
            self.wait_fingers_settled(1.2)
            f_avg = 0.5 * (self.fingers[0] + self.fingers[1])
            self.get_logger().info(
                f'   [GRIP] parmaklar=({self.fingers[0]:.4f}, {self.fingers[1]:.4f}) | '
                f'vel=({self.finger_vel[0]:.4f}, {self.finger_vel[1]:.4f})'
            )

            # 1) Bir veya iki parmak acikta kilitlendiyse -> Lift yapmadan ac, z_offset artir
            f_min = min(self.fingers)
            f_asym = abs(self.fingers[0] - self.fingers[1])
            if f_min < 0.006 or f_asym > 0.008:
                new_z = min(0.022, cur_z_offset + 0.004)
                self.get_logger().warning(
                    f'   [JAM] Parmak kilidi/asimetri (min={f_min:.4f}, asym={f_asym:.4f} m). '
                    f'z_offset {cur_z_offset*1000:.0f} -> {new_z*1000:.0f} mm.'
                )
                cur_z_offset = new_z
                self.move_fixed('Reopen_Clear', q_app, FINGER_OPEN, 1.5, settle_s=0.5)
                continue

            # 2) Parmaklar kutu genisliginin otesine kapandi -> iskaladi
            if f_avg >= 0.0205:
                self.get_logger().warning(
                    f'   [MISS] Parmaklar bosa kapandi (avg={f_avg:.4f} m). Pozisyon yeniden okunuyor.'
                )
                self.move_fixed('Reopen_Miss', q_app, FINGER_OPEN, 1.5, settle_s=0.5)
                continue

            # 3) Temas var -> kaldir ve yukselmeyi dogrula
            self.move_fixed('Lift', q_app, cur_grip, 3.2, settle_s=0.5)
            z_lifted = self.pose[2]
            lift_rise_mm = (z_lifted - z_rest) * 1000.0
            if lift_rise_mm < 45.0:
                if cur_grip < self.grip_max - 1e-5:
                    new_grip = min(self.grip_max, cur_grip + 0.001)
                    self.get_logger().warning(
                        f'   [SLIP] dz={lift_rise_mm:.1f} mm -> grip otomatik artiyor: '
                        f'{cur_grip:.4f} -> {new_grip:.4f}'
                    )
                    cur_grip = new_grip
                else:
                    self.get_logger().warning(
                        f'   [SLIP] dz={lift_rise_mm:.1f} mm (URDF upper={self.grip_max:.4f} sinirina ulasildi).'
                    )
                self.move_fixed('Reopen_Slip', q_app, FINGER_OPEN, 1.2, settle_s=0.5)
                continue
            self.get_logger().info(f'   [LIFT OK] dz={lift_rise_mm:.1f} mm (z={z_lifted:.3f} m)')

            ok, max_drop = self.move_transport_monitored(
                'Move_Dst', dst_app, cur_grip, 3.6, z_lifted, z_rest
            )
            max_slip_mm = max_drop * 1000.0
            if not ok:
                if cur_grip < self.grip_max - 1e-5:
                    cur_grip = min(self.grip_max, cur_grip + 0.001)
                self.move_fixed('Open_After_Drop', dst_app, FINGER_OPEN, 1.2, settle_s=0.6)
                continue

            self.move_fixed('Place_Gentle', dst_put, cur_grip, 2.8, settle_s=0.6)
            self.move_fixed('Open_Slow', dst_put, FINGER_OPEN, 1.8, settle_s=0.6)
            self.move_fixed('Retract', dst_app, FINGER_OPEN, 2.5, settle_s=0.4)
            self.move_fixed('Home', q_home, FINGER_OPEN, 2.2, settle_s=0.5)

            p_end = self.wait_for_settled_box()
            err_mm = math.hypot(p_end[0] - self.dst_x, p_end[1] - self.dst_y) * 1000.0
            is_ok = 1 if err_mm <= self.tol_mm else 0
            status_str = 'BASARILI' if is_ok else f'TOLERANS DISI (>{self.tol_mm:.1f} mm)'
            self.get_logger().info(
                f'\n=== SONUC ({status_str}, {attempt} deneme | z_off={cur_z_offset*1000:.0f} mm | grip={cur_grip:.4f}) ===\n'
                f'  Kalkis yuksekligi : {lift_rise_mm:.1f} mm\n'
                f'  Maks dikey kayma  : {max_slip_mm:.1f} mm\n'
                f'  Son konum         : ({p_end[0]:.3f}, {p_end[1]:.3f}, {p_end[2]:.3f})\n'
                f'  Hedef sapmasi     : {err_mm:.1f} mm (esik={self.tol_mm:.1f} mm)\n'
            )
            self.append_csv([
                round(time.time(), 2), self.arm_ns, self.model, is_ok, attempt,
                round(p_pick[0], 4), round(p_pick[1], 4), round(math.degrees(p_pick[3]), 2),
                round(lift_rise_mm, 2), round(max_slip_mm, 2),
                round(self.dst_x, 4), round(self.dst_y, 4),
                round(p_end[0], 4), round(p_end[1], 4), round(err_mm, 2),
            ])
            if is_ok:
                return True
            if attempt < self.max_retries:
                self.get_logger().warning(f'   [RETRY_PLACE] {err_mm:.1f} > {self.tol_mm:.1f} mm')
                continue
            return False

        self.get_logger().error(f'{self.max_retries} deneme sonunda basarili yerlestirme olmadi.')
        return False

    def run(self):
        self.wait_ready()
        if not self.watch:
            self.run_cycle()
            return

        self.get_logger().info(
            f'WATCH MODU aktif: {self.model} hedef ({self.dst_x:.2f}, {self.dst_y:.2f}) '
            'noktasindan >4 cm ittirilirse otomatik geri tasinacak (Ctrl+C ile cik).'
        )
        while rclpy.ok():
            p = self.wait_for_settled_box()
            dist_dst = math.hypot(p[0] - self.dst_x, p[1] - self.dst_y)
            if dist_dst > 0.04:
                self.get_logger().info(
                    f'Kutu hedeften {dist_dst*100:.1f} cm uzakta tespit edildi -> gorev basliyor!'
                )
                self.run_cycle()
            self.spin_sleep(0.3)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--world', choices=['mirror', 'dual_arm'], default='mirror')
    parser.add_argument('--arm', choices=['left_arm', 'right_arm'], default='left_arm')
    parser.add_argument('--model', type=str, default='')
    parser.add_argument('--tol-mm', type=float, default=12.0)
    parser.add_argument('--pose-source', choices=['gz', 'ros'], default='gz')
    parser.add_argument('--pose-topic', type=str, default='/world/dual_arm_world/dynamic_pose/info')
    parser.add_argument('--dst-x', type=float, default=None)
    parser.add_argument('--dst-y', type=float, default=None)
    parser.add_argument('--grip', type=float, default=0.024)
    parser.add_argument('--grip-max', type=float, default=0.025)
    parser.add_argument('--z-offset', type=float, default=0.012)
    parser.add_argument('--retries', type=int, default=5)
    parser.add_argument('--watch', action='store_true')
    parser.add_argument('--csv', type=str, default='')
    args = parser.parse_args()

    if not args.model:
        args.model = DEFAULT_MODELS[args.arm]
    dx, dy = WORLD_DSTS[args.world][args.arm]
    if args.dst_x is None:
        args.dst_x = dx
    if args.dst_y is None:
        args.dst_y = dy

    rclpy.init()
    node = ClosedLoopPickPlace(args)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
