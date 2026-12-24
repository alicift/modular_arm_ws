#!/usr/bin/env python3
import argparse
import csv
import math
import threading
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration, Time
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINT_NAMES = [
    'shoulder_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint',
    'wrist_pitch_joint', 'wrist_roll_joint', 'wrist_yaw_joint',
    'left_finger_joint', 'right_finger_joint',
]


def transform_joints(vals, mode: str):
    if mode == 'mirror':
        # XZ duzleminde ayna: Rz (0, 4) ve Rx (5) ters isaretli, parmaklar (6, 7) yer degistirir
        return [-vals[0], vals[1], vals[2], vals[3], -vals[4], -vals[5], vals[7], vals[6]]
    return list(vals)


FINGER_OPEN_FLOOR = 0.003  # lower=0.0 + q5 != 0 kilidini onlemek icin alt sinir


def map_finger_boost(f_meas: float) -> float:
    # Lider parmak kutuya carpinca ~0.017 m'de durur; takipcide yeterli sikma kuvveti icin surekli pay
    if f_meas <= 0.012:
        return max(FINGER_OPEN_FLOOR, f_meas)
    extra = min(0.0075, (f_meas - 0.012) * 1.5)
    return min(0.0245, f_meas + extra)


class FollowerNode(Node):
    def __init__(self, args):
        super().__init__('leader_follower_node')
        self.mode = args.mode
        self.grip_mode = args.grip_mode
        self.alpha = args.alpha
        self.horizon = args.horizon
        self.dt = 1.0 / args.rate
        self.csv_path = Path(args.csv) if args.csv else (
            Path(__file__).resolve().parent / f'leader_follower_{self.mode}.csv'
        )

        self.q_l = None
        self.dq_l = None
        self.q_r = None
        self.dq_r = None
        self.q_cmd = None
        self.rows = []
        self.t0 = None
        self._eval_lock = threading.Lock()
        self.eval_model = args.eval_model
        self.eval_dst = (args.eval_dst_x, args.eval_dst_y)
        self.eval_min_z = None
        self.eval_max_z = None
        self.eval_last = None
        self.gz_node = None
        if self.eval_model:
            from gz.transport13 import Node as GzNode
            from gz.msgs10.pose_v_pb2 import Pose_V
            self.gz_node = GzNode()
            if not self.gz_node.subscribe(Pose_V, args.pose_topic, self._cb_gz_eval):
                raise RuntimeError(f'GZ topic aboneligi basarisiz: {args.pose_topic}')
            self.get_logger().info(f'Salt-okunur degerlendirme acik: {self.eval_model} ({args.pose_topic})')

        self.pub_r = self.create_publisher(
            JointTrajectory, '/right_arm/joint_trajectory_controller/joint_trajectory', 10
        )
        self.create_subscription(JointState, '/left_arm/joint_states', self._cb_l, 20)
        self.create_subscription(JointState, '/right_arm/joint_states', self._cb_r, 20)
        self.timer = self.create_timer(self.dt, self._tick)
        self.get_logger().info(
            f'Follower hazir | mode={self.mode} | grip={self.grip_mode} | '
            f'rate={args.rate:.0f} Hz | alpha={self.alpha} | csv={self.csv_path}'
        )

    @staticmethod
    def _extract(msg: JointState):
        idx = {n: i for i, n in enumerate(msg.name)}
        if not all(n in idx for n in JOINT_NAMES):
            return None, None
        q = [float(msg.position[idx[n]]) for n in JOINT_NAMES]
        if len(msg.velocity) >= len(msg.name):
            dq = [float(msg.velocity[idx[n]]) for n in JOINT_NAMES]
        else:
            dq = [0.0] * len(JOINT_NAMES)
        return q, dq

    def _cb_gz_eval(self, msg):
        for po in msg.pose:
            if po.name == self.eval_model:
                x, y, z = float(po.position.x), float(po.position.y), float(po.position.z)
                with self._eval_lock:
                    self.eval_last = (x, y, z)
                    self.eval_min_z = z if self.eval_min_z is None else min(self.eval_min_z, z)
                    self.eval_max_z = z if self.eval_max_z is None else max(self.eval_max_z, z)

    def _cb_l(self, msg: JointState):
        q, dq = self._extract(msg)
        if q is not None:
            self.q_l, self.dq_l = q, dq

    def _cb_r(self, msg: JointState):
        q, dq = self._extract(msg)
        if q is not None:
            self.q_r, self.dq_r = q, dq

    def _tick(self):
        if self.q_l is None or self.q_r is None:
            return

        if self.t0 is None:
            self.t0 = time.monotonic()
            self.q_cmd = list(self.q_r)

        q_tgt = transform_joints(self.q_l, self.mode)
        dq_tgt = transform_joints(self.dq_l, self.mode)

        q_cmd_raw = list(q_tgt)
        if self.grip_mode == 'boost':
            q_cmd_raw[6] = map_finger_boost(q_tgt[6])
            q_cmd_raw[7] = map_finger_boost(q_tgt[7])
        else:
            q_cmd_raw[6] = max(FINGER_OPEN_FLOOR, q_tgt[6])
            q_cmd_raw[7] = max(FINGER_OPEN_FLOOR, q_tgt[7])

        # Alçak geciren filtre ile titresimsiz takip
        self.q_cmd = [
            self.alpha * raw + (1.0 - self.alpha) * prev
            for raw, prev in zip(q_cmd_raw, self.q_cmd)
        ]

        # Baslangicta iki kol birbirinden uzaksa yumusak yetisme suresi ver
        max_arm_diff = max(abs(self.q_cmd[i] - self.q_r[i]) for i in range(6))
        dur = max(self.horizon, min(1.5, max_arm_diff / 0.8))

        msg = JointTrajectory()
        msg.header.stamp = Time(sec=0, nanosec=0)
        msg.joint_names = JOINT_NAMES
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in self.q_cmd]
        sec = int(dur)
        nsec = int(round((dur - sec) * 1e9))
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        msg.points = [pt]
        self.pub_r.publish(msg)

        t_now = time.monotonic() - self.t0
        err = [q_tgt[i] - self.q_r[i] for i in range(8)]
        derr = [dq_tgt[i] - self.dq_r[i] for i in range(6)]
        self.rows.append([t_now] + q_tgt + self.q_r + err + derr)

    def save_report(self):
        if not self.rows:
            self.get_logger().warning('Kaydedilecek veri yok.')
            return
        header = (
            ['t_s']
            + [f'tgt_{n}' for n in JOINT_NAMES]
            + [f'act_{n}' for n in JOINT_NAMES]
            + [f'err_{n}' for n in JOINT_NAMES]
            + [f'derr_{n}' for n in JOINT_NAMES[:6]]
        )
        with open(self.csv_path, 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(header)
            w.writerows(self.rows)

        n = len(self.rows)
        total_t = max(1e-6, self.rows[-1][0])
        self.get_logger().info(
            f'\n=== Takip Raporu ({self.mode}, grip={self.grip_mode}) | {n} ornek | ~{n/total_t:.1f} Hz ==='
        )
        for i, name in enumerate(JOINT_NAMES):
            errs = [r[17 + i] for r in self.rows]
            rmse = (sum(e * e for e in errs) / n) ** 0.5
            mx = max(abs(e) for e in errs)
            if i < 6:
                derrs = [r[25 + i] for r in self.rows]
                drmse = (sum(d * d for d in derrs) / n) ** 0.5
                print(
                    f'  {name:22s} | RMSE={rmse:.4f} rad ({rmse*57.2958:.2f} deg) '
                    f'| max|e|={mx:.4f} rad | vel RMSE={drmse:.4f} rad/s'
                )
            else:
                print(f'  {name:22s} | RMSE={rmse*1000:.2f} mm | max|e|={mx*1000:.2f} mm')
        print(f'CSV kaydedildi: {self.csv_path}')
        if self.eval_model:
            with self._eval_lock:
                last, mnz, mxz = self.eval_last, self.eval_min_z, self.eval_max_z
            if last is not None:
                rise_mm = (mxz - mnz) * 1000.0
                err_mm = math.hypot(last[0] - self.eval_dst[0], last[1] - self.eval_dst[1]) * 1000.0
                print(
                    f'\n=== Follower Pasif Olcum ({self.eval_model}) ===\n'
                    f'  Kalkis farki  : {rise_mm:.1f} mm (min_z={mnz:.3f}, max_z={mxz:.3f})\n'
                    f'  Son konum     : ({last[0]:.3f}, {last[1]:.3f}, {last[2]:.3f})\n'
                    f'  Hedef sapmasi : {err_mm:.1f} mm (hedef=({self.eval_dst[0]:.2f}, {self.eval_dst[1]:.2f}))'
                )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['mirror', 'mimic'], default='mirror')
    parser.add_argument('--grip-mode', choices=['boost', 'state'], default='boost')
    parser.add_argument('--rate', type=float, default=25.0)
    parser.add_argument('--alpha', type=float, default=0.85)
    parser.add_argument('--horizon', type=float, default=0.08)
    parser.add_argument('--csv', type=str, default='')
    parser.add_argument('--eval-model', type=str, default='')
    parser.add_argument('--pose-topic', type=str, default='/world/dual_arm_world/dynamic_pose/info')
    parser.add_argument('--eval-dst-x', type=float, default=0.30)
    parser.add_argument('--eval-dst-y', type=float, default=0.18)
    args = parser.parse_args()

    rclpy.init()
    node = FollowerNode(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_report()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
