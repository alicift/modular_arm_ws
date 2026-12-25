#!/usr/bin/env python3
"""Synchronized bimanual grasp & Cartesian transport with v2 verification."""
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
L_BASE, L2, L3, L_EE, FINGER_OPEN = 0.300, 0.300, 0.250, 0.312, 0.003

def wrap_pi(a): return math.atan2(math.sin(a), math.cos(a))

def solve_ik(base_xy, wx, wy, wz, grip_yaw_deg=0.0):
    lx, ly = wx - base_xy[0], wy - base_xy[1]
    q1, r, dz = math.atan2(ly, lx), math.hypot(lx, ly), (wz + L_EE) - L_BASE
    d = math.hypot(r, dz)
    if d >= (L2 + L3 - 0.002): raise ValueError(f'Erisim disi: d={d:.3f}')
    q3 = math.acos(max(-1.0, min(1.0, (d*d - L2*L2 - L3*L3) / (2.0*L2*L3))))
    q2 = math.atan2(r, dz) - math.atan2(L3*math.sin(q3), L2 + L3*math.cos(q3))
    return [q1, q2, q3, math.pi - q2 - q3, wrap_pi(q1 - math.radians(grip_yaw_deg)), 0.0]

def quat_to_rpy_deg(q):
    sr, cr = 2.0*(q.w*q.x + q.y*q.z), 1.0 - 2.0*(q.x*q.x + q.y*q.y)
    sp = max(-1.0, min(1.0, 2.0*(q.w*q.y - q.z*q.x)))
    sy, cy = 2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z)
    return math.degrees(math.atan2(sr, cr)), math.degrees(math.asin(sp)), math.degrees(math.atan2(sy, cy))

class CoopNode(Node):
    def __init__(self, args):
        super().__init__('coop_bimanual_node')
        self.args, self._lock = args, threading.Lock()
        self.clk, self.js_l, self.js_r, self.box, self.phase = None, None, None, None, 'IDLE'
        self.max_z = self.max_lift_z = self.max_cz = -1e9
        self.lift_sag_mm = self.carry_sag_mm = self.max_roll = self.max_pitch = 0.0
        self.min_cz = 1e9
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
                    if self.phase in ('LIFT', 'CARRY'):
                        self.max_z = max(self.max_z, st[2])
                        self.max_roll = max(self.max_roll, abs(r))
                        self.max_pitch = max(self.max_pitch, abs(p))
                    if self.phase == 'LIFT':
                        self.max_lift_z = max(self.max_lift_z, st[2])
                        self.lift_sag_mm = max(self.lift_sag_mm, (self.max_lift_z - st[2]) * 1000.0)
                    elif self.phase == 'CARRY':
                        self.min_cz = min(self.min_cz, st[2])
                        self.max_cz = max(self.max_cz, st[2])
                        self.carry_sag_mm = max(self.carry_sag_mm, (self.max_cz - st[2]) * 1000.0)

    def _mk_traj(self, wps, durs):
        msg = JointTrajectory()
        msg.header.stamp, msg.joint_names = Time(sec=0, nanosec=0), NAMES
        for (q, f), t in zip(wps, durs):
            sec = int(t); ns = int(round((t - sec) * 1e9))
            if ns >= 1000000000: sec += 1; ns -= 1000000000
            pt = JointTrajectoryPoint()
            pt.positions, pt.time_from_start = list(q) + [f, f], Duration(sec=sec, nanosec=ns)
            msg.points.append(pt)
        return msg

    def wait_ready(self):
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            with self._lock: hb = self.box is not None
            if self.pub_l.get_subscription_count() > 0 and self.pub_r.get_subscription_count() > 0 and self.clk is not None and self.js_l and self.js_r and hb:
                return

    def wait_sim(self, dur_s):
        t_end = self.clk + dur_s
        while self.clk < t_end and rclpy.ok(): rclpy.spin_once(self, timeout_sec=0.03)

    def send_pair(self, tag, ql, qr, f, dur, wait=0.4):
        self.pub_l.publish(self._mk_traj([(ql, f)], [dur]))
        self.pub_r.publish(self._mk_traj([(qr, f)], [dur]))
        self.get_logger().info(f'[{tag}] dur={dur:.1f}s f={f:.4f}')
        self.wait_sim(dur + wait)

    def send_cart_line(self, tag, p0, p1, hs, f, dur, steps=10, wait=0.4, box_yaw_rad=0.0, grip_yaw_deg=None):
        gy = self.args.grip_yaw if grip_yaw_deg is None else grip_yaw_deg
        dx_s, dy_s = -hs * math.sin(box_yaw_rad), hs * math.cos(box_yaw_rad)
        wl, wr, ts = [], [], []
        for i in range(1, steps + 1):
            a = i / steps
            x, y, z = (p0[k] + (p1[k] - p0[k]) * a for k in range(3))
            wl.append((solve_ik(BASE_L, x - dx_s, y - dy_s, z, gy), f))
            wr.append((solve_ik(BASE_R, x + dx_s, y + dy_s, z, gy), f))
            ts.append(dur * a)
        self.pub_l.publish(self._mk_traj(wl, ts)); self.pub_r.publish(self._mk_traj(wr, ts))
        self.get_logger().info(f'[{tag}] {steps} nokta | dur={dur:.1f}s')
        self.wait_sim(dur + wait)

    def check_grasp(self, js):
        f1, f2 = js.get('left_finger_joint', -1.0), js.get('right_finger_joint', -1.0)
        avg, mn, asym = 0.5 * (f1 + f2), min(f1, f2), abs(f1 - f2)
        if f1 < 0 or f2 < 0: return False, 'NO_JS', avg, asym
        if mn < self.args.grasp_min or asym > self.args.grasp_asym: return False, 'JAM', avg, asym
        if avg >= self.args.grasp_max: return False, 'MISS', avg, asym
        return True, 'OK', avg, asym

    def get_box(self):
        with self._lock: return self.box

    def run_task(self):
        a = self.args; self.wait_ready(); b0 = self.get_box()
        bx, by, z_rest = b0[0], b0[1], b0[2]
        zg, zl, za = z_rest + a.z_off, z_rest + a.z_off + a.lift, z_rest + a.z_off + 0.08
        hs, H = a.half_span, [0.0] * 6
        yaw0 = math.radians(b0[5]) if a.use_box_yaw else 0.0
        gy = (a.grip_yaw + b0[5]) if a.use_box_yaw else a.grip_yaw
        dx_s, dy_s = -hs * math.sin(yaw0), hs * math.cos(yaw0)
        pl, pr = (bx - dx_s, by - dy_s), (bx + dx_s, by + dy_s)
        self.send_pair('PreOpen_Home', H, H, FINGER_OPEN, 1.5, 0.3)
        self.send_pair('Approach', solve_ik(BASE_L, pl[0], pl[1], za, gy), solve_ik(BASE_R, pr[0], pr[1], za, gy), FINGER_OPEN, 2.2, 0.5)
        self.send_pair('Descend', solve_ik(BASE_L, pl[0], pl[1], zg, gy), solve_ik(BASE_R, pr[0], pr[1], zg, gy), FINGER_OPEN, 1.8, 0.5)
        self.send_pair('Grasp', solve_ik(BASE_L, pl[0], pl[1], zg, gy), solve_ik(BASE_R, pr[0], pr[1], zg, gy), a.grip, 1.5, 1.0)
        l_ok, l_st, l_avg, l_asy = self.check_grasp(self.js_l)
        r_ok, r_st, r_avg, r_asy = self.check_grasp(self.js_r)
        grasp_ok = 1 if (l_ok and r_ok) else 0
        self.get_logger().info(f'[GRASP_CHK] L={l_avg*1000:.2f}mm (asy {l_asy*1000:.2f},{l_st}) | R={r_avg*1000:.2f}mm (asy {r_asy*1000:.2f},{r_st})')
        lift_mm = lift_sag_mm = carry_sag_mm = max_r = max_p = 0.0
        max_cz = z_rest
        min_cz, drop_l, drop_c = z_rest, 0, 0
        do_move = grasp_ok or a.ignore_grasp_check
        if do_move:
            with self._lock:
                self.max_z = self.max_lift_z = z_rest
                self.lift_sag_mm = self.max_roll = self.max_pitch = 0.0
                self.min_cz, self.phase = 1e9, 'LIFT'
            self.send_cart_line('Lift', (bx, by, zg), (bx, by, zl), hs, a.grip, 2.2, 6, 0.5, box_yaw_rad=yaw0, grip_yaw_deg=gy)
            with self._lock: self.min_cz = self.max_cz = self.box[2]; self.carry_sag_mm = 0.0; self.phase = 'CARRY'
            self.send_cart_line('Carry', (bx, by, zl), (a.dst_x, a.dst_y, zl), hs, a.grip, 3.6, 10, 0.6, box_yaw_rad=yaw0, grip_yaw_deg=gy)
            with self._lock:
                self.phase = 'IDLE'
                lift_mm = (self.max_z - z_rest) * 1000.0
                lift_sag_mm, carry_sag_mm, min_cz, max_cz, max_r, max_p = self.lift_sag_mm, self.carry_sag_mm, self.min_cz, self.max_cz, self.max_roll, self.max_pitch
            drop_l = 1 if lift_sag_mm > a.lift_sag_tol else 0
            drop_c = 1 if min_cz < (z_rest + 0.025) else 0
            self.send_cart_line('Lower', (a.dst_x, a.dst_y, zl), (a.dst_x, a.dst_y, zg), hs, a.grip, 2.2, 6, 0.5, box_yaw_rad=yaw0, grip_yaw_deg=gy)
        tx, ty = (a.dst_x, a.dst_y) if do_move else (bx, by)
        self.send_pair('Release', solve_ik(BASE_L, tx-dx_s, ty-dy_s, zg, gy), solve_ik(BASE_R, tx+dx_s, ty+dy_s, zg, gy), FINGER_OPEN, 1.2, 0.6)
        self.send_cart_line('Retract_Up', (tx, ty, zg), (tx, ty, za), hs, FINGER_OPEN, 1.8, 5, 0.4, box_yaw_rad=yaw0, grip_yaw_deg=gy)
        self.send_pair('Retract_Home', H, H, FINGER_OPEN, 2.2, 0.8)
        be = self.get_box()
        err_mm = math.hypot(be[0]-a.dst_x, be[1]-a.dst_y)*1000.0
        z_err_mm = abs(be[2]-z_rest)*1000.0
        end_tilt = max(abs(be[3]), abs(be[4]))
        yaw_err = abs(math.degrees(wrap_pi(math.radians(be[5]-b0[5]))))
        dropped = 1 if (drop_l or drop_c) else 0
        ok = 1 if (grasp_ok and lift_mm>=45.0 and not dropped and carry_sag_mm<=a.carry_sag_tol and max_r<=a.max_tilt and max_p<=a.max_tilt and err_mm<=a.tol_mm and z_err_mm<=a.z_tol_mm and end_tilt<=a.end_tilt_tol and yaw_err<=a.yaw_tol_deg) else 0
        print(f'\n=== COOP v2 ({"BASARILI" if ok else "BASARISIZ"}) ===\n  Grasp: ok={grasp_ok} (L={l_st},R={r_st}) | Kalkis: {lift_mm:.1f}mm | LiftSag: {lift_sag_mm:.1f}mm | CarrySag: {carry_sag_mm:.1f}mm | Drop: {dropped} (L={drop_l},C={drop_c})\n  MaxTilt: r={max_r:.2f} p={max_p:.2f} deg | End: z_err={z_err_mm:.2f}mm tilt={end_tilt:.2f} yaw_err={yaw_err:.2f} deg | XY err={err_mm:.2f}mm')
        cp = Path(a.csv).expanduser()
        hdr = not cp.exists()
        with cp.open('a', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            if hdr: w.writerow(['ts','case','model','success','grasp_ok','l_state','r_state','l_fing_mm','r_fing_mm','lift_rise_mm','lift_sag_mm','min_carry_z','max_carry_z','carry_sag_mm','max_roll_deg','max_pitch_deg','end_z_err_mm','end_tilt_deg','yaw_err_deg','place_err_mm','dropped','drop_lift','drop_carry'])
            w.writerow([round(time.time(),2),a.case,a.model,ok,grasp_ok,l_st,r_st,round(l_avg*1000,2),round(r_avg*1000,2),round(lift_mm,2),round(lift_sag_mm,2),round(min_cz,4),round(max_cz,4),round(carry_sag_mm,2),round(max_r,2),round(max_p,2),round(z_err_mm,2),round(end_tilt,2),round(yaw_err,2),round(err_mm,2),dropped,drop_l,drop_c])

def main():
    p = argparse.ArgumentParser()
    for k,t,v in [('--model',str,'shared_box'),('--pose-topic',str,'/world/dual_arm_world/dynamic_pose/info'),('--dst-x',float,0.35),('--dst-y',float,0.0),('--half-span',float,0.22),('--z-off',float,0.012),('--lift',float,0.070),('--grip',float,0.0235),('--grip-yaw',float,90.0),('--tol-mm',float,12.0),('--z-tol-mm',float,5.0),('--max-tilt',float,8.0),('--end-tilt-tol',float,5.0),('--yaw-tol-deg',float,10.0),('--lift-sag-tol',float,10.0),('--carry-sag-tol',float,10.0),('--grasp-min',float,0.006),('--grasp-max',float,0.0205),('--grasp-asym',float,0.008)]:
        p.add_argument(k, type=t, default=v)
    p.add_argument('--ignore-grasp-check', action='store_true')
    p.add_argument('--use-box-yaw', action='store_true')
    p.add_argument('--case', default='nominal')
    p.add_argument('--csv', default=str(Path.home() / 'modular_arm_ws/data/coop_metrics_v3.csv'))
    args = p.parse_args(); rclpy.init(); n = CoopNode(args)
    try: n.run_task()
    finally: n.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
