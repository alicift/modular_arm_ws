import csv
import sys
import time
import numpy as np
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.msg import JointTrajectoryControllerState
from rosgraph_msgs.msg import Clock

JOINTS_4 = ['shoulder_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint', 'wrist_pitch_joint']
JOINTS_6 = JOINTS_4 + ['wrist_roll_joint', 'wrist_yaw_joint']

TARGET_4 = [0.5, 0.6, -0.8, 0.3]
TARGET_6 = [0.5, 0.6, -0.8, 0.3, 0.4, -0.5]


def sample_quintic(q0, qf, T=3.0, dt=0.1):
    q0, qf = np.asarray(q0, dtype=float), np.asarray(qf, dtype=float)
    dq = qf - q0
    a0 = q0
    a3 = 10.0 * dq / (T ** 3)
    a4 = -15.0 * dq / (T ** 4)
    a5 = 6.0 * dq / (T ** 5)
    pts = []
    for t in np.arange(dt, T + 1e-9, dt):
        pt = JointTrajectoryPoint()
        pt.positions = (a0 + a3*t**3 + a4*t**4 + a5*t**5).tolist()
        pt.velocities = (3*a3*t**2 + 4*a4*t**3 + 5*a5*t**4).tolist()
        pt.accelerations = (6*a3*t + 12*a4*t**2 + 20*a5*t**3).tolist()
        sec = int(t)
        pt.time_from_start = Duration(sec=sec, nanosec=int(round((t - sec) * 1e9)))
        pts.append(pt)
    return pts


class BenchmarkNode(Node):
    def __init__(self, dof, n_runs=10):
        super().__init__(f'benchmark_{dof}dof')
        self.dof = dof
        self.n_runs = n_runs
        self.names = JOINTS_4 if dof == 4 else JOINTS_6
        self.target = TARGET_4 if dof == 4 else TARGET_6

        self.pub = self.create_publisher(
            JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10
        )
        self.create_subscription(JointState, '/joint_states', self.cb_js, 50)
        self.create_subscription(
            JointTrajectoryControllerState,
            '/joint_trajectory_controller/controller_state',
            self.cb_cs, 50
        )
        self.create_subscription(Clock, '/clock', self.cb_clk, 50)

        self.recording = False
        self.js_times = []
        self.err_samples = []
        self.sim_time = None

    def cb_clk(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def cb_js(self, msg):
        if not self.recording:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.js_times.append(t)

    def cb_cs(self, msg):
        if not self.recording:
            return
        # error.positions sirasini self.names ile esle
        idx = {n: i for i, n in enumerate(msg.joint_names)}
        if all(n in idx for n in self.names):
            self.err_samples.append([msg.error.positions[idx[n]] for n in self.names])

    def spin_for(self, real_sec):
        t0 = time.monotonic()
        while time.monotonic() - t0 < real_sec:
            rclpy.spin_once(self, timeout_sec=0.01)

    def send_quintic(self, q0, qf, T=3.0):
        msg = JointTrajectory()
        msg.joint_names = self.names
        msg.points = sample_quintic(q0, qf, T=T, dt=0.1)
        self.pub.publish(msg)

    def run(self):
        print(f"=== {self.dof}-DoF Benchmark Basliyor (N={self.n_runs}) ===")
        self.spin_for(2.0)

        # Baslangicta sifira cek
        self.send_quintic([0.0]*self.dof, [0.0]*self.dof, T=1.0)
        self.spin_for(2.0)

        rows = []
        for i in range(1, self.n_runs + 1):
            self.js_times.clear()
            self.err_samples.clear()

            t_real_start = time.monotonic()
            t_sim_start = self.sim_time if self.sim_time is not None else 0.0
            self.recording = True

            # 0 -> hedef (3 s hareket + 1.5 s oturma)
            self.send_quintic([0.0]*self.dof, self.target, T=3.0)
            self.spin_for(4.5)

            self.recording = False
            t_real_end = time.monotonic()
            t_sim_end = self.sim_time if self.sim_time is not None else t_sim_start

            real_dt = t_real_end - t_real_start
            sim_dt = t_sim_end - t_sim_start
            rtf = sim_dt / real_dt if real_dt > 0 else 0.0

            errs = np.asarray(self.err_samples) if self.err_samples else np.zeros((1, self.dof))
            rmse_all = float(np.sqrt(np.mean(errs ** 2)))
            max_err = float(np.max(np.abs(errs)))

            js_t = np.asarray(self.js_times)
            if len(js_t) > 1:
                dts = np.diff(js_t) * 1000.0  # ms
                hz = float((len(js_t) - 1) / (js_t[-1] - js_t[0])) if js_t[-1] > js_t[0] else 0.0
                gaps_15 = int(np.sum(dts > 15.0))
            else:
                hz, gaps_15 = 0.0, 0

            print(
                f"  Kosu {i:2d}/{self.n_runs} | RMSE={rmse_all:.6f} rad | "
                f"max|e|={max_err:.6f} rad | Hz={hz:.1f} | >15ms={gaps_15} | RTF={rtf:.3f}"
            )
            rows.append([i, self.dof, rmse_all, max_err, hz, gaps_15, rtf])

            # Bir sonraki kosu icin sifira don
            self.send_quintic(self.target, [0.0]*self.dof, T=2.0)
            self.spin_for(3.0)

        out_csv = f"results_{self.dof}dof.csv"
        with open(out_csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['run', 'dof', 'rmse_rad', 'max_err_rad', 'hz', 'gaps_gt_15ms', 'rtf'])
            w.writerows(rows)

        arr = np.asarray(rows, dtype=float)
        print(f"\n--- {self.dof}-DoF Ozet (N={self.n_runs}) -> {out_csv} ---")
        print(f"  RMSE   : {np.mean(arr[:,2]):.6f} +/- {np.std(arr[:,2]):.6f} rad")
        print(f"  max|e| : {np.mean(arr[:,3]):.6f} +/- {np.std(arr[:,3]):.6f} rad")
        print(f"  Hz     : {np.mean(arr[:,4]):.2f} +/- {np.std(arr[:,4]):.2f}")
        print(f"  >15ms  : toplam {int(np.sum(arr[:,5]))}")
        print(f"  RTF    : {np.mean(arr[:,6]):.3f} +/- {np.std(arr[:,6]):.3f}")


def main():
    dof = int(sys.argv[1]) if len(sys.argv) > 1 else 4
    if dof not in (4, 6):
        print("Kullanim: python3 benchmark_4v6.py [4|6]")
        sys.exit(1)
    rclpy.init()
    node = BenchmarkNode(dof, n_runs=10)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
