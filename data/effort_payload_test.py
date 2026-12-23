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

JOINTS_6 = [
    'shoulder_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint',
    'wrist_pitch_joint', 'wrist_roll_joint', 'wrist_yaw_joint'
]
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


class EffortTestNode(Node):
    def __init__(self, tag):
        super().__init__('effort_payload_test')
        self.tag = tag
        self.pub = self.create_publisher(
            JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10
        )
        self.create_subscription(JointState, '/joint_states', self.cb_js, 50)
        self.create_subscription(
            JointTrajectoryControllerState,
            '/joint_trajectory_controller/controller_state',
            self.cb_cs, 50
        )
        self.recording = False
        self.err_samples = []
        self.eff_samples = []

    def cb_js(self, msg):
        if not self.recording or not msg.effort:
            return
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(n in idx for n in JOINTS_6):
            self.eff_samples.append([msg.effort[idx[n]] for n in JOINTS_6])

    def cb_cs(self, msg):
        if not self.recording:
            return
        idx = {n: i for i, n in enumerate(msg.joint_names)}
        if all(n in idx for n in JOINTS_6):
            self.err_samples.append([msg.error.positions[idx[n]] for n in JOINTS_6])

    def spin_for(self, sec):
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.01)

    def run(self):
        print(f"=== Effort Modu Yük Testi: {self.tag} ===")
        self.spin_for(2.0)

        msg = JointTrajectory()
        msg.joint_names = JOINTS_6
        msg.points = sample_quintic([0.0]*6, TARGET_6, T=3.0, dt=0.1)

        self.err_samples.clear()
        self.eff_samples.clear()
        self.recording = True
        self.pub.publish(msg)
        self.spin_for(5.0)
        self.recording = False

        errs = np.asarray(self.err_samples) if self.err_samples else np.zeros((1, 6))
        effs = np.asarray(self.eff_samples) if self.eff_samples else np.zeros((1, 6))

        out_csv = f"effort_{self.tag}.csv"
        with open(out_csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['joint', 'rmse_rad', 'max_err_rad', 'mean_abs_torque_Nm', 'max_abs_torque_Nm'])
            print(f"\nEklem bazli sonuclar ({out_csv}):")
            for i, name in enumerate(JOINTS_6):
                rmse = float(np.sqrt(np.mean(errs[:, i] ** 2)))
                max_e = float(np.max(np.abs(errs[:, i])))
                mean_tau = float(np.mean(np.abs(effs[:, i])))
                max_tau = float(np.max(np.abs(effs[:, i])))
                w.writerow([name, rmse, max_e, mean_tau, max_tau])
                print(
                    f"  {name:22s} | RMSE={rmse:.5f} rad | max|e|={max_e:.5f} rad | "
                    f"ort|tau|={mean_tau:.2f} Nm | max|tau|={max_tau:.2f} Nm"
                )


def main():
    tag = sys.argv[1] if len(sys.argv) > 1 else 'p00'
    rclpy.init()
    node = EffortTestNode(tag)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
