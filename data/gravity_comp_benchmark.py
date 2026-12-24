import csv
import sys
import time
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINTS_6 = [
    'shoulder_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint',
    'wrist_pitch_joint', 'wrist_roll_joint', 'wrist_yaw_joint'
]
TARGET_6 = np.array([0.5, 0.6, -0.8, 0.3, 0.4, -0.5], dtype=float)

# Link uzunluklari (URDF ile birebir)
L_BASE = 0.10
L1 = 0.20
L2 = 0.30
L3 = 0.25
L4 = 0.10
L5 = 0.08
L6 = 0.06
G = 9.81

# Link kutleleri (URDF ile birebir, kg)
MASSES = np.array([1.5, 1.2, 0.9, 0.4, 0.3, 0.2])
M_GRIP = 0.09       # gripper_base (0.05) + 2 parmak (2 x 0.02)
Z_GRIP_COM = 0.0898 # wrist_yaw_link orijininden birlesik gripper COM (m)
Z_PAYLOAD = L6 + 0.04  # URDF: ee_offset (0.06) + 0.04 = 0.10 m

def Tz(d):
    T = np.eye(4); T[2, 3] = d; return T
def Rx(q):
    c, s = np.cos(q), np.sin(q)
    T = np.eye(4); T[1:3, 1:3] = [[c, -s], [s, c]]; return T
def Ry(q):
    c, s = np.cos(q), np.sin(q)
    T = np.eye(4); T[0, 0] = c; T[0, 2] = s; T[2, 0] = -s; T[2, 2] = c; return T
def Rz(q):
    c, s = np.cos(q), np.sin(q)
    T = np.eye(4); T[:2, :2] = [[c, -s], [s, c]]; return T

def potential_energy(q, payload=1.5):
    T1 = Tz(L_BASE) @ Rz(q[0]) @ Tz(L1/2)
    T2 = Tz(L_BASE) @ Rz(q[0]) @ Tz(L1) @ Ry(q[1]) @ Tz(L2/2)
    T3 = Tz(L_BASE) @ Rz(q[0]) @ Tz(L1) @ Ry(q[1]) @ Tz(L2) @ Ry(q[2]) @ Tz(L3/2)
    T4 = Tz(L_BASE) @ Rz(q[0]) @ Tz(L1) @ Ry(q[1]) @ Tz(L2) @ Ry(q[2]) @ Tz(L3) @ Ry(q[3]) @ Tz(L4/2)
    T5 = Tz(L_BASE) @ Rz(q[0]) @ Tz(L1) @ Ry(q[1]) @ Tz(L2) @ Ry(q[2]) @ Tz(L3) @ Ry(q[3]) @ Tz(L4) @ Rz(q[4]) @ Tz(L5/2)
    T_w6 = Tz(L_BASE) @ Rz(q[0]) @ Tz(L1) @ Ry(q[1]) @ Tz(L2) @ Ry(q[2]) @ Tz(L3) @ Ry(q[3]) @ Tz(L4) @ Rz(q[4]) @ Tz(L5) @ Rx(q[5])
    T6 = T_w6 @ Tz(L6/2)
    T_grip = T_w6 @ Tz(Z_GRIP_COM)
    T_pay = T_w6 @ Tz(Z_PAYLOAD)

    zs = np.array([T1[2, 3], T2[2, 3], T3[2, 3], T4[2, 3], T5[2, 3], T6[2, 3]])
    return float(np.sum(MASSES * G * zs) + M_GRIP * G * T_grip[2, 3] + payload * G * T_pay[2, 3])

def gravity_torque(q, payload=1.5):
    """Analitik/hassas sayisal gradyan: tau_g = dV/dq."""
    eps = 1e-5
    tau_g = np.zeros(6)
    v0 = potential_energy(q, payload)
    for i in range(6):
        dq = np.zeros(6); dq[i] = eps
        tau_g[i] = (potential_energy(q + dq, payload) - v0) / eps
    return tau_g

def quintic(t, q0, qf, T=3.0):
    if t <= 0.0:
        return q0.copy(), np.zeros(6)
    if t >= T:
        return qf.copy(), np.zeros(6)
    s = t / T
    pos = q0 + (qf - q0) * (10*s**3 - 15*s**4 + 6*s**5)
    vel = (qf - q0) * (30*s**2 - 60*s**3 + 30*s**4) / T
    return pos, vel

class GCNode(Node):
    def __init__(self, use_gc=True, payload=1.5):
        super().__init__('gravity_comp_benchmark')
        self.use_gc = use_gc
        self.payload = payload
        self.pub = self.create_publisher(Float64MultiArray, '/joint_trajectory_controller/commands', 10)
        self.create_subscription(JointState, '/joint_states', self.cb_js, 20)
        self.q = np.zeros(6)
        self.dq = np.zeros(6)
        self.got_state = False

        # Ayarlanmis PD kazanclari (bileklerde salinimsiz sonum)
        self.kp = np.array([60.0, 120.0, 80.0, 40.0, 18.0, 14.0])
        self.kd = np.array([ 8.0,  16.0, 12.0,  6.0,  3.5,  2.8])

    def cb_js(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(n in idx for n in JOINTS_6):
            self.q = np.array([msg.position[idx[n]] for n in JOINTS_6])
            self.dq = np.array([msg.velocity[idx[n]] for n in JOINTS_6]) if msg.velocity else np.zeros(6)
            self.got_state = True

    def run(self):
        label = 'gc_on' if self.use_gc else 'gc_off'
        print(f"=== Gravity Compensation Test: {label} (payload={self.payload} kg) ===")
        t_wait = time.monotonic()
        while not self.got_state and time.monotonic() - t_wait < 5.0:
            rclpy.spin_once(self, timeout_sec=0.05)

        q0 = self.q.copy()
        errs, taus = [], []
        dt = 0.01  # 100 Hz
        T_total = 4.5
        t_start = time.monotonic()

        while True:
            t = time.monotonic() - t_start
            if t > T_total:
                break
            rclpy.spin_once(self, timeout_sec=0.002)
            qd, dqd = quintic(t, q0, TARGET_6, T=3.0)
            e = qd - self.q
            de = dqd - self.dq
            tau = self.kp * e + self.kd * de
            if self.use_gc:
                tau = tau + gravity_torque(self.q, self.payload)
            tau = np.clip(tau, -35.0, 35.0)

            msg = Float64MultiArray()
            msg.data = tau.tolist()
            self.pub.publish(msg)

            errs.append(e.copy())
            taus.append(tau.copy())
            time.sleep(max(0.0, dt - ((time.monotonic() - t_start) - t)))

        errs = np.asarray(errs)
        taus = np.asarray(taus)
        out_csv = f"gc_test_{label}.csv"
        with open(out_csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['joint', 'rmse_rad', 'max_err_rad', 'max_abs_torque_Nm'])
            print(f"\nSonuclar ({out_csv}):")
            for i, name in enumerate(JOINTS_6):
                rmse = float(np.sqrt(np.mean(errs[:, i]**2)))
                max_e = float(np.max(np.abs(errs[:, i])))
                max_t = float(np.max(np.abs(taus[:, i])))
                w.writerow([name, rmse, max_e, max_t])
                print(f"  {name:22s} | RMSE={rmse:.5f} rad | max|e|={max_e:.5f} rad | max|tau|={max_t:.2f} Nm")

def main():
    use_gc = bool(int(sys.argv[1])) if len(sys.argv) > 1 else True
    payload = float(sys.argv[2]) if len(sys.argv) > 2 else 1.5
    rclpy.init()
    node = GCNode(use_gc=use_gc, payload=payload)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
