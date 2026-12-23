import time
import numpy as np
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS_6 = [
    'shoulder_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint',
    'wrist_pitch_joint', 'wrist_roll_joint', 'wrist_yaw_joint'
]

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

def fk_pos(q):
    T = (Tz(.10) @ Rz(q[0]) @ Tz(.20) @ Ry(q[1]) @ Tz(.30) @ Ry(q[2])
         @ Tz(.25) @ Ry(q[3]) @ Tz(.10) @ Rz(q[4]) @ Tz(.08) @ Rx(q[5]) @ Tz(.06))
    return T[:3, 3]

def solve_ik_pos(p_target, q_init=None, max_iter=150, tol=1e-4):
    """6-DoF pozisyon odakli adaptif DLS IK (A/B hedef kutulari icin)."""
    lim = 170.0 * np.pi / 180.0
    rng = np.random.default_rng(42)
    for attempt in range(10):
        q = np.array(q_init, dtype=float) if (attempt == 0 and q_init is not None) else rng.uniform(-1.0, 1.0, 6)
        lam = 0.02
        for _ in range(max_iter):
            p = fk_pos(q)
            e = p_target - p
            err = np.linalg.norm(e)
            if err < tol:
                return q, err
            # Sayisal Jacobian (3x6)
            J = np.zeros((3, 6))
            eps = 1e-6
            for i in range(6):
                dq = np.zeros(6); dq[i] = eps
                J[:, i] = (fk_pos(q + dq) - p) / eps
            JJT = J @ J.T + (lam ** 2) * np.eye(3)
            dq_step = J.T @ np.linalg.solve(JJT, e)
            q_new = np.clip(q + dq_step, -lim, lim)
            if np.linalg.norm(p_target - fk_pos(q_new)) < err:
                q = q_new
                lam = max(1e-4, lam * 0.7)
            else:
                lam = min(0.5, lam * 2.0)
    return q, np.linalg.norm(p_target - fk_pos(q))

def send_quintic(pub, q0, qf, T=2.2, dt=0.1):
    q0, qf = np.asarray(q0, dtype=float), np.asarray(qf, dtype=float)
    dq = qf - q0
    a0, a3, a4, a5 = q0, 10.0*dq/T**3, -15.0*dq/T**4, 6.0*dq/T**5
    msg = JointTrajectory()
    msg.joint_names = JOINTS_6
    for t in np.arange(dt, T + 1e-9, dt):
        pt = JointTrajectoryPoint()
        pt.positions = (a0 + a3*t**3 + a4*t**4 + a5*t**5).tolist()
        pt.velocities = (3*a3*t**2 + 4*a4*t**3 + 5*a5*t**4).tolist()
        pt.accelerations = (6*a3*t + 12*a4*t**2 + 20*a5*t**3).tolist()
        sec = int(t)
        pt.time_from_start = Duration(sec=sec, nanosec=int(round((t - sec) * 1e9)))
        msg.points.append(pt)
    pub.publish(msg)

def main():
    rclpy.init()
    node = Node('pick_place_demo')
    pub = node.create_publisher(JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
    time.sleep(1.5)

    # A (yesil kutu) ve B (turuncu kutu) noktalari
    waypoints = [
        ("Home",       np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]), None),
        ("A_Approach", None, np.array([0.45, -0.22, 0.45])),
        ("A_Pick",     None, np.array([0.45, -0.22, 0.33])),
        ("A_Lift",     None, np.array([0.45, -0.22, 0.48])),
        ("B_Approach", None, np.array([0.45,  0.22, 0.48])),
        ("B_Place",    None, np.array([0.45,  0.22, 0.33])),
        ("B_Lift",     None, np.array([0.45,  0.22, 0.48])),
        ("Home_End",   np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]), None),
    ]

    q_curr = np.zeros(6)
    for label, q_fixed, p_target in waypoints:
        if q_fixed is not None:
            q_next = q_fixed
            err_mm = 0.0
        else:
            q_next, err = solve_ik_pos(p_target, q_init=q_curr)
            err_mm = err * 1000.0
        print(f"-> {label:11s} | IK hata: {err_mm:.3f} mm")
        send_quintic(pub, q_curr, q_next, T=2.2)
        time.sleep(2.7)
        q_curr = q_next

    print("Pick-and-Place A->B demosu tamamlandi!")
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
