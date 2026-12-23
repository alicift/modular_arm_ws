import time
import numpy as np
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

def quintic_coeffs(q0, qf, T):
    # q(t) = a0 + a3*t^3 + a4*t^4 + a5*t^5  (v0=vf=a0=af=0)
    dq = qf - q0
    a0 = q0
    a3 = 10.0 * dq / (T ** 3)
    a4 = -15.0 * dq / (T ** 4)
    a5 = 6.0 * dq / (T ** 5)
    return a0, a3, a4, a5

def sample_quintic(q0, qf, T=3.0, dt=0.1):
    q0, qf = np.asarray(q0, dtype=float), np.asarray(qf, dtype=float)
    a0, a3, a4, a5 = quintic_coeffs(q0, qf, T)
    ts = np.arange(dt, T + 1e-9, dt)
    pts = []
    for t in ts:
        pos = a0 + a3*t**3 + a4*t**4 + a5*t**5
        vel = 3*a3*t**2 + 4*a4*t**3 + 5*a5*t**4
        acc = 6*a3*t + 12*a4*t**2 + 20*a5*t**3
        pt = JointTrajectoryPoint()
        pt.positions = pos.tolist()
        pt.velocities = vel.tolist()
        pt.accelerations = acc.tolist()
        sec = int(t)
        nsec = int(round((t - sec) * 1e9))
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        pts.append(pt)
    return pts

def main():
    rclpy.init()
    node = Node('quintic_sender')
    pub = node.create_publisher(JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
    names = ['shoulder_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint',
             'wrist_pitch_joint', 'wrist_roll_joint', 'wrist_yaw_joint']
    q0 = [0.0] * 6
    qf = [0.5, 0.6, -0.8, 0.3, 0.4, -0.5]
    msg = JointTrajectory()
    msg.joint_names = names
    msg.points = sample_quintic(q0, qf, T=3.0, dt=0.1)

    time.sleep(1.0)
    pub.publish(msg)
    node.get_logger().info(f'Quintic yorunge gonderildi ({len(msg.points)} nokta, T=3.0 s)')
    time.sleep(0.5)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
