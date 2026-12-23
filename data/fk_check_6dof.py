import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from tf2_ros import Buffer, TransformListener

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

def fk_6dof(q):
    return (Tz(.1) @ Rz(q[0]) @ Tz(.2) @ Ry(q[1]) @ Tz(.3) @ Ry(q[2])
            @ Tz(.25) @ Ry(q[3]) @ Tz(.1) @ Rz(q[4]) @ Tz(.08) @ Rx(q[5]))

def quat_T(t, r):
    x, y, z, w = r.x, r.y, r.z, r.w
    R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                  [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                  [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = [t.x, t.y, t.z]; return T

names = ['shoulder_yaw_joint', 'shoulder_pitch_joint', 'elbow_pitch_joint',
         'wrist_pitch_joint', 'wrist_roll_joint', 'wrist_yaw_joint']
poses = [
    [0.5, 0.6, -0.8, 0.3, 0.4, -0.5],
    [-0.7, 0.4, 0.5, -0.3, -0.8, 0.6],
    [1.2, -0.5, 0.9, 0.2, 1.0, -0.9],
    [0.0, 0.9, -1.2, 0.8, -0.4, 0.7],
    [-1.5, 0.3, 0.3, 0.3, 0.6, 0.4],
]

rclpy.init()
n = Node('fk_check_6dof')
pub = n.create_publisher(JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
buf = Buffer(); TransformListener(buf, n)
latest = {}
n.create_subscription(JointState, '/joint_states',
                      lambda m: latest.update(dict(zip(m.name, m.position))), 10)

def spin(sec):
    t = time.time()
    while time.time() - t < sec:
        rclpy.spin_once(n, timeout_sec=0.05)

spin(2.0)
errs = []
for p in poses:
    msg = JointTrajectory(); msg.joint_names = names
    pt = JointTrajectoryPoint(); pt.positions = p; pt.time_from_start = Duration(sec=3)
    msg.points = [pt]; pub.publish(msg)
    spin(6.0)
    q = [latest[k] for k in names]
    tf = buf.lookup_transform('base_link', 'wrist_yaw_link', Time()).transform
    tip_tf = (quat_T(tf.translation, tf.rotation) @ Tz(.06))[:3, 3]
    tip_fk = (fk_6dof(q) @ Tz(.06))[:3, 3]
    e = np.linalg.norm(tip_tf - tip_fk) * 1e3
    errs.append(e)
    print(f"komut={p}  uc nokta FK=({tip_fk[0]:.4f},{tip_fk[1]:.4f},{tip_fk[2]:.4f}) m  fark={e:.6f} mm")
print(f"\nEn buyuk 6-DoF FK-TF2 farki: {max(errs):.6f} mm (kriter < 0.1 mm)")
rclpy.shutdown()
