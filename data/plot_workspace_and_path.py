import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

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

def fk_4dof(q):
    return (Tz(.10) @ Rz(q[0]) @ Tz(.20) @ Ry(q[1]) @ Tz(.30) @ Ry(q[2])
            @ Tz(.25) @ Ry(q[3]) @ Tz(.10))[:3, 3]

def fk_6dof(q):
    return (Tz(.10) @ Rz(q[0]) @ Tz(.20) @ Ry(q[1]) @ Tz(.30) @ Ry(q[2])
            @ Tz(.25) @ Ry(q[3]) @ Tz(.10) @ Rz(q[4]) @ Tz(.08) @ Rx(q[5]) @ Tz(.06))[:3, 3]

rng = np.random.default_rng(7)
N = 4000
lim = 170.0 * np.pi / 180.0

q4 = rng.uniform(-lim, lim, size=(N, 4))
q6 = rng.uniform(-lim, lim, size=(N, 6))

pts4 = np.array([fk_4dof(q) for q in q4])
pts6 = np.array([fk_6dof(q) for q in q6])

# --- Gorsel 1: 4-DoF vs 6-DoF 3D Workspace ---
fig = plt.figure(figsize=(12, 5.2))
ax1 = fig.add_subplot(121, projection='3d')
ax1.scatter(pts4[:, 0], pts4[:, 1], pts4[:, 2], c=pts4[:, 2], cmap='viridis', s=3, alpha=0.45)
ax1.set_title(f'4-DoF Workspace (N={N}, max R={np.linalg.norm(pts4, axis=1).max():.2f} m)')
ax1.set_xlabel('X [m]'); ax1.set_ylabel('Y [m]'); ax1.set_zlabel('Z [m]')
ax1.set_xlim(-1.0, 1.0); ax1.set_ylim(-1.0, 1.0); ax1.set_zlim(-0.7, 1.2)

ax2 = fig.add_subplot(122, projection='3d')
sc = ax2.scatter(pts6[:, 0], pts6[:, 1], pts6[:, 2], c=pts6[:, 2], cmap='plasma', s=3, alpha=0.45)
ax2.set_title(f'6-DoF Workspace (N={N}, max R={np.linalg.norm(pts6, axis=1).max():.2f} m)')
ax2.set_xlabel('X [m]'); ax2.set_ylabel('Y [m]'); ax2.set_zlabel('Z [m]')
ax2.set_xlim(-1.0, 1.0); ax2.set_ylim(-1.0, 1.0); ax2.set_zlim(-0.7, 1.2)

plt.tight_layout()
plt.savefig('workspace_4v6_3d.png', dpi=200)
print('Saved: workspace_4v6_3d.png')

# --- Gorsel 2: 6-DoF Quintic End-Effector 3D Path ---
q0 = np.zeros(6)
qf = np.array([0.5, 0.6, -0.8, 0.3, 0.4, -0.5])
T = 3.0
ts = np.linspace(0, T, 100)
tau = ts / T
s = 10*tau**3 - 15*tau**4 + 6*tau**5
qs = q0 + s[:, None] * (qf - q0)
path = np.array([fk_6dof(q) for q in qs])

fig2 = plt.figure(figsize=(6.8, 5.4))
ax = fig2.add_subplot(111, projection='3d')
ax.plot(path[:, 0], path[:, 1], path[:, 2], color='#e67e22', linewidth=2.5, label='Quintic End-Effector Path')
ax.scatter(*path[0], color='#2ecc71', s=70, label=f'Start ({path[0,0]:.2f}, {path[0,1]:.2f}, {path[0,2]:.2f})')
ax.scatter(*path[-1], color='#e74c3c', s=70, label=f'Target ({path[-1,0]:.2f}, {path[-1,1]:.2f}, {path[-1,2]:.2f})')
ax.set_xlabel('X [m]'); ax.set_ylabel('Y [m]'); ax.set_zlabel('Z [m]')
ax.set_title('6-DoF Quintic Trajectory (3D End-Effector Path)')
ax.legend(fontsize=8.5)
plt.tight_layout()
plt.savefig('quintic_path_3d.png', dpi=200)
print('Saved: quintic_path_3d.png')
