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

def fk_pos(q):
    T = (Tz(.10) @ Rz(q[0]) @ Tz(.20) @ Ry(q[1]) @ Tz(.30) @ Ry(q[2])
         @ Tz(.25) @ Ry(q[3]) @ Tz(.10) @ Rz(q[4]) @ Tz(.08) @ Rx(q[5]) @ Tz(.06))
    return T[:3, 3]

def pos_jacobian(q, eps=1e-6):
    """3x6 sayisal pozisyon Jacobian matrisi."""
    p0 = fk_pos(q)
    J = np.zeros((3, 6))
    for i in range(6):
        dq = np.zeros(6)
        dq[i] = eps
        J[:, i] = (fk_pos(q + dq) - p0) / eps
    return J

def yoshikawa_metrics(J):
    """Yoshikawa manipulability indeksi (w) ve kosul sayisi (kappa)."""
    s = np.linalg.svd(J, compute_uv=False)
    w = float(np.sqrt(max(0.0, np.linalg.det(J @ J.T))))
    kappa = float(s[0] / s[-1]) if s[-1] > 1e-8 else 1e6
    return w, kappa

def main():
    rng = np.random.default_rng(7)
    N = 6000
    lim = 170.0 * np.pi / 180.0
    qs = rng.uniform(-lim, lim, size=(N, 6))

    pts = np.zeros((N, 3))
    w_vals = np.zeros(N)
    k_vals = np.zeros(N)

    for i in range(N):
        pts[i] = fk_pos(qs[i])
        J = pos_jacobian(qs[i])
        w_vals[i], k_vals[i] = yoshikawa_metrics(J)

    # En dusuk %10 manipulability -> tekillige yakin bolge
    sing_thresh = np.percentile(w_vals, 10)
    sing_mask = w_vals <= sing_thresh

    print(f"=== 6-DoF Manipulability Analizi (N={N}) ===")
    print(f"  w_min   : {w_vals.min():.5f}")
    print(f"  w_mean  : {w_vals.mean():.5f}")
    print(f"  w_max   : {w_vals.max():.5f}")
    print(f"  Singularity threshold (%10): w <= {sing_thresh:.5f} ({sing_mask.sum()} nokta)")
    print(f"  Median condition number (kappa): {np.median(k_vals):.2f}")

    # Pick-and-Place kutu konumlari
    box_A = np.array([0.45, -0.22, 0.33])
    box_B = np.array([0.45,  0.22, 0.33])

    fig = plt.figure(figsize=(13, 5.4))

    # 1. Sol panel: 3D Workspace (Yoshikawa rengi)
    ax1 = fig.add_subplot(121, projection='3d')
    sc = ax1.scatter(pts[:, 0], pts[:, 1], pts[:, 2], c=w_vals, cmap='viridis', s=4, alpha=0.55)
    ax1.scatter(*box_A, color='#2ecc71', s=90, edgecolors='k', label='Pick A (0.45, -0.22, 0.33)')
    ax1.scatter(*box_B, color='#e67e22', s=90, edgecolors='k', label='Place B (0.45, 0.22, 0.33)')
    ax1.set_title('6-DoF Yoshikawa Manipulability Index w(q)')
    ax1.set_xlabel('X [m]'); ax1.set_ylabel('Y [m]'); ax1.set_zlabel('Z [m]')
    ax1.set_xlim(-1.0, 1.0); ax1.set_ylim(-1.0, 1.0); ax1.set_zlim(-0.7, 1.2)
    ax1.legend(fontsize=8, loc='upper left')
    cb = plt.colorbar(sc, ax=ax1, shrink=0.72, pad=0.08)
    cb.set_label('Manipulability w = sqrt(det(J J^T))')

    # 2. Sag panel: XZ kesitinde Tekillik Bolgeleri (|y| < 0.08 m)
    ax2 = fig.add_subplot(122)
    slice_mask = np.abs(pts[:, 1]) < 0.08
    normal_slice = slice_mask & (~sing_mask)
    sing_slice = slice_mask & sing_mask

    ax2.scatter(pts[normal_slice, 0], pts[normal_slice, 2], c=w_vals[normal_slice],
                cmap='viridis', s=10, alpha=0.5, label='Normal workspace')
    ax2.scatter(pts[sing_slice, 0], pts[sing_slice, 2], color='#e74c3c',
                s=14, alpha=0.75, label=f'Near-singular (w <= {sing_thresh:.3f})')
    ax2.scatter(0.45, 0.33, color='#e67e22', marker='*', s=140, edgecolors='k',
                label='Pick/Place height (x=0.45, z=0.33)')
    ax2.set_title('XZ Slice (|y| < 0.08 m): Singularity Regions')
    ax2.set_xlabel('X [m]'); ax2.set_ylabel('Z [m]')
    ax2.set_xlim(-1.0, 1.0); ax2.set_ylim(-0.7, 1.2)
    ax2.legend(fontsize=8, loc='lower left')
    ax2.grid(True, linestyle=':', alpha=0.6)

    plt.tight_layout()
    plt.savefig('manipulability_and_singularity.png', dpi=200)
    print('Saved: manipulability_and_singularity.png')

if __name__ == '__main__':
    main()
