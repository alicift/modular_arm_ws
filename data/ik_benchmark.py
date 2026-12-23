import time
import numpy as np

Q_MIN = np.full(6, -170.0 * np.pi / 180.0)
Q_MAX = np.full(6,  170.0 * np.pi / 180.0)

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

AXES = [
    np.array([0, 0, 1.0]),
    np.array([0, 1.0, 0]),
    np.array([0, 1.0, 0]),
    np.array([0, 1.0, 0]),
    np.array([0, 0, 1.0]),
    np.array([1.0, 0, 0]),
]
ROTS = [Rz, Ry, Ry, Ry, Rz, Rx]
OFFSETS = [0.10, 0.20, 0.30, 0.25, 0.10, 0.08]
TIP_LEN = 0.06

def fk_6dof(q):
    T = np.eye(4)
    joint_pos, joint_axes = [], []
    for i in range(6):
        T = T @ Tz(OFFSETS[i])
        joint_pos.append(T[:3, 3].copy())
        joint_axes.append(T[:3, :3] @ AXES[i])
        T = T @ ROTS[i](q[i])
    return T @ Tz(TIP_LEN), joint_pos, joint_axes

def jacobian_6dof(q):
    T_tip, jp, ja = fk_6dof(q)
    p_end = T_tip[:3, 3]
    J = np.zeros((6, 6))
    for i in range(6):
        J[:3, i] = np.cross(ja[i], p_end - jp[i])
        J[3:, i] = ja[i]
    return T_tip, J

def rot_error(R_des, R_cur):
    R_err = R_des @ R_cur.T
    vee = 0.5 * np.array([
        R_err[2, 1] - R_err[1, 2],
        R_err[0, 2] - R_err[2, 0],
        R_err[1, 0] - R_err[0, 1],
    ])
    sin_t = np.linalg.norm(vee)
    cos_t = np.clip((np.trace(R_err) - 1.0) / 2.0, -1.0, 1.0)
    theta = np.arctan2(sin_t, cos_t)
    if sin_t < 1e-8:
        if cos_t > 0:
            return np.zeros(3)
        axis = np.sqrt(np.maximum((np.diag(R_err) + 1.0) / 2.0, 0.0))
        return np.pi * axis / (np.linalg.norm(axis) + 1e-12)
    return theta * (vee / sin_t)

def solve_ik_dls(T_des, q_init=None, max_iter=400,
                 pos_tol=1e-4, rot_tol=1e-3, step_max=0.4):
    q = np.zeros(6) if q_init is None else q_init.copy()
    p_des, R_des = T_des[:3, 3], T_des[:3, :3]
    for it in range(1, max_iter + 1):
        T_cur, J = jacobian_6dof(q)
        e_p = p_des - T_cur[:3, 3]
        e_r = rot_error(R_des, T_cur[:3, :3])
        np_err, nr_err = np.linalg.norm(e_p), np.linalg.norm(e_r)
        if np_err < pos_tol and nr_err < rot_tol:
            return q, True, it, np_err, nr_err
        e = np.concatenate([e_p, e_r])
        # Adaptif sonumleme: hata buyukken stabil, yaklastikca hizli
        lam = np.clip(0.005 + 0.05 * np.linalg.norm(e), 0.005, 0.1)
        dq = J.T @ np.linalg.solve(J @ J.T + (lam ** 2) * np.eye(6), e)
        nrm = np.linalg.norm(dq)
        if nrm > step_max:
            dq *= step_max / nrm
        q = np.clip(q + dq, Q_MIN, Q_MAX)
    T_cur, _ = jacobian_6dof(q)
    return q, False, max_iter, np.linalg.norm(p_des - T_cur[:3, 3]), np.linalg.norm(rot_error(R_des, T_cur[:3, :3]))

def main():
    rng = np.random.default_rng(42)
    N = 50
    q_targets = rng.uniform(-120*np.pi/180, 120*np.pi/180, size=(N, 6))
    q_targets[:, 2] = np.where(np.abs(q_targets[:, 2]) < 0.25, 0.5 * np.sign(q_targets[:, 2] + 1e-6), q_targets[:, 2])

    ok, iters, pos_errs, rot_errs, times_ms, restarts_used, failed = 0, [], [], [], [], [], []
    for i in range(N):
        T_des, _, _ = fk_6dof(q_targets[i])
        t0 = time.perf_counter()
        best = None
        for r in range(15):
            q0 = np.zeros(6) if r == 0 else rng.uniform(-2.6, 2.6, size=6)
            q_sol, conv, it, ep, er = solve_ik_dls(T_des, q_init=q0)
            if best is None or (conv and not best[0]) or (not best[0] and (ep + er) < (best[2] + best[3])):
                best = (conv, it, ep, er, r + 1)
            if conv:
                break
        dt_ms = (time.perf_counter() - t0) * 1e3
        conv, it, ep, er, ru = best
        if conv:
            ok += 1
            iters.append(it)
            pos_errs.append(ep * 1e3)
            rot_errs.append(er)
            times_ms.append(dt_ms)
            restarts_used.append(ru)
        else:
            failed.append((i, ep * 1e3, er))

    print(f"=== 6-DoF Damped Least-Squares IK Benchmark v3 (N={N}) ===")
    print(f"Yakinsama orani : {ok}/{N} ({100.0*ok/N:.1f}%)  [Kriter >= 98%]")
    if ok > 0:
        print(f"Restart (ort/max): {np.mean(restarts_used):.2f} / {np.max(restarts_used)}")
        print(f"Iterasyon (ort/max): {np.mean(iters):.1f} / {np.max(iters)}")
        print(f"Konum hatasi (ort/max): {np.mean(pos_errs):.5f} / {np.max(pos_errs):.5f} mm")
        print(f"Aci hatasi   (ort/max): {np.mean(rot_errs):.6f} / {np.max(rot_errs):.6f} rad")
        print(f"Cozum suresi (ort/max): {np.mean(times_ms):.2f} / {np.max(times_ms):.2f} ms")
    if failed:
        print("\nYakinsamayan pozlar:")
        for idx, ep_mm, er in failed:
            print(f"  poz #{idx}: konum_hata={ep_mm:.3f} mm, aci_hata={er:.4f} rad")

if __name__ == '__main__':
    main()
