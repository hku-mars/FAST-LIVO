#!/usr/bin/env python3
"""ATE of a FAST-LIVO trajectory against NTU-VIRAL Leica ground truth.

usage: eval_ate.py est_tum.txt gt.txt [max_gt_gap_s]
  est_tum.txt : "t x y z qx qy qz qw" (FAST-LIVO /aft_mapped_to_init, body = Ouster IMU frame)
  gt.txt      : "t x y z" (Leica prism position, /leica/pose/relative)

The Leica tracks a prism mounted ~0.3-0.4 m away from the IMU, so besides the usual SE(3)
(Umeyama, no scale) alignment we report the ATE after also estimating that constant lever arm l
in the body frame:  p_gt ~ R_a (p_est + R_est l) + t_a  (alternating least squares).
Prints machine-readable lines "ATE_RMSE_SE3 <m>" and "ATE_RMSE_LEVER <m>".
"""
import sys
import numpy as np


def quat_to_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def umeyama(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    S = (dst - mu_d).T @ (src - mu_s) / len(src)
    U, _, Vt = np.linalg.svd(S)
    D = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        D[2, 2] = -1
    R = U @ D @ Vt
    return R, mu_d - R @ mu_s


def main():
    est = np.loadtxt(sys.argv[1], ndmin=2)
    gt = np.loadtxt(sys.argv[2], ndmin=2)
    max_gap = float(sys.argv[3]) if len(sys.argv) > 3 else 0.25
    # linearly interpolate the GT (Leica, ~16 Hz) at each estimate time; skip GT gaps > max_gap
    i = np.searchsorted(gt[:, 0], est[:, 0])
    ok = (i > 0) & (i < len(gt))
    i = np.clip(i, 1, len(gt) - 1)
    t0, t1 = gt[i - 1, 0], gt[i, 0]
    ok &= (t1 - t0) < max_gap
    a = ((est[:, 0] - t0) / np.maximum(t1 - t0, 1e-9))[:, None]
    Gi = (1 - a) * gt[i - 1, 1:4] + a * gt[i, 1:4]
    E, G = est[ok], Gi[ok]
    max_dt = max_gap
    print(f"poses: estimated {len(est)}, ground truth {len(gt)}, associated {len(E)} (GT interpolated, gaps < {max_dt}s)")
    if len(E) < 10:
        print("ATE_RMSE_SE3 nan\nATE_RMSE_LEVER nan")
        return
    P = E[:, 1:4]
    Rs = np.array([quat_to_R(q) for q in E[:, 4:8]])

    R, t = umeyama(P, G)
    err = G - (P @ R.T + t)
    rmse_se3 = np.sqrt((err ** 2).sum(1).mean())

    lever = np.zeros(3)
    for _ in range(50):
        Q = P + np.einsum('nij,j->ni', Rs, lever)
        R, t = umeyama(Q, G)
        # solve G - t = R (P + Rs l)  ->  R^T (G - t) - P = Rs l
        b = ((G - t) @ R) - P
        A = Rs.reshape(-1, 3)
        lever = np.linalg.lstsq(A, b.reshape(-1), rcond=None)[0]
    Q = P + np.einsum('nij,j->ni', Rs, lever)
    R, t = umeyama(Q, G)
    err2 = G - (Q @ R.T + t)
    rmse_lever = np.sqrt((err2 ** 2).sum(1).mean())
    length = np.linalg.norm(np.diff(G, axis=0), axis=1).sum()
    print(f"trajectory length (GT, associated part): {length:.1f} m, duration {E[-1,0]-E[0,0]:.1f} s")
    print(f"estimated prism lever arm in body frame: [{lever[0]:.3f}, {lever[1]:.3f}, {lever[2]:.3f}] m")
    print(f"ATE_RMSE_SE3 {rmse_se3:.4f}")
    print(f"ATE_RMSE_LEVER {rmse_lever:.4f}")
    print(f"ATE max (lever-corrected) {np.sqrt((err2 ** 2).sum(1)).max():.4f}")


if __name__ == '__main__':
    main()
