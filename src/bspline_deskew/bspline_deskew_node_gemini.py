"""Node Deskewing Point Cloud — Rotational Continuous-Time Cumulative B-Spline (SO(3) / SE(3)).

Pemetaan eksponensial SO(3) memakai rumus Rodrigues dan logaritma SO(3) dari matriks
rotasi. Pemetaan SE(3) dibangun di atasnya dan dipakai untuk menggabungkan control point
pada formulasi Cumulative Cubic B-Spline:
  T(t) = T_{i-1} · ∏_{k=1..3} exp( β̃_k(u) · log(T_{i+k-2}⁻¹ T_{i+k-1}) )
"""

import math
import threading
import time
from collections import Counter, deque

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, LaserScan, PointCloud2, PointField
from std_msgs.msg import Float32, Header, String

# ============================================================
# MATEMATIKA LIE GROUP SO(3) DAN SE(3)
# ============================================================


def skew(v):
    """Matriks skew-symmetric [v]× dari vektor 3D."""
    return np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0],
    ])


def so3_exp(phi):
    """Eksponensial map SO(3): φ ∈ ℝ³ → R ∈ SO(3) memakai rumus Rodrigues."""
    theta = np.linalg.norm(phi)
    K = skew(phi)
    if theta < 1e-8:
        return np.eye(3) + K + 0.5 * K @ K
    return (
        np.eye(3)
        + (math.sin(theta) / theta) * K
        + ((1.0 - math.cos(theta)) / theta**2) * (K @ K)
    )


def so3_log(R):
    """Logaritmik map SO(3): R ∈ SO(3) → φ ∈ ℝ³."""
    cos_theta = (np.trace(R) - 1.0) / 2.0
    cos_theta = np.clip(cos_theta, -1.0, 1.0)
    theta = math.acos(cos_theta)
    if theta < 1e-8:
        return (
            np.array(
                [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]
            )
            * 0.5
        )
    factor = theta / (2.0 * math.sin(theta))
    return factor * np.array(
        [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]
    )


def se3_from_Rt(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def se3_inv(T):
    R = T[:3, :3]
    t = T[:3, 3]
    T_inv = np.eye(4)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ t
    return T_inv


def se3_exp(xi):
    """Eksponensial map SE(3) di atas SO(3): ξ = [ρ; φ] ∈ ℝ⁶ → T ∈ SE(3)."""
    rho = xi[:3]
    phi = xi[3:]
    theta = np.linalg.norm(phi)
    R = so3_exp(phi)
    K = skew(phi)
    if theta < 1e-8:
        V = np.eye(3) + 0.5 * K
    else:
        V = (
            np.eye(3)
            + ((1.0 - math.cos(theta)) / theta**2) * K
            + ((theta - math.sin(theta)) / theta**3) * (K @ K)
        )
    return se3_from_Rt(R, V @ rho)


def se3_log(T):
    """Logaritmik map SE(3) di atas SO(3): T ∈ SE(3) → ξ = [ρ; φ] ∈ ℝ⁶."""
    R = T[:3, :3]
    t = T[:3, 3]
    phi = so3_log(R)
    theta = np.linalg.norm(phi)
    K = skew(phi)
    if theta < 1e-8:
        V_inv = np.eye(3) - 0.5 * K
    else:
        V_inv = (
            np.eye(3)
            - 0.5 * K
            + (
                1.0 / theta**2
                - (1.0 + math.cos(theta)) / (2.0 * theta * math.sin(theta))
            )
            * (K @ K)
        )
    return np.concatenate([V_inv @ t, phi])


# ============================================================
# CUMULATIVE B-SPLINE SE(3)
# ============================================================

_BSPLINE_M_CUMUL = (1.0 / 6.0) * np.array(
    [
        [6.0, 0.0, 0.0, 0.0],
        [5.0, 3.0, -3.0, 1.0],
        [1.0, 3.0, 3.0, -2.0],
        [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)


def bspline_basis_cumul(u):
    return _BSPLINE_M_CUMUL @ np.array([1.0, u, u * u, u * u * u])


def bspline_dbasis_cumul(u, dt):
    return (_BSPLINE_M_CUMUL @ np.array([0.0, 1.0, 2.0 * u, 3.0 * u * u])) / dt


_DOMAIN_TOL = 1e-9


class SplineDomainError(ValueError):
    pass


def _segment_index(t, t_knots, dt, n_cp):
    if n_cp < 4:
        raise ValueError('B-Spline kubik butuh minimal 4 control point')
    if t < t_knots[1] - _DOMAIN_TOL or t > t_knots[n_cp - 2] + _DOMAIN_TOL:
        raise SplineDomainError(
            f't={t:.6f} di luar domain valid spline '
            f'[{t_knots[1]:.6f}, {t_knots[n_cp - 2]:.6f}]'
        )
    i = int(np.clip(math.floor((t - t_knots[0]) / dt), 1, n_cp - 3))
    u = float(np.clip((t - t_knots[i]) / dt, 0.0, 1.0))
    return i, u


def bspline_eval(control_points, t, t_knots, dt):
    """Evaluasi T(t) ∈ SE(3) dengan menggabungkan control point via se3_log & se3_exp."""
    i, u = _segment_index(t, t_knots, dt, len(control_points))
    beta = bspline_basis_cumul(u)
    T = control_points[i - 1].copy()
    for k in range(1, 4):
        Omega = se3_log(
            se3_inv(control_points[i + k - 2]) @ control_points[i + k - 1]
        )
        T = T @ se3_exp(beta[k] * Omega)
    return T


def imu_preintegrate(gyro_times, gyro_data, t_knots):
    n_knots = len(t_knots)
    control_points = [np.eye(4) for _ in range(n_knots)]
    for i in range(1, n_knots):
        t_prev = t_knots[i - 1]
        t_curr = t_knots[i]
        t_mid = 0.5 * (t_prev + t_curr)
        omega = np.array([
            np.interp(t_mid, gyro_times, gyro_data[:, ax]) for ax in range(3)
        ])
        dt = t_curr - t_prev
        control_points[i][:3, :3] = control_points[i - 1][:3, :3] @ so3_exp(
            omega * dt
        )
    return control_points


_I3 = np.eye(3)


def _skew_batch(v):
    K = np.zeros((v.shape[0], 3, 3))
    K[:, 0, 1] = -v[:, 2]
    K[:, 0, 2] = v[:, 1]
    K[:, 1, 0] = v[:, 2]
    K[:, 1, 2] = -v[:, 0]
    K[:, 2, 0] = -v[:, 1]
    K[:, 2, 1] = v[:, 0]
    return K


def _so3_coeffs(theta):
    small = theta < 1e-4
    th = np.where(small, 1.0, theta)
    th2 = th * th
    a = np.where(small, 1.0 - theta**2 / 6.0, np.sin(th) / th)
    b = np.where(small, 0.5 - theta**2 / 24.0, (1.0 - np.cos(th)) / th2)
    c = np.where(
        small, 1.0 / 6.0 - theta**2 / 120.0, (th - np.sin(th)) / (th2 * th)
    )
    return a, b, c


def so3_exp_batch(phi):
    a, b, _ = _so3_coeffs(np.linalg.norm(phi, axis=1))
    K = _skew_batch(phi)
    return _I3 + a[:, None, None] * K + b[:, None, None] * (K @ K)


def se3_exp_batch(xi):
    rho, phi = xi[:, :3], xi[:, 3:]
    a, b, c = _so3_coeffs(np.linalg.norm(phi, axis=1))
    K = _skew_batch(phi)
    KK = K @ K
    R = _I3 + a[:, None, None] * K + b[:, None, None] * KK
    V = _I3 + b[:, None, None] * K + c[:, None, None] * KK
    return R, np.einsum('nij,nj->ni', V, rho)


class _SplineQuery:
    def __init__(self, t, t_knots, dt, n_cp):
        t = np.asarray(t, dtype=np.float64)
        if n_cp < 4:
            raise ValueError('B-Spline kubik butuh minimal 4 control point')
        if t.size and (
            t.min() < t_knots[1] - _DOMAIN_TOL
            or t.max() > t_knots[n_cp - 2] + _DOMAIN_TOL
        ):
            raise SplineDomainError(
                f'kueri [{t.min():.6f}, {t.max():.6f}] di luar domain valid spline '
                f'[{t_knots[1]:.6f}, {t_knots[n_cp - 2]:.6f}]'
            )
        i = np.clip(
            np.floor((t - t_knots[0]) / dt).astype(np.int64), 1, n_cp - 3
        )
        u = np.clip((t - t_knots[i]) / dt, 0.0, 1.0)
        self.idx = np.stack([i - 1, i, i + 1, i + 2], axis=1)
        uvec = np.stack([np.ones_like(u), u, u * u, u * u * u], axis=1)
        duvec = np.stack(
            [np.zeros_like(u), np.ones_like(u), 2.0 * u, 3.0 * u * u], axis=1
        )
        self.beta = uvec @ _BSPLINE_M_CUMUL.T
        self.dbeta = (duvec @ _BSPLINE_M_CUMUL.T) / dt
        d2uvec = np.stack(
            [
                np.zeros_like(u),
                np.zeros_like(u),
                2.0 * np.ones_like(u),
                6.0 * u,
            ],
            axis=1,
        )
        self.d2beta = (d2uvec @ _BSPLINE_M_CUMUL.T) / (dt * dt)


def _omega_batch(phis_ext, q):
    P1 = phis_ext[q.idx[:, 0]]
    P2 = phis_ext[q.idx[:, 1]]
    P3 = phis_ext[q.idx[:, 2]]
    E2 = so3_exp_batch(q.beta[:, 2:3] * P2)
    E3 = so3_exp_batch(q.beta[:, 3:4] * P3)
    E23 = E2 @ E3
    return (
        q.dbeta[:, 1:2] * np.einsum('nji,nj->ni', E23, P1)
        + q.dbeta[:, 2:3] * np.einsum('nji,nj->ni', E3, P2)
        + q.dbeta[:, 3:4] * P3
    )


def _alpha_batch(phis_ext, q):
    P1 = phis_ext[q.idx[:, 0]]
    P2 = phis_ext[q.idx[:, 1]]
    P3 = phis_ext[q.idx[:, 2]]
    E2 = so3_exp_batch(q.beta[:, 2:3] * P2)
    E3 = so3_exp_batch(q.beta[:, 3:4] * P3)
    E23 = E2 @ E3
    d1, d2, d3 = q.dbeta[:, 1:2], q.dbeta[:, 2:3], q.dbeta[:, 3:4]
    a1, a2, a3 = q.d2beta[:, 1:2], q.d2beta[:, 2:3], q.d2beta[:, 3:4]
    tr = lambda E, v: np.einsum('nji,nj->ni', E, v)
    E2tP1 = tr(E2, P1)
    return (
        a1 * tr(E23, P1)
        + a2 * tr(E3, P2)
        + a3 * P3
        - d1 * d3 * tr(E3, np.cross(P3, E2tP1))
        - d1 * d2 * tr(E23, np.cross(P2, P1))
        + d2 * d3 * tr(E3, np.cross(P2, P3))
    )


_GL4_X = np.array([
    -0.8611363115940526,
    -0.3399810435848563,
    0.3399810435848563,
    0.8611363115940526,
])
_GL4_W = np.array([
    0.3478548451374538,
    0.6521451548625461,
    0.6521451548625461,
    0.3478548451374538,
])


def _quadrature_nodes(t_knots, dt, n_cp):
    ts, ws = [], []
    for i in range(1, n_cp - 2):
        ts.append(t_knots[i] + 0.5 * dt * (_GL4_X + 1.0))
        ws.append(0.5 * dt * _GL4_W)
    return np.concatenate(ts), np.concatenate(ws)


def build_knots(t_start, t_end, dt):
    n_seg = max(1, int(math.ceil((t_end - t_start) / dt - 1e-9)))
    return (t_start - dt) + dt * np.arange(n_seg + 3)


def _cost_split(phis, q, gyro):
    rd = (_omega_batch(phis, q) - gyro).ravel()
    data = float(rd @ rd)
    reg = getattr(q, 'reg', None)
    smooth = 0.0
    if reg is not None:
        qq, sw = reg
        ra = (sw * _alpha_batch(phis, qq)).ravel()
        smooth = float(ra @ ra)
    return {'cost_data': data, 'cost_smooth': smooth}


_FIT_EPS = 1e-6
_LM_MAX_LAMBDA = 1e12


def _phis_from_rotations(Rs):
    phis = np.zeros((len(Rs), 3))
    for j in range(len(Rs) - 1):
        phis[j] = so3_log(Rs[j].T @ Rs[j + 1])
    return phis


def _fit_setup(
    control_points, gyro_times, gyro_data, t_knots, dt, smooth_lambda=0.0
):
    n = len(control_points)
    Rs = np.stack([T[:3, :3] for T in control_points]).copy()
    q = _SplineQuery(np.asarray(gyro_times), t_knots, dt, n)
    if smooth_lambda > 0.0:
        tq, wq = _quadrature_nodes(t_knots, dt, n)
        q.reg = (
            _SplineQuery(tq, t_knots, dt, n),
            np.sqrt(smooth_lambda * wq)[:, None],
        )
    return n, Rs, q, np.asarray(gyro_data, dtype=np.float64)


def _fit_residual(phis, q, gyro):
    r = (_omega_batch(phis, q) - gyro).ravel()
    reg = getattr(q, 'reg', None)
    if reg is not None:
        qq, sw = reg
        r = np.concatenate([r, (sw * _alpha_batch(phis, qq)).ravel()])
    return r


def _fit_jacobian(Rs, phis, q, gyro, eps=_FIT_EPS):
    n = len(Rs)
    J = np.zeros((_fit_residual(phis, q, gyro).size, 3 * (n - 2)))
    for fi, ci in enumerate(range(1, n - 1)):
        for ax in range(3):
            res = []
            for sgn in (+1.0, -1.0):
                d = np.zeros(3)
                d[ax] = sgn * eps
                R_p = Rs[ci] @ so3_exp(d)
                ph = phis.copy()
                ph[ci - 1] = so3_log(Rs[ci - 1].T @ R_p)
                ph[ci] = so3_log(R_p.T @ Rs[ci + 1])
                res.append(_fit_residual(ph, q, gyro))
            J[:, 3 * fi + ax] = (res[0] - res[1]) / (2.0 * eps)
    return J


def _jacobian_cond(J):
    sv = np.linalg.svd(J, compute_uv=False)
    if sv.size < J.shape[1] or sv[-1] <= 1e-14 * max(sv[0], 1e-300):
        return float('inf')
    return float(sv[0] / sv[-1])


def _apply_step(Rs, step):
    Rn = Rs.copy()
    for fi, ci in enumerate(range(1, len(Rs) - 1)):
        Rn[ci] = Rs[ci] @ so3_exp(step[3 * fi : 3 * fi + 3])
    return Rn, _phis_from_rotations(Rn)


def _lm_step(J, r, lam):
    H = J.T @ J
    return np.linalg.solve(H + lam * np.eye(H.shape[0]), -(J.T @ r))


def _pack_result(control_points, Rs):
    out = []
    for j, T0 in enumerate(control_points):
        T = T0.copy()
        T[:3, :3] = Rs[j]
        out.append(T)
    return out


def levenberg_marquardt_bspline(
    control_points,
    gyro_times,
    gyro_data,
    t_knots,
    dt,
    max_iter=10,
    tol=1e-6,
    lam_init=1e-3,
    smooth_lambda=0.0,
    return_info=False,
):
    n, Rs, q, gyro = _fit_setup(
        control_points, gyro_times, gyro_data, t_knots, dt, smooth_lambda
    )
    phis = _phis_from_rotations(Rs)
    r = _fit_residual(phis, q, gyro)
    cost = cost0 = float(r @ r)
    lam, it, converged, reason, cond = (
        max(float(lam_init), 1e-12),
        0,
        False,
        'max_iter',
        float('nan'),
    )

    for it in range(1, max_iter + 1):
        J = _fit_jacobian(Rs, phis, q, gyro)
        g = J.T @ r
        cond = _jacobian_cond(J)
        if np.max(np.abs(g)) < 1e-12:
            converged, reason = True, 'gradient'
            it -= 1
            break
        accepted = False
        while lam <= _LM_MAX_LAMBDA:
            try:
                step = _lm_step(J, r, lam)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            if not np.all(np.isfinite(step)):
                lam *= 10.0
                continue
            Rn, phin = _apply_step(Rs, step)
            rn = _fit_residual(phin, q, gyro)
            cn = float(rn @ rn)
            if np.isfinite(cn) and cn < cost:
                accepted = True
                break
            lam *= 4.0
        if not accepted:
            converged, reason = True, 'no_descent'
            it -= 1
            break
        drop = cost - cn
        Rs, phis, r, old = Rn, phin, rn, cost
        cost = cn
        lam = max(lam / 3.0, 1e-12)
        if drop < tol * (1.0 + old):
            converged, reason = True, 'cost_change'
            break
        if np.linalg.norm(step) < 1e-12:
            converged, reason = True, 'step'
            break

    out = _pack_result(control_points, Rs)
    if return_info:
        return (
            out,
            cost,
            {
                'iterations': it,
                'converged': converged,
                'reason': reason,
                'cost_initial': cost0,
                'cost_final': cost,
                'lambda': lam,
                'cond_J': cond,
                **_cost_split(phis, q, gyro),
            },
        )
    return out, cost


def gauss_newton_bspline(
    control_points,
    gyro_times,
    gyro_data,
    t_knots,
    dt,
    max_iter=10,
    tol=1e-6,
    smooth_lambda=0.0,
    return_info=False,
):
    n, Rs, q, gyro = _fit_setup(
        control_points, gyro_times, gyro_data, t_knots, dt, smooth_lambda
    )
    phis = _phis_from_rotations(Rs)
    r = _fit_residual(phis, q, gyro)
    cost = cost0 = float(r @ r)
    it, converged, reason, cond = 0, False, 'max_iter', float('nan')

    for it in range(1, max_iter + 1):
        J = _fit_jacobian(Rs, phis, q, gyro)
        cond = _jacobian_cond(J)
        if np.max(np.abs(J.T @ r)) < 1e-12:
            converged, reason = True, 'gradient'
            it -= 1
            break
        step = np.linalg.lstsq(J, -r, rcond=1e-10)[0]
        Rs, phis = _apply_step(Rs, step)
        r = _fit_residual(phis, q, gyro)
        old, cost = cost, float(r @ r)
        if not np.isfinite(cost):
            converged, reason = False, 'nonfinite'
            break
        if abs(old - cost) < tol * (1.0 + old):
            converged, reason = True, 'cost_change'
            break
        if np.linalg.norm(step) < 1e-12:
            converged, reason = True, 'step'
            break

    out = _pack_result(control_points, Rs)
    if return_info:
        return (
            out,
            cost,
            {
                'iterations': it,
                'converged': converged,
                'reason': reason,
                'cost_initial': cost0,
                'cost_final': cost,
                'lambda': 0.0,
                'cond_J': cond,
                **_cost_split(phis, q, gyro),
            },
        )
    return out, cost


def deskew_points_batch(control_points, t_rays, t_knots, dt, pts, t_ref=None):
    """Deskew seluruh titik menggunakan SE(3) B-Spline kumulatif."""
    n_cp = len(control_points)
    q = _SplineQuery(t_rays, t_knots, dt, n_cp)
    Cs = np.stack(control_points)
    Om = np.zeros((n_cp, 6))
    for j in range(n_cp - 1):
        Om[j] = se3_log(se3_inv(control_points[j]) @ control_points[j + 1])

    R = Cs[q.idx[:, 0], :3, :3]
    t = Cs[q.idx[:, 0], :3, 3]
    for k in range(1, 4):
        xi = Om[q.idx[:, k - 1]] * q.beta[:, k : k + 1]
        Rk, tk = se3_exp_batch(xi)
        t = t + np.einsum('nij,nj->ni', R, tk)
        R = R @ Rk
    p = np.einsum('nij,nj->ni', R, pts) + t
    if t_ref is not None:
        T_ref = bspline_eval(control_points, t_ref, t_knots, dt)
        T_ref_inv = se3_inv(T_ref)
        p = np.einsum('ij,nj->ni', T_ref_inv[:3, :3], p) + T_ref_inv[:3, 3]
    return p


# ============================================================
# VALIDASI WAKTU SENSOR & SMOOTHING SUDUT STEPPER
# ============================================================


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def scan_ray_times(
    t_stamp,
    n_rays,
    time_increment,
    scan_time,
    stamp_is='start',
    allow_scan_time_fallback=False,
):
    if n_rays < 2:
        return None, 'SCAN_TOO_SHORT'
    if time_increment > 0.0 and math.isfinite(time_increment):
        inc = time_increment
    elif (
        allow_scan_time_fallback
        and scan_time > 0.0
        and math.isfinite(scan_time)
    ):
        inc = scan_time / (n_rays - 1)
    else:
        return None, 'SCAN_NO_TIMING'
    t_first = t_stamp if stamp_is == 'start' else t_stamp - (n_rays - 1) * inc
    return t_first + np.arange(n_rays) * inc, None


def check_imu_coverage(imu_t, t_first, t_last, max_gap, min_samples):
    imu_t = np.asarray(imu_t)
    if imu_t.size < max(min_samples, 2):
        return 'IMU_INSUFFICIENT_SAMPLES'
    if imu_t[0] > t_first:
        return 'IMU_NOT_COVERING_START'
    if imu_t[-1] < t_last:
        return 'IMU_NOT_COVERING_END'
    lo = int(np.searchsorted(imu_t, t_first, side='right')) - 1
    hi = int(np.searchsorted(imu_t, t_last, side='left'))
    seg = imu_t[max(lo, 0) : hi + 1]
    if seg.size >= 2 and np.max(np.diff(seg)) > max_gap:
        return 'IMU_GAP'
    return None


def check_stepper_coverage(st, t_first, t_last):
    st = np.asarray(st)
    if st.size < 2:
        return 'STEPPER_INSUFFICIENT_SAMPLES'
    if st[0] > t_first:
        return 'STEPPER_NOT_COVERING_START'
    if st[-1] < t_last:
        return 'STEPPER_NOT_COVERING_END'
    return None


def interp_stepper_smoothed(
    t_query,
    st,
    sa,
    max_gap,
    max_jump,
    half_window=0.3,
    min_samples=8,
    max_rms=0.0017453292519943296,
):
    t_query = np.asarray(t_query, dtype=np.float64)
    st = np.asarray(st, dtype=np.float64)
    sa = np.asarray(sa, dtype=np.float64)
    if t_query.size == 0:
        return np.empty(0), None
    if st.size < 2:
        return None, 'STEPPER_INSUFFICIENT_SAMPLES'
    if np.any(np.diff(st) <= 0.0):
        return None, 'STEPPER_NON_MONOTONIC'
    reason = check_stepper_coverage(
        st, float(t_query.min()), float(t_query.max())
    )
    if reason:
        return None, reason

    sa_u = np.unwrap(sa)
    j = np.clip(np.searchsorted(st, t_query, side='right') - 1, 0, st.size - 2)
    dts = st[j + 1] - st[j]
    if np.max(dts) > max_gap:
        return None, 'STEPPER_GAP'
    if np.max(np.abs(sa_u[j + 1] - sa_u[j])) > max_jump:
        return None, 'STEPPER_DISCONTINUITY'

    frac = np.divide(
        t_query - st[j], dts, out=np.zeros_like(dts), where=dts > 0.0
    )
    base = sa_u[j] + frac * (sa_u[j + 1] - sa_u[j])

    if st.size < min_samples or half_window <= 0.0:
        return base, None

    x = st - st[0]
    y = sa_u - sa_u[0]
    cum = lambda v: np.concatenate([[0.0], np.cumsum(v)])
    sx, sy, sxx, sxy, syy = cum(x), cum(y), cum(x * x), cum(x * y), cum(y * y)
    xc = t_query - st[0]
    lo = np.searchsorted(st, t_query - half_window, side='left')
    hi = np.searchsorted(st, t_query + half_window, side='right')
    n = (hi - lo).astype(np.float64)
    Sx, Sy = sx[hi] - sx[lo], sy[hi] - sy[lo]
    Sxx, Sxy, Syy = sxx[hi] - sxx[lo], sxy[hi] - sxy[lo], syy[hi] - syy[lo]
    den = n * Sxx - Sx * Sx
    good = (
        (n >= min_samples)
        & (den > 1e-9)
        & (t_query >= st[0])
        & (t_query <= st[-1])
    )
    nn = np.where(good, n, 1.0)
    dd = np.where(good, den, 1.0)
    slope = (nn * Sxy - Sx * Sy) / dd
    icpt = (Sy - slope * Sx) / nn
    ssr = np.maximum(Syy - icpt * Sy - slope * Sxy, 0.0)
    good &= np.sqrt(ssr / nn) <= max_rms
    est = icpt + slope * xc + sa_u[0]
    return np.where(good, est, base), None


_AXIS_VECTORS = {
    'x': (1.0, 0.0, 0.0),
    'y': (0.0, 1.0, 0.0),
    'z': (0.0, 0.0, 1.0),
}


def stepper_axis_vector(axis):
    a = str(axis).strip().lower()
    sign = -1.0 if a.startswith('-') else 1.0
    a = a.lstrip('+-')
    if a not in _AXIS_VECTORS:
        raise ValueError(
            f"stepper_axis harus 'x','y','z' (opsional '-'), dapat '{axis}'"
        )
    return sign * np.array(_AXIS_VECTORS[a])


def rotate_about_axis_batch(points, angles, axis_vec):
    k = np.asarray(axis_vec, dtype=np.float64)
    c = np.cos(angles)[:, None]
    s = np.sin(angles)[:, None]
    return (
        points * c
        + np.cross(k, points) * s
        + k * ((points @ k)[:, None] * (1.0 - c))
    )


def stepper_transform_points(
    x_local, y_local, angles, axis_vec, offset=(0.0, 0.0, 0.0)
):
    p = np.column_stack(
        [x_local, y_local, np.zeros_like(x_local)]
    ) + np.asarray(offset)
    return rotate_about_axis_batch(p, angles, axis_vec)


def rpy_to_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def validate_scan_metadata(msg):
    n = len(msg.ranges)
    if n < 2:
        return 'SCAN_TOO_SHORT'
    inc, amin = msg.angle_increment, msg.angle_min
    if not (math.isfinite(inc) and math.isfinite(amin)) or inc == 0.0:
        return 'SCAN_BAD_ANGLE'
    if abs(inc) * n > 2.0 * math.pi * 1.01:
        return 'SCAN_BAD_ANGLE'
    rmin, rmax = msg.range_min, msg.range_max
    if (
        not (math.isfinite(rmin) and math.isfinite(rmax))
        or rmin < 0.0
        or rmax <= rmin
    ):
        return 'SCAN_BAD_RANGE'
    if not math.isfinite(msg.time_increment):
        return 'SCAN_NO_TIMING'
    return None


def stamp_from_sec(template, t):
    st = type(template)()
    sec = int(math.floor(t))
    ns = int(round((t - sec) * 1e9))
    if ns >= 1_000_000_000:
        sec += 1
        ns -= 1_000_000_000
    st.sec, st.nanosec = sec, ns
    return st


def classify_opt(info):
    r = info.get('reason')
    if r in ('gradient', 'cost_change', 'step'):
        return 'converged'
    if r == 'no_descent':
        return 'minimum_numerical'
    if r == 'max_iter':
        return 'max_iter'
    return 'invalid'


def estimate_gyro_bias(samples, max_std=0.02, max_abs=0.1, min_samples=10):
    a = np.asarray(samples, dtype=np.float64)
    out = {
        'n': int(len(a)),
        'bias': np.zeros(3),
        'std': np.full(3, np.nan),
        'ok': False,
        'reason': 'TOO_FEW_SAMPLES',
    }
    if len(a) < min_samples:
        return out
    out['bias'], out['std'] = a.mean(axis=0), a.std(axis=0)
    if np.max(out['std']) > max_std:
        out['reason'] = 'NOT_STATIC_STD'
    elif np.max(np.abs(out['bias'])) > max_abs:
        out['reason'] = 'NOT_STATIC_MEAN'
    else:
        out['ok'], out['reason'] = True, 'OK'
    return out


# ============================================================
# NODE ROS 2
# ============================================================


class BSplineDeskewNode(Node):
    """Node deskewing berbasis Cumulative Cubic B-Spline (SO(3) / SE(3))."""

    def __init__(self):
        super().__init__(
            'bspline_deskew_node',
            allow_undeclared_parameters=True,
        )

        self.declare_parameter('imu_topic', '/imu/data_raw')
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('raw_frame_id', '')
        self.declare_parameter('dt_knot', 0.05)
        self.declare_parameter('max_iter_gn', 10)
        self.declare_parameter('tol_gn', 1e-6)
        self.declare_parameter('imu_buffer_sec', 1.5)

        self.declare_parameter('scan_order', 'reversed')
        self.declare_parameter('scan_stamp_is', 'start')
        self.declare_parameter('stepper_axis', 'x')
        self.declare_parameter('invert_rotation', True)
        self.declare_parameter('tilt_offset_deg', 0.0)
        self.declare_parameter('tilt_smooth_s', 0.3)
        self.declare_parameter('deskew_reference', 'start')
        self.declare_parameter('lidar_offset_xyz', [0.0, 0.0, 0.0])
        self.declare_parameter('imu_to_base_rpy_deg', [0.0, 0.0, 0.0])
        self.declare_parameter('gyro_unit', 'rad')

        self.declare_parameter('range_min_override', 0.25)
        self.declare_parameter('range_max_override', 6.0)

        self.declare_parameter('world_frame_id', 'odom')
        self.declare_parameter('pivot_to_base_xyz', [0.0, 0.0, 0.0])
        self.declare_parameter('world_max_gap_s', 0.25)
        self.declare_parameter('publish_raw', True)
        self.declare_parameter('publish_map', True)
        self.declare_parameter('map_max_points', 300000)
        self.declare_parameter('map_publish_period_s', 3.0)

        self.declare_parameter('max_imu_gap_s', 0.05)
        self.declare_parameter('min_imu_samples', 5)
        self.declare_parameter('max_stepper_gap_s', 0.25)
        self.declare_parameter('max_stepper_jump_rad', 0.25)
        self.declare_parameter('stepper_angle_unit', 'rad')
        self.declare_parameter('stepper_stamped_topic', '')
        self.declare_parameter('wait_timeout_s', 0.25)
        self.declare_parameter('pending_max', 5)
        self.declare_parameter('allow_scan_time_fallback', False)
        self.declare_parameter('init_policy', 'hold')

        self.declare_parameter('optimizer', 'lm')
        self.declare_parameter('lm_lambda_init', 1e-3)
        self.declare_parameter('smooth_lambda', 1e-4)
        self.declare_parameter('min_data_ratio', 3.0)
        self.declare_parameter('max_cond_J', 1e8)
        self.declare_parameter('require_convergence', False)

        self.declare_parameter('gyro_bias_xyz', [0.0, 0.0, 0.0])
        self.declare_parameter('gyro_bias_calib_s', 0.0)
        self.declare_parameter('gyro_bias_max_std', 0.02)
        self.declare_parameter('gyro_bias_max_abs', 0.1)

        self.declare_parameter('use_worker', True)
        self.declare_parameter('max_scan_age_s', 0.5)

        self.frame_id = str(self.get_parameter('frame_id').value)
        self.raw_frame_id = (
            str(self.get_parameter('raw_frame_id').value) or self.frame_id
        )
        self.dt_knot = float(self.get_parameter('dt_knot').value)
        self.max_iter_gn = int(self.get_parameter('max_iter_gn').value)
        self.tol_gn = float(self.get_parameter('tol_gn').value)
        self.buf_sec = float(self.get_parameter('imu_buffer_sec').value)

        self.scan_order = str(self.get_parameter('scan_order').value)
        if self.scan_order not in ('forward', 'reversed'):
            raise ValueError("scan_order harus 'forward' atau 'reversed'")
        self.scan_stamp_is = str(self.get_parameter('scan_stamp_is').value)
        self.stepper_axis = str(self.get_parameter('stepper_axis').value)
        self.stepper_axis_vec = stepper_axis_vector(self.stepper_axis)
        self.rot_sign = (
            -1.0 if self.get_parameter('invert_rotation').value else 1.0
        )
        self.tilt_offset = math.radians(
            float(self.get_parameter('tilt_offset_deg').value)
        )
        self.tilt_smooth_s = float(self.get_parameter('tilt_smooth_s').value)
        self.deskew_reference = str(
            self.get_parameter('deskew_reference').value
        )
        self.lidar_offset = np.asarray(
            self.get_parameter('lidar_offset_xyz').value, dtype=np.float64
        )
        rpy = [
            math.radians(float(v))
            for v in self.get_parameter('imu_to_base_rpy_deg').value
        ]
        self.R_imu_to_base = rpy_to_matrix(*rpy)
        gyro_unit = str(self.get_parameter('gyro_unit').value)
        self.gyro_scale = math.radians(1.0) if gyro_unit == 'deg' else 1.0

        self.rmin_override = float(
            self.get_parameter('range_min_override').value
        )
        self.rmax_override = float(
            self.get_parameter('range_max_override').value
        )

        self.world_frame_id = str(self.get_parameter('world_frame_id').value)
        self.pivot_to_base = np.asarray(
            self.get_parameter('pivot_to_base_xyz').value, dtype=np.float64
        )
        self.world_max_gap = float(self.get_parameter('world_max_gap_s').value)
        self.publish_raw = bool(self.get_parameter('publish_raw').value)
        self.publish_map = bool(self.get_parameter('publish_map').value)
        self.map_cap = int(self.get_parameter('map_max_points').value)
        self.map_period = float(
            self.get_parameter('map_publish_period_s').value
        )

        self.max_imu_gap = float(self.get_parameter('max_imu_gap_s').value)
        self.min_imu_samples = int(self.get_parameter('min_imu_samples').value)
        self.max_stepper_gap = float(
            self.get_parameter('max_stepper_gap_s').value
        )
        self.max_stepper_jump = float(
            self.get_parameter('max_stepper_jump_rad').value
        )
        self.stepper_angle_unit = str(
            self.get_parameter('stepper_angle_unit').value
        )
        self.stepper_stamped_topic = str(
            self.get_parameter('stepper_stamped_topic').value
        )
        self.wait_timeout = float(self.get_parameter('wait_timeout_s').value)
        self.allow_scan_time_fallback = bool(
            self.get_parameter('allow_scan_time_fallback').value
        )
        self.init_policy = str(self.get_parameter('init_policy').value)

        self.optimizer = str(self.get_parameter('optimizer').value)
        self.lm_lambda_init = float(self.get_parameter('lm_lambda_init').value)
        self.smooth_lambda = float(self.get_parameter('smooth_lambda').value)
        self.min_data_ratio = float(self.get_parameter('min_data_ratio').value)
        self.max_cond_J = float(self.get_parameter('max_cond_J').value)
        self.require_convergence = bool(
            self.get_parameter('require_convergence').value
        )

        self.gyro_bias = np.asarray(
            self.get_parameter('gyro_bias_xyz').value, dtype=np.float64
        )
        self.gyro_bias_calib_s = float(
            self.get_parameter('gyro_bias_calib_s').value
        )
        self.gyro_bias_max_std = float(
            self.get_parameter('gyro_bias_max_std').value
        )
        self.gyro_bias_max_abs = float(
            self.get_parameter('gyro_bias_max_abs').value
        )

        self.use_worker = bool(self.get_parameter('use_worker').value)
        self.max_scan_age = float(self.get_parameter('max_scan_age_s').value)

        self._lock = threading.RLock()
        self._cv = threading.Condition(self._lock)
        self._stop = threading.Event()
        self._worker = None

        self.imu_buffer = deque()
        self.stepper_times = deque(maxlen=400)
        self.stepper_angles = deque(maxlen=400)
        self.pending = deque(maxlen=int(self.get_parameter('pending_max').value))

        self.n_scans_rx = 0
        self.n_done = 0
        self.n_ok = 0
        self.n_invalid = 0
        self.reason_counts = Counter()

        self._bias_samples = []
        self._bias_t0 = None
        self.bias_state = (
            'collecting' if self.gyro_bias_calib_s > 0.0 else 'off'
        )

        self._world_hist = deque(maxlen=4000)
        self.world_state = 'waiting'

        self._map_xyz = np.zeros((0, 3), dtype=np.float32)
        self._map_inten = np.zeros((0,), dtype=np.float32)
        self._map_rng = np.random.default_rng(7)

        imu_topic = str(self.get_parameter('imu_topic').value)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Imu, imu_topic, self.imu_callback, 50)
        if self.stepper_stamped_topic:
            self.create_subscription(
                JointState,
                self.stepper_stamped_topic,
                self.stepper_stamped_callback,
                50,
            )
        else:
            self.create_subscription(
                Float32, '/stepper/angle', self.stepper_callback, 50
            )

        self.pub_deskewed = self.create_publisher(
            PointCloud2, '/point_cloud_deskewed', 10
        )
        self.pub_raw = (
            self.create_publisher(PointCloud2, '/point_cloud_raw', 10)
            if self.publish_raw
            else None
        )
        if self.world_frame_id:
            self.pub_deskewed_world = self.create_publisher(
                PointCloud2, '/point_cloud_deskewed_world', 10
            )
            self.pub_raw_world = self.create_publisher(
                PointCloud2, '/point_cloud_raw_world', 10
            )
        if self.publish_map and self.world_frame_id:
            self.pub_map = self.create_publisher(
                PointCloud2, '/point_cloud_map', 10
            )
            self.create_timer(self.map_period, self._flush_map)
        else:
            self.pub_map = None

        self.pub_status = self.create_publisher(String, '/bspline/status', 10)

        if self.use_worker:
            self._worker = threading.Thread(
                target=self._worker_loop, name='bspline_worker', daemon=True
            )
            self._worker.start()
        else:
            self.create_timer(0.02, self._drain_pending)

        self.get_logger().info(
            f'BSplineDeskewNode aktif (scan_order={self.scan_order}, '
            f'stepper_axis={self.stepper_axis}, world_frame={self.world_frame_id or "off"})'
        )

    def shutdown_worker(self):
        self._stop.set()
        with self._cv:
            self._cv.notify_all()
        if self._worker is not None:
            self._worker.join(timeout=2.0)

    def _worker_loop(self):
        while not self._stop.is_set():
            with self._cv:
                self._cv.wait(timeout=0.02)
            try:
                self._drain_pending()
            except Exception as e:
                self.get_logger().error(
                    f'Worker error: {type(e).__name__}: {e}',
                    throttle_duration_sec=2.0,
                )

    def _wake(self):
        if self.use_worker:
            with self._cv:
                self._cv.notify()
        else:
            self._drain_pending()

    def _now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _gyro_to_base(self, arr):
        a = np.atleast_2d(np.asarray(arr, dtype=np.float64))
        return (a - self.gyro_bias) @ self.R_imu_to_base.T

    def imu_callback(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        if t <= 0.0:
            return
        omega = self.gyro_scale * np.array([
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z,
        ])
        with self._lock:
            buf = self.imu_buffer
            if buf and t <= buf[-1][0]:
                return
            buf.append((t, omega))
            self._bias_update(t, omega)
            self._world_update(t, omega)
            cutoff = t - self.buf_sec
            while buf and buf[0][0] < cutoff:
                buf.popleft()
        self._wake()

    def _bias_update(self, t, omega):
        if self.bias_state != 'collecting':
            return
        if self._bias_t0 is None:
            self._bias_t0 = t
        self._bias_samples.append(omega)
        if t - self._bias_t0 >= self.gyro_bias_calib_s:
            est = estimate_gyro_bias(
                np.array(self._bias_samples),
                self.gyro_bias_max_std,
                self.gyro_bias_max_abs,
            )
            self._bias_samples = []
            if est['ok']:
                self.gyro_bias = est['bias']
                self.bias_state = 'done'
                self.get_logger().info(
                    f'Bias gyro terkalibrasi: {np.round(est["bias"], 5).tolist()} rad/s'
                )
            else:
                self.bias_state = 'failed'
                self.get_logger().error(
                    f'Kalibrasi bias gagal ({est["reason"]}): alat harus diam saat start.'
                )

    def _world_update(self, t, omega):
        if (
            not self.world_frame_id
            or self.world_state == 'broken'
            or self.bias_state in ('collecting', 'failed')
        ):
            return
        w = self._gyro_to_base(omega)[0]
        if not self._world_hist:
            self._world_hist.append((t, np.eye(3), w))
            self.world_state = 'ok'
            return
        t0, R0, w0 = self._world_hist[-1]
        dt = t - t0
        if dt > self.world_max_gap:
            self.world_state = 'broken'
            self.get_logger().error(
                f'Celah IMU {dt * 1e3:.0f} ms > world_max_gap_s: orientasi dunia putus.'
            )
            return
        self._world_hist.append((t, R0 @ so3_exp(0.5 * (w0 + w) * dt), w))

    def _world_pose(self, t):
        with self._lock:
            if self.world_state != 'ok' or not self._world_hist:
                return None
            if (
                t < self._world_hist[0][0]
                or t > self._world_hist[-1][0] + self.max_imu_gap
            ):
                return None
            for tk, Rk, wk in reversed(self._world_hist):
                if tk <= t:
                    return Rk @ so3_exp(wk * (t - tk))
        return None

    def stepper_stamped_callback(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        if t <= 0.0 or not msg.position:
            return
        a = float(msg.position[0])
        if not math.isfinite(a):
            return
        if self.stepper_angle_unit == 'deg':
            a = math.radians(a)
        with self._lock:
            if self.stepper_times and t <= self.stepper_times[-1]:
                return
            self.stepper_times.append(t)
            self.stepper_angles.append(a)
        self._wake()

    def stepper_callback(self, msg):
        a = float(msg.data)
        if not math.isfinite(a):
            return
        if self.stepper_angle_unit == 'deg':
            a = math.radians(a)
        now = self._now_sec()
        with self._lock:
            if self.stepper_times and now <= self.stepper_times[-1]:
                return
            self.stepper_times.append(now)
            self.stepper_angles.append(a)
        self._wake()

    def scan_callback(self, msg):
        now = self._now_sec()
        with self._lock:
            self.n_scans_rx += 1
            self.pending.append((msg, now))
        self._wake()

    def _drain_pending(self):
        while True:
            with self._lock:
                if not self.pending:
                    return
                msg, t_rx = self.pending[0]
            ctx = self._check_scan(msg)
            with self._lock:
                if ctx['wait']:
                    return
                if not self.pending or self.pending[0][0] is not msg:
                    continue
                self.pending.popleft()
            t_all = ctx['t_all']
            if (
                t_all is not None
                and ctx['scan_reason'] is None
                and self._now_sec() - float(t_all[-1]) > self.max_scan_age
            ):
                ctx['scan_reason'] = 'STALE_SCAN'
            self._process_scan(msg, t_rx, ctx)

    def _check_scan(self, msg):
        ctx = {
            'wait': False,
            'scan_reason': None,
            'imu_reason': None,
            'st_reason': None,
            't_all': None,
        }
        t_stamp = stamp_to_sec(msg.header.stamp)
        if t_stamp <= 0.0:
            ctx['scan_reason'] = 'SCAN_NO_STAMP'
            return ctx
        bad = validate_scan_metadata(msg)
        if bad:
            ctx['scan_reason'] = bad
            return ctx
        t_all, reason = scan_ray_times(
            t_stamp,
            len(msg.ranges),
            msg.time_increment,
            msg.scan_time,
            self.scan_stamp_is,
            self.allow_scan_time_fallback,
        )
        if reason:
            ctx['scan_reason'] = reason
            return ctx
        ctx['t_all'] = t_all
        t_first, t_last = float(t_all[0]), float(t_all[-1])

        with self._lock:
            imu_snapshot = list(self.imu_buffer)
            st = np.fromiter(
                self.stepper_times,
                dtype=np.float64,
                count=len(self.stepper_times),
            )
            sa = np.fromiter(
                self.stepper_angles,
                dtype=np.float64,
                count=len(self.stepper_angles),
            )
        imu_t = np.fromiter(
            (ts for ts, _ in imu_snapshot),
            dtype=np.float64,
            count=len(imu_snapshot),
        )
        ctx['st_t'] = st
        ctx['st_a'] = sa
        ctx['imu_t'] = imu_t
        ctx['imu_snapshot'] = imu_snapshot

        need_lo, need_hi = t_first, t_last
        if self.init_policy == 'wait':
            K = build_knots(t_first, t_last, self.dt_knot)
            mids = 0.5 * (K[:-1] + K[1:])
            need_lo = min(t_first, float(mids.min()))
            need_hi = max(t_last, float(mids.max()))

        ctx['imu_reason'] = check_imu_coverage(
            imu_t, need_lo, need_hi, self.max_imu_gap, self.min_imu_samples
        )
        ctx['st_reason'] = check_stepper_coverage(st, t_first, t_last)

        waitable = {'IMU_NOT_COVERING_END', 'STEPPER_NOT_COVERING_END'}
        wants_wait = (ctx['imu_reason'] in waitable) or (
            ctx['st_reason'] in waitable
        )
        now = self._now_sec()
        if (
            wants_wait
            and (now - need_hi) < self.wait_timeout
            and (now - t_last) < 0.9 * self.max_scan_age
        ):
            ctx['wait'] = True
        return ctx

    def _publish_status(self, state, reasons, extra=''):
        if state != 'OK':
            with self._lock:
                for r in reasons:
                    self.reason_counts[r] += 1
        msg = String()
        msg.data = (
            f'state={state} reasons={",".join(reasons) if reasons else "-"} '
            f'scan_order={self.scan_order} stepper_axis={self.stepper_axis}'
            f'{" " + extra if extra else ""}'
        )
        self.pub_status.publish(msg)

    def _process_scan(self, msg, t_rx, ctx):
        t_start_proc = time.perf_counter()
        self.n_done += 1

        if ctx['scan_reason']:
            self.n_invalid += 1
            self._publish_status('INVALID', [ctx['scan_reason']])
            return

        t_all = ctx['t_all']
        off = float(t_all[0])

        ranges = np.asarray(msg.ranges, dtype=np.float64)
        rmin = (
            self.rmin_override
            if self.rmin_override > 0.0
            else float(msg.range_min)
        )
        rmax = (
            self.rmax_override
            if self.rmax_override > 0.0
            else float(msg.range_max)
        )
        idxs = np.where((ranges > rmin) & (ranges < rmax) & np.isfinite(ranges))[0]
        if len(idxs) == 0:
            self._publish_status('INVALID', ['NO_VALID_RAYS'])
            return

        inten_raw = np.asarray(msg.intensities, dtype=np.float32)
        if inten_raw.size < ranges.size:
            pad = np.zeros(ranges.size, dtype=np.float32)
            pad[: inten_raw.size] = inten_raw
            inten_raw = pad
        inten_valid = inten_raw[idxs]

        time_idx = (
            idxs if self.scan_order == 'forward' else len(ranges) - 1 - idxs
        )
        t_rays = t_all[time_idx] - off
        r_valid = ranges[idxs]
        scan_angles = msg.angle_min + idxs * msg.angle_increment
        x_local = r_valid * np.cos(scan_angles)
        y_local = r_valid * np.sin(scan_angles)

        st = ctx['st_t'] - off
        sa = ctx['st_a']
        angles, st_reason = interp_stepper_smoothed(
            t_rays,
            st,
            sa,
            self.max_stepper_gap,
            self.max_stepper_jump,
            half_window=self.tilt_smooth_s,
        )
        if angles is None:
            self.n_invalid += 1
            self._publish_status('INVALID', [st_reason])
            return

        a_all = self.rot_sign * angles + self.tilt_offset
        pts = stepper_transform_points(
            x_local, y_local, a_all, self.stepper_axis_vec, self.lidar_offset
        )

        stamp_msg = msg.header.stamp
        if self.pub_raw:
            self.pub_raw.publish(
                self._make_cloud(pts, stamp_msg, self.raw_frame_id, inten_valid)
            )

        if ctx['imu_reason']:
            self.n_invalid += 1
            self._publish_status('RAW_ONLY', [ctx['imu_reason']])
            return

        if self.bias_state in ('collecting', 'failed'):
            why = (
                'GYRO_BIAS_CALIBRATING'
                if self.bias_state == 'collecting'
                else 'GYRO_BIAS_NOT_STATIC'
            )
            self.n_invalid += 1
            self._publish_status('RAW_ONLY', [why])
            return

        imu_snapshot = ctx['imu_snapshot']
        all_t = ctx['imu_t'] - off
        all_data = self._gyro_to_base([w for _, w in imu_snapshot])
        t_scan_start, t_scan_end = 0.0, float(t_all[-1] - off)

        t_knots = build_knots(t_scan_start, t_scan_end, self.dt_knot)
        sel = np.nonzero((all_t >= t_knots[1]) & (all_t <= t_knots[-2]))[0]
        if len(sel) < self.min_imu_samples:
            self.n_invalid += 1
            self._publish_status('RAW_ONLY', ['IMU_INSUFFICIENT_IN_DOMAIN'])
            return
        gyro_times = all_t[sel]
        gyro_data = all_data[sel]

        n_par = 3 * (len(t_knots) - 2)
        data_ratio = 3.0 * len(sel) / n_par
        if data_ratio < self.min_data_ratio:
            self.n_invalid += 1
            self._publish_status('RAW_ONLY', ['DATA_INSUFFICIENT_FOR_DOF'])
            return

        try:
            control_points = imu_preintegrate(all_t, all_data, t_knots)
            control_points, final_cost, opt_info = self._solve(
                control_points, gyro_times, gyro_data, t_knots
            )
            t_ref = {
                'start': t_scan_start,
                'mid': 0.5 * (t_scan_start + t_scan_end),
                'end': t_scan_end,
            }[self.deskew_reference]
            points_deskewed = deskew_points_batch(
                control_points, t_rays, t_knots, self.dt_knot, pts, t_ref=t_ref
            )
        except Exception as e:
            self.n_invalid += 1
            self._publish_status(
                'RAW_ONLY', ['DESKEW_EXCEPTION'], f'error={type(e).__name__}'
            )
            return

        quality = classify_opt(opt_info)
        if (
            not np.isfinite(opt_info['cond_J'])
            or opt_info['cond_J'] > self.max_cond_J
        ):
            self.n_invalid += 1
            self._publish_status('RAW_ONLY', ['ILL_CONDITIONED'])
            return
        if self.require_convergence and quality not in (
            'converged',
            'minimum_numerical',
        ):
            self.n_invalid += 1
            self._publish_status('RAW_ONLY', ['OPT_NOT_CONVERGED'])
            return

        t_abs_ref = off + t_ref
        if abs(t_abs_ref - stamp_to_sec(stamp_msg)) < 1e-6:
            stamp_des = stamp_msg
        else:
            stamp_des = stamp_from_sec(stamp_msg, t_abs_ref)

        self.pub_deskewed.publish(
            self._make_cloud(
                points_deskewed, stamp_des, self.frame_id, inten_valid
            )
        )

        if self.world_frame_id:
            R_wb = self._world_pose(t_abs_ref)
            if R_wb is not None:
                o = self.pivot_to_base
                pts_world = (points_deskewed + o) @ R_wb.T - o
                self.pub_deskewed_world.publish(
                    self._make_cloud(
                        pts_world, stamp_des, self.world_frame_id, inten_valid
                    )
                )
                if self.pub_raw:
                    pts_raw_world = (pts + o) @ R_wb.T - o
                    self.pub_raw_world.publish(
                        self._make_cloud(
                            pts_raw_world,
                            stamp_msg,
                            self.world_frame_id,
                            inten_valid,
                        )
                    )
                if self.pub_map is not None:
                    self._append_to_map(pts_world, inten_valid)

        self.n_ok += 1
        latency_ms = (time.perf_counter() - t_start_proc) * 1000.0
        self._publish_status(
            'OK',
            [],
            f'n_points={len(points_deskewed)} proc_ms={latency_ms:.1f} '
            f'iter={opt_info["iterations"]} cost={final_cost:.4g}',
        )

    def _solve(self, cps0, times, data, t_knots):
        kw = dict(
            max_iter=self.max_iter_gn,
            tol=self.tol_gn,
            smooth_lambda=self.smooth_lambda,
            return_info=True,
        )
        if self.optimizer == 'lm':
            return levenberg_marquardt_bspline(
                cps0,
                times,
                data,
                t_knots,
                self.dt_knot,
                lam_init=self.lm_lambda_init,
                **kw,
            )
        return gauss_newton_bspline(
            cps0, times, data, t_knots, self.dt_knot, **kw
        )

    def _append_to_map(self, xyz, inten):
        if len(xyz) == 0:
            return
        with self._lock:
            self._map_xyz = np.concatenate(
                [self._map_xyz, np.asarray(xyz, dtype=np.float32)]
            )
            self._map_inten = np.concatenate(
                [self._map_inten, np.asarray(inten, dtype=np.float32)]
            )
            if len(self._map_xyz) > self.map_cap:
                keep = self._map_rng.choice(
                    len(self._map_xyz), self.map_cap, replace=False
                )
                self._map_xyz = self._map_xyz[keep]
                self._map_inten = self._map_inten[keep]

    def _flush_map(self):
        if self.pub_map is None:
            return
        with self._lock:
            if len(self._map_xyz) == 0:
                return
            xyz = self._map_xyz.copy()
            inten = self._map_inten.copy()
        self.pub_map.publish(
            self._make_cloud(
                xyz, self.get_clock().now().to_msg(), self.world_frame_id, inten
            )
        )

    def _make_cloud(self, points, stamp, frame_id=None, intensities=None):
        pts = np.asarray(points, dtype=np.float32)
        if intensities is None:
            inten = np.zeros(len(pts), dtype=np.float32)
        else:
            inten = np.asarray(intensities, dtype=np.float32).reshape(-1)
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(
                name='intensity', offset=12, datatype=PointField.FLOAT32, count=1
            ),
        ]
        blob = np.empty((len(pts), 4), dtype=np.float32)
        blob[:, :3] = pts[:, :3]
        blob[:, 3] = inten

        msg = PointCloud2()
        msg.header = Header()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id or self.frame_id
        msg.height = 1
        msg.width = len(pts)
        msg.fields = fields
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = 16 * len(pts)
        msg.is_dense = True
        msg.data = blob.tobytes()
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = BSplineDeskewNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_worker()
        node.get_logger().info(
            f'Node berhenti. Scan diterima={node.n_scans_rx} '
            f'diproses={node.n_done} OK={node.n_ok}'
        )
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()