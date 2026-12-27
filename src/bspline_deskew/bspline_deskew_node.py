"""Node Deskewing Point Cloud — Rotational Continuous-Time Cumulative B-Spline (SO(3)).

Fungsi matematis SE(3) dipertahankan untuk pengembangan lanjut, tetapi ESTIMASI hanya rotasi
(translasi control point = 0): ini bukan deskewing 6DoF. Lihat BATAS LINGKUP di bawah.

Implementasi sesuai proposal skripsi:
  "Optimasi Trajektori Continuous-Time Berbasis B-Spline untuk Deskewing
   Point Cloud pada Sistem Rotating 2D LiDAR UAV Real-Time"
  Asyam Udaya Sani, FILKOM UB, 2026

Referensi utama:
  - Sommer et al. (2020) — Efficient derivative computation for cumulative B-splines on Lie groups
  - Lv et al. (2020/2021) — CLINS: Continuous-time trajectory estimation
  - Furgale, Barfoot & Sibley (2012) — Continuous-time batch estimation

ALUR KERJA NODE INI (sesuai Gambar 3.1 proposal):
  1. Buffer IMU terus diperbarui dari /imu/data_raw
  2. Saat scan LiDAR masuk (/scan + /stepper/angle):
     a. Kumpulkan pengukuran giroskop IMU di rentang waktu scan
     b. Estimasi control points B-Spline via Gauss-Newton (minimasi residual ω)
     c. Deskew setiap titik: p̂ᵢ = T(tᵢ) · pᵢ
     d. Publish /point_cloud_deskewed (PointCloud2)

TARGET: latensi ≤ 100 ms per scan (batas real-time 10 Hz)

KONVENSI FRAME:
  /point_cloud_raw      : tiap titik dalam body frame (base_link) PADA WAKTU RAY-nya sendiri, setelah
                          rotasi stepper. Belum dikoreksi gerak badan, jadi BUKAN satu frame konsisten.
                          frame_id = `raw_frame_id` (default sama dengan `frame_id`). Stempel = stempel scan.
  /point_cloud_deskewed : semua titik dalam body frame (base_link) pada SATU waktu referensi t_ref
                          (`deskew_reference`). Stempel header = t_ref.

BATAS LINGKUP (jujur): trajektori diestimasi dari GIROSKOP SAJA, sehingga yang
dikoreksi hanya ROTASI badan (SO(3), translasi control point = 0). Ini BUKAN
deskewing 6DoF SE(3): translasi UAV selama satu scan (±83 ms) tidak
dikompensasi — pada kecepatan v, distorsi translasi ≈ v·0.083 m (mis. 5 m/s →
±0.4 m). Hasil deskewing = titik dalam frame body pada waktu referensi t_ref:
    p_ref = T⁻¹(t_ref)·T(tᵢ)·pᵢ ,  pᵢ = R_stepper(a(tᵢ))·p_lidar,i
Asumsi mounting: IMU di badan (tidak ikut diputar stepper); extrinsic IMU→base
lewat `imu_to_base_rpy_deg` (default identitas — BELUM dikalibrasi).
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
        [ 0.0,  -v[2],  v[1]],
        [ v[2],  0.0,  -v[0]],
        [-v[1],  v[0],  0.0 ],
    ])


def so3_exp(phi):
    """Eksponensial map SO(3): vektor rotasi φ ∈ ℝ³ → matriks rotasi R ∈ SO(3).

    Menggunakan formula Rodrigues:
      R = I + sin(θ)/θ · [φ]× + (1-cos(θ))/θ² · [φ]×²
    Degenerasi θ≈0 ditangani dengan ekspansi Taylor orde-2.
    """
    theta = np.linalg.norm(phi)
    K = skew(phi)
    if theta < 1e-8:
        return np.eye(3) + K + 0.5 * K @ K
    return np.eye(3) + (math.sin(theta) / theta) * K + \
           ((1.0 - math.cos(theta)) / theta**2) * (K @ K)


def so3_log(R):
    """Logaritmik map SO(3): R → φ (vektor rotasi).

    Menggunakan formula:
      θ = arccos((tr(R)-1)/2)
      φ = θ/(2 sin θ) · (R - Rᵀ)^∨
    """
    cos_theta = (np.trace(R) - 1.0) / 2.0
    cos_theta = np.clip(cos_theta, -1.0, 1.0)
    theta = math.acos(cos_theta)
    if theta < 1e-8:
        return np.array([R[2, 1] - R[1, 2],
                         R[0, 2] - R[2, 0],
                         R[1, 0] - R[0, 1]]) * 0.5
    factor = theta / (2.0 * math.sin(theta))
    return factor * np.array([R[2, 1] - R[1, 2],
                               R[0, 2] - R[2, 0],
                               R[1, 0] - R[0, 1]])


def se3_from_Rt(R, t):
    """Buat matriks SE(3) 4×4 dari rotasi R dan translasi t."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def se3_inv(T):
    """Invers dari elemen SE(3): T⁻¹."""
    R = T[:3, :3]
    t = T[:3, 3]
    T_inv = np.eye(4)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ t
    return T_inv


def se3_exp(xi):
    """Eksponensial map SE(3): ξ = [ρ; φ] ∈ ℝ⁶ → T ∈ SE(3).

    Menggunakan formula:
      R = exp(φ)
      t = V·ρ  dimana V = I + (1-cosθ)/θ²·[φ]× + (θ-sinθ)/θ³·[φ]×²
    """
    rho = xi[:3]
    phi = xi[3:]
    theta = np.linalg.norm(phi)
    R = so3_exp(phi)
    K = skew(phi)
    if theta < 1e-8:
        V = np.eye(3) + 0.5 * K
    else:
        V = (np.eye(3)
             + ((1.0 - math.cos(theta)) / theta**2) * K
             + ((theta - math.sin(theta)) / theta**3) * (K @ K))
    return se3_from_Rt(R, V @ rho)


def se3_log(T):
    """Logaritmik map SE(3): T → ξ = [ρ; φ] ∈ ℝ⁶."""
    R = T[:3, :3]
    t = T[:3, 3]
    phi = so3_log(R)
    theta = np.linalg.norm(phi)
    K = skew(phi)
    if theta < 1e-8:
        V_inv = np.eye(3) - 0.5 * K
    else:
        V_inv = (np.eye(3)
                 - 0.5 * K
                 + (1.0 / theta**2 - (1.0 + math.cos(theta))
                    / (2.0 * theta * math.sin(theta))) * (K @ K))
    return np.concatenate([V_inv @ t, phi])


# ============================================================
# CUMULATIVE B-SPLINE SE(3)
# ============================================================
# Referensi: Sommer et al. (2020), Lv et al. (2020)
# Formulasi kumulatif kubik: T(t) = T₀ · ∏ᵢ exp(βᵢ(u) · log(Tᵢ₋₁⁻¹ Tᵢ))

# Matriks B-spline kumulatif kubik (sesuai Sommer et al. 2020, eq. 6)
# Untuk spline kubik seragam, fungsi basis kumulatif:
#   β̃(u) = M̃ · [1, u, u², u³]ᵀ
# dimana M̃ adalah matriks kumulatif kubik standar
_BSPLINE_M_CUMUL = (1.0 / 6.0) * np.array([
    [6.0,  0.0,  0.0,  0.0],
    [5.0,  3.0, -3.0,  1.0],
    [1.0,  3.0,  3.0, -2.0],
    [0.0,  0.0,  0.0,  1.0],
], dtype=np.float64)

# Turunan basis kumulatif: β̇(u) = (1/dt) · M̃ · [0, 1, 2u, 3u²]ᵀ.
# (M̃ adalah matriks koefisien polinom; turunan cukup pada vektor [1,u,u²,u³]
#  -> [0,1,2u,3u²]. Versi lama memakai matriks yang SUDAH diturunkan dan
#  mengalikannya dengan vektor turunan: turunan terhitung dua kali -> salah.)


def bspline_basis_cumul(u):
    """Vektor basis kumulatif kubik β(u) untuk u ∈ [0,1].

    β(u) = M̃ · [1, u, u², u³]ᵀ ;  β₀ ≡ 1.
    """
    uvec = np.array([1.0, u, u*u, u*u*u])
    return _BSPLINE_M_CUMUL @ uvec


def bspline_dbasis_cumul(u, dt):
    """β̇(u) = dβ/dt = (1/dt) · M̃ · [0, 1, 2u, 3u²]ᵀ."""
    duvec = np.array([0.0, 1.0, 2.0*u, 3.0*u*u])
    return (_BSPLINE_M_CUMUL @ duvec) / dt


_DOMAIN_TOL = 1e-9


class SplineDomainError(ValueError):
    """Kueri waktu di luar domain valid [t₁, t_{n-2}] spline (dibedakan dari galat numerik;
    np.linalg.LinAlgError juga turunan ValueError)."""


def _segment_index(t, t_knots, dt, n_cp):
    """Segmen aktif i dan u=(t-tᵢ)/dt untuk kueri t.

    Segmen Sᵢ=[tᵢ,tᵢ₊₁) memakai control point (i-1, i, i+1, i+2), sehingga
    segmen yang SEMUA control point-nya nyata hanya i = 1..n-3. Domain valid
    spline adalah [t₁, t_{n-2}]. Di luar domain -> ValueError (tidak ada
    clamp diam-diam yang mengubah bentuk polinom).
    """
    if n_cp < 4:
        raise ValueError('B-Spline kubik butuh minimal 4 control point')
    if t < t_knots[1] - _DOMAIN_TOL or t > t_knots[n_cp - 2] + _DOMAIN_TOL:
        raise SplineDomainError(
            f't={t:.6f} di luar domain valid spline '
            f'[{t_knots[1]:.6f}, {t_knots[n_cp - 2]:.6f}]')
    i = int(np.clip(math.floor((t - t_knots[0]) / dt), 1, n_cp - 3))
    u = float(np.clip((t - t_knots[i]) / dt, 0.0, 1.0))
    return i, u


def bspline_eval(control_points, t, t_knots, dt):
    """Evaluasi pose T(t) ∈ SE(3) dari B-Spline kumulatif kubik.

        T(t) = T_{i-1} · ∏_{k=1..3} exp( β̃ₖ(u) · Ωₖ ),   Ωₖ = log(T_{i+k-2}⁻¹ T_{i+k-1})

    (Sommer et al. 2020). Mengembalikan T 4×4 (konvensi: T = pose body di world).
    Melempar ValueError bila t di luar domain valid [t₁, t_{n-2}].
    """
    i, u = _segment_index(t, t_knots, dt, len(control_points))
    beta = bspline_basis_cumul(u)
    T = control_points[i - 1].copy()
    for k in range(1, 4):
        Omega = se3_log(se3_inv(control_points[i + k - 2]) @ control_points[i + k - 1])
        T = T @ se3_exp(beta[k] * Omega)
    return T


def bspline_angular_velocity(control_points, t, t_knots, dt):
    """Kecepatan sudut BODY-frame ω(t) dari spline: R(t)ᵀ Ṙ(t) = [ω]×.

    Turunan: R = R₀·E₁E₂E₃ dengan Eₖ=exp(β̃ₖ φₖ), φₖ = rotasi dari Ωₖ.
    Karena Ėₖ = β̇ₖ [φₖ]× Eₖ = Eₖ β̇ₖ [φₖ]×,

        ω = β̇₁ (E₂E₃)ᵀ φ₁ + β̇₂ E₃ᵀ φ₂ + β̇₃ φ₃ .

    β̇ hanya pengali skalar pada φ; eksponen memakai β̃ (BUKAN β̇).
    Hasil tidak bergantung pada R₀ (body-frame). Sama dengan gyro IMU.
    """
    i, u = _segment_index(t, t_knots, dt, len(control_points))
    beta = bspline_basis_cumul(u)
    dbeta = bspline_dbasis_cumul(u, dt)
    phi = [None]
    for k in range(1, 4):
        Omega = se3_log(se3_inv(control_points[i + k - 2]) @ control_points[i + k - 1])
        phi.append(Omega[3:])
    E2 = so3_exp(beta[2] * phi[2])
    E3 = so3_exp(beta[3] * phi[3])
    return (dbeta[1] * ((E2 @ E3).T @ phi[1])
            + dbeta[2] * (E3.T @ phi[2])
            + dbeta[3] * phi[3])


# ============================================================
# OPTIMASI GAUSS-NEWTON
# ============================================================

def imu_preintegrate(gyro_times, gyro_data, t_knots):
    """Praintegrasi IMU untuk inisialisasi control points.

    Mengintegrasikan giroskop dengan midpoint rule untuk mendapatkan
    estimasi awal orientasi di setiap knot (translasi = 0).
    """
    n_knots = len(t_knots)
    control_points = [np.eye(4) for _ in range(n_knots)]

    for i in range(1, n_knots):
        t_prev = t_knots[i - 1]
        t_curr = t_knots[i]

        # Interpolasi giroskop di midpoint
        t_mid = 0.5 * (t_prev + t_curr)
        omega = np.array([
            np.interp(t_mid, gyro_times, gyro_data[:, ax])
            for ax in range(3)
        ])

        dt = t_curr - t_prev
        R_prev = control_points[i - 1][:3, :3]
        R_curr = R_prev @ so3_exp(omega * dt)
        control_points[i][:3, :3] = R_curr

    return control_points


# ------------------------------------------------------------
# VERSI VEKTORISASI (batch numpy) — matematika identik dengan fungsi
# skalar di atas, tetapi tanpa loop Python per titik / per pengukuran.
# ------------------------------------------------------------

_I3 = np.eye(3)


def _skew_batch(v):
    """(N,3) -> (N,3,3)."""
    K = np.zeros((v.shape[0], 3, 3))
    K[:, 0, 1] = -v[:, 2]; K[:, 0, 2] = v[:, 1]
    K[:, 1, 0] = v[:, 2];  K[:, 1, 2] = -v[:, 0]
    K[:, 2, 0] = -v[:, 1]; K[:, 2, 1] = v[:, 0]
    return K


def _so3_coeffs(theta):
    """Koefisien Rodrigues a=sinθ/θ, b=(1-cosθ)/θ², c=(θ-sinθ)/θ³ (aman di θ→0)."""
    small = theta < 1e-4
    th = np.where(small, 1.0, theta)
    th2 = th * th
    a = np.where(small, 1.0 - theta**2 / 6.0, np.sin(th) / th)
    b = np.where(small, 0.5 - theta**2 / 24.0, (1.0 - np.cos(th)) / th2)
    c = np.where(small, 1.0 / 6.0 - theta**2 / 120.0, (th - np.sin(th)) / (th2 * th))
    return a, b, c


def so3_exp_batch(phi):
    """(N,3) -> (N,3,3)."""
    a, b, _ = _so3_coeffs(np.linalg.norm(phi, axis=1))
    K = _skew_batch(phi)
    return _I3 + a[:, None, None] * K + b[:, None, None] * (K @ K)


def so3_log_batch(R):
    """(N,3,3) -> (N,3), vektorisasi so3_log."""
    tr = R[:, 0, 0] + R[:, 1, 1] + R[:, 2, 2]
    cos_th = np.clip((tr - 1.0) * 0.5, -1.0, 1.0)
    th = np.arccos(cos_th)
    small = th < 1e-6
    th_safe = np.where(small, 1.0, th)
    factor = np.where(small, 0.5 + (th * th) / 12.0, th_safe / (2.0 * np.sin(th_safe)))
    v = np.stack([R[:, 2, 1] - R[:, 1, 2],
                  R[:, 0, 2] - R[:, 2, 0],
                  R[:, 1, 0] - R[:, 0, 1]], axis=1)
    return factor[:, None] * v


def se3_exp_batch(xi):
    """(N,6) -> (R (N,3,3), t (N,3))."""
    rho, phi = xi[:, :3], xi[:, 3:]
    a, b, c = _so3_coeffs(np.linalg.norm(phi, axis=1))
    K = _skew_batch(phi)
    KK = K @ K
    R = _I3 + a[:, None, None] * K + b[:, None, None] * KK
    V = _I3 + b[:, None, None] * K + c[:, None, None] * KK
    return R, np.einsum('nij,nj->ni', V, rho)


class _SplineQuery:
    """Segmen aktif + basis β, β̇ untuk sekumpulan waktu kueri (dihitung sekali).

    Melempar ValueError bila ada kueri di luar domain valid [t₁, t_{n-2}].
    """

    def __init__(self, t, t_knots, dt, n_cp):
        t = np.asarray(t, dtype=np.float64)
        if n_cp < 4:
            raise ValueError('B-Spline kubik butuh minimal 4 control point')
        if t.size and (t.min() < t_knots[1] - _DOMAIN_TOL
                       or t.max() > t_knots[n_cp - 2] + _DOMAIN_TOL):
            raise SplineDomainError(
                f'kueri [{t.min():.6f}, {t.max():.6f}] di luar domain valid spline '
                f'[{t_knots[1]:.6f}, {t_knots[n_cp - 2]:.6f}]')
        i = np.clip(np.floor((t - t_knots[0]) / dt).astype(np.int64), 1, n_cp - 3)
        u = np.clip((t - t_knots[i]) / dt, 0.0, 1.0)
        self.idx = np.stack([i - 1, i, i + 1, i + 2], axis=1)   # semua berbeda
        uvec = np.stack([np.ones_like(u), u, u * u, u * u * u], axis=1)
        duvec = np.stack([np.zeros_like(u), np.ones_like(u), 2.0 * u, 3.0 * u * u], axis=1)
        self.beta = uvec @ _BSPLINE_M_CUMUL.T
        self.dbeta = (duvec @ _BSPLINE_M_CUMUL.T) / dt
        d2uvec = np.stack([np.zeros_like(u), np.zeros_like(u), 2.0 * np.ones_like(u), 6.0 * u], axis=1)
        self.d2beta = (d2uvec @ _BSPLINE_M_CUMUL.T) / (dt * dt)


def _omega_batch(phis_ext, q):
    """ω body-frame spline untuk semua kueri (formula sama dgn bspline_angular_velocity).

    phis_ext:(n,3): phis_ext[j] = rotasi log(R_jᵀR_{j+1}); baris terakhir 0.
    """
    P1 = phis_ext[q.idx[:, 0]]
    P2 = phis_ext[q.idx[:, 1]]
    P3 = phis_ext[q.idx[:, 2]]
    E2 = so3_exp_batch(q.beta[:, 2:3] * P2)
    E3 = so3_exp_batch(q.beta[:, 3:4] * P3)
    E23 = E2 @ E3
    return (q.dbeta[:, 1:2] * np.einsum('nji,nj->ni', E23, P1)
            + q.dbeta[:, 2:3] * np.einsum('nji,nj->ni', E3, P2)
            + q.dbeta[:, 3:4] * P3)


def _phi_between(Ra, Rb):
    return so3_log(Ra.T @ Rb)


# ------------------------------------------------------------
# VALIDASI & REGULARISASI TRAJEKTORI (P4)
# ------------------------------------------------------------

def _alpha_batch(phis_ext, q):
    """Percepatan sudut body-frame α(t) = dω/dt (analitik), untuk semua kueri.

    Dari ω = β̇₁(E₂E₃)ᵀφ₁ + β̇₂E₃ᵀφ₂ + β̇₃φ₃, dengan Ėₖ = β̇ₖ[φₖ]×Eₖ:

      α = β̈₁(E₂E₃)ᵀφ₁ + β̈₂E₃ᵀφ₂ + β̈₃φ₃
          − β̇₁β̇₃ E₃ᵀ(φ₃ × E₂ᵀφ₁) − β̇₁β̇₂ (E₂E₃)ᵀ(φ₂ × φ₁) + β̇₂β̇₃ E₃ᵀ(φ₂ × φ₃)

    Diverifikasi terhadap beda hingga di tes.
    """
    P1 = phis_ext[q.idx[:, 0]]
    P2 = phis_ext[q.idx[:, 1]]
    P3 = phis_ext[q.idx[:, 2]]
    E2 = so3_exp_batch(q.beta[:, 2:3] * P2)
    E3 = so3_exp_batch(q.beta[:, 3:4] * P3)
    E23 = E2 @ E3
    d1, d2, d3 = q.dbeta[:, 1:2], q.dbeta[:, 2:3], q.dbeta[:, 3:4]
    a1, a2, a3 = q.d2beta[:, 1:2], q.d2beta[:, 2:3], q.d2beta[:, 3:4]
    tr = lambda E, v: np.einsum('nji,nj->ni', E, v)       # Eᵀ v
    E2tP1 = tr(E2, P1)
    return (a1 * tr(E23, P1) + a2 * tr(E3, P2) + a3 * P3
            - d1 * d3 * tr(E3, np.cross(P3, E2tP1))
            - d1 * d2 * tr(E23, np.cross(P2, P1))
            + d2 * d3 * tr(E3, np.cross(P2, P3)))


def bspline_angular_acceleration(control_points, t, t_knots, dt):
    """α(t) body-frame (rad/s²) satu waktu kueri; ValueError di luar domain."""
    Rs = np.stack([T[:3, :3] for T in control_points])
    phis = np.zeros((len(Rs), 3))
    for j in range(len(Rs) - 1):
        phis[j] = so3_log(Rs[j].T @ Rs[j + 1])
    q = _SplineQuery(np.array([float(t)]), t_knots, dt, len(Rs))
    return _alpha_batch(phis, q)[0]


_GL4_X = np.array([-0.8611363115940526, -0.3399810435848563,
                   0.3399810435848563, 0.8611363115940526])
_GL4_W = np.array([0.3478548451374538, 0.6521451548625461,
                   0.6521451548625461, 0.3478548451374538])


def _quadrature_nodes(t_knots, dt, n_cp):
    """Titik & bobot Gauss-Legendre 4-titik pada tiap segmen valid i=1..n-3."""
    ts, ws = [], []
    for i in range(1, n_cp - 2):
        ts.append(t_knots[i] + 0.5 * dt * (_GL4_X + 1.0))
        ws.append(0.5 * dt * _GL4_W)
    return np.concatenate(ts), np.concatenate(ws)


def build_knots(t_start, t_end, dt):
    """Knot seragam: t₁ = t_start, t_{n-2} = t_start + n_seg·dt ≥ t_end.

    Domain valid spline [t₁, t_{n-2}] memuat seluruh [t_start, t_end].
    """
    n_seg = max(1, int(math.ceil((t_end - t_start) / dt - 1e-9)))
    return (t_start - dt) + dt * np.arange(n_seg + 3)


def split_train_val(n, val_fraction=0.2, block=3):
    """Pisahkan indeks sampel gyro menjadi (train, val) per BLOK berurutan.

    Sampel gyro bertetangga sangat berkorelasi, jadi val yang diambil acak per
    sampel akan terlalu optimis. Blok kontigu dengan jarak teratur dipakai agar
    train mengapit val. val_fraction<=0 -> tanpa validasi.
    """
    ids = np.arange(n)
    if val_fraction <= 0.0 or n < 2 * block:
        return ids, np.empty(0, dtype=np.int64)
    blk = ids // block
    step = max(2, int(round(1.0 / val_fraction)))
    mask = (blk % step) == (step // 2)
    if not mask.any():
        mask = blk == (blk.max() // 2)
    if mask.all():
        return ids, np.empty(0, dtype=np.int64)
    return ids[~mask], ids[mask]


def gyro_rms_batch(control_points, gyro_times, gyro_data, t_knots, dt):
    """RMS (rad/s) selisih ω_spline − gyro pada sampel yang diberikan (tanpa optimasi)."""
    Rs = np.stack([T[:3, :3] for T in control_points])
    phis = np.zeros((len(Rs), 3))
    for j in range(len(Rs) - 1):
        phis[j] = so3_log(Rs[j].T @ Rs[j + 1])
    q = _SplineQuery(np.asarray(gyro_times), t_knots, dt, len(Rs))
    r = _omega_batch(phis, q) - np.asarray(gyro_data)
    return float(np.sqrt(np.mean(r * r)))


def _cost_split(phis, q, gyro):
    """(biaya data, biaya smoothness) — biaya total = jumlahnya."""
    rd = (_omega_batch(phis, q) - gyro).ravel()
    data = float(rd @ rd)
    reg = getattr(q, 'reg', None)
    smooth = 0.0
    if reg is not None:
        qq, sw = reg
        ra = (sw * _alpha_batch(phis, qq)).ravel()
        smooth = float(ra @ ra)
    return {'cost_data': data, 'cost_smooth': smooth}


def stability_report(all_t, all_data, t_start, t_end, configs,
                     optimizer='lm', max_iter=10, tol=1e-6):
    """Uji kestabilan trajektori terhadap parameter spline (analisis offline).

    configs: daftar (dt_knot, smooth_lambda). Tiap konfigurasi: knot -> praintegrasi ->
    optimasi pada sampel gyro di domainnya; ω dievaluasi pada grid bersama di
    [t_start, t_end]. Mengembalikan dict: 'rms' per konfigurasi (fit pada gyro dalam
    domain masing-masing), 'omega_diff' = matriks selisih maks antar konfigurasi (rad/s),
    'grid'.
    """
    solver = levenberg_marquardt_bspline if optimizer == 'lm' else gauss_newton_bspline
    all_t = np.asarray(all_t); all_data = np.asarray(all_data)
    grid = np.linspace(t_start, t_end, 41)
    omegas, rms = [], []
    for dt, lam in configs:
        knots = build_knots(t_start, t_end, dt)
        sel = (all_t >= knots[1]) & (all_t <= knots[-2])
        cps = imu_preintegrate(all_t, all_data, knots)
        cps, _ = solver(cps, all_t[sel], all_data[sel], knots, dt,
                        max_iter=max_iter, tol=tol, smooth_lambda=lam)
        rms.append(gyro_rms_batch(cps, all_t[sel], all_data[sel], knots, dt))
        omegas.append(np.array([bspline_angular_velocity(cps, t, knots, dt) for t in grid]))
    k = len(configs)
    diff = np.zeros((k, k))
    for a in range(k):
        for b in range(k):
            diff[a, b] = np.abs(omegas[a] - omegas[b]).max()
    return {'rms': rms, 'omega_diff': diff, 'grid': grid}


# ------------------------------------------------------------
# OPTIMASI TRAJEKTORI (P3): Gauss-Newton dan Levenberg-Marquardt SUNGGUHAN
# ------------------------------------------------------------
# Parameter  θ  : perturbasi rotasi lokal (kanan) δᵢ ∈ ℝ³ dari control point bebas
#                 i = 1..n-2  (Rᵢ ← Rᵢ·exp(δᵢ)); control point 0 dan n-1 dikunci
#                 pada hasil praintegrasi (0 = penambat gauge orientasi).
# Residual   r  : r_k = ω_spline(t_k; θ) − ω̂_k  (ditumpuk, 3M×1), ω̂ dari gyro.
# Biaya         : E(θ) = Σ‖r_k‖² = rᵀr.
# Jacobian   J  : J = ∂r/∂θ (3M × 3(n-2)), beda hingga SENTRAL pada r yang eksak.
# Persamaan normal:   (JᵀJ) Δθ = −Jᵀr          (Gauss-Newton)
#                     (JᵀJ + λI) Δθ = −Jᵀr     (Levenberg-Marquardt)
# Residual hanya bergantung pada rotasi RELATIF (φ_j = log(R_jᵀR_{j+1})), sehingga
# ω tak bergantung pada R₀ (body-frame).

_FIT_EPS = 1e-6          # langkah beda hingga sentral untuk Jacobian
_LM_MAX_LAMBDA = 1e12
_PERT_MATS_DEFAULT = np.stack([
    so3_exp(np.array([sgn * _FIT_EPS if a == ax else 0.0 for a in range(3)]))
    for ax in range(3) for sgn in (+1.0, -1.0)
])  # (6, 3, 3): urutan (+x, -x, +y, -y, +z, -z)


def _phis_from_rotations(Rs):
    """φ_j = log(R_jᵀ R_{j+1}); baris terakhir 0 (padding)."""
    phis = np.zeros((len(Rs), 3))
    if len(Rs) > 1:
        phis[:-1] = so3_log_batch(np.swapaxes(Rs[:-1], -1, -2) @ Rs[1:])
    return phis


def _fit_setup(control_points, gyro_times, gyro_data, t_knots, dt, smooth_lambda=0.0):
    """Siapkan masalah fit. smooth_lambda>0 menambah regularisasi smoothness:

        E = Σ‖ω_spline(tₖ) − ω̂ₖ‖² + λ ∫‖α(t)‖² dt ,  α = dω/dt
    (integral lewat Gauss-Legendre 4-titik per segmen; disisipkan sebagai baris
    residual √(λ·w_q)·α(t_q) sehingga Jacobian/persamaan normal tetap konsisten).
    """
    n = len(control_points)
    Rs = np.stack([T[:3, :3] for T in control_points]).copy()
    q = _SplineQuery(np.asarray(gyro_times), t_knots, dt, n)   # ValueError bila di luar domain
    if smooth_lambda > 0.0:
        tq, wq = _quadrature_nodes(t_knots, dt, n)
        q.reg = (_SplineQuery(tq, t_knots, dt, n), np.sqrt(smooth_lambda * wq)[:, None])
    return n, Rs, q, np.asarray(gyro_data, dtype=np.float64)


def _fit_residual(phis, q, gyro):
    r = (_omega_batch(phis, q) - gyro).ravel()
    reg = getattr(q, 'reg', None)
    if reg is not None:
        qq, sw = reg
        r = np.concatenate([r, (sw * _alpha_batch(phis, qq)).ravel()])
    return r


def _omega_batch_multi(phis_all, q):
    """Vektorisasi _omega_batch untuk banyak perturbasi sekaligus: (P, n, 3) -> (P, M, 3)."""
    P = phis_all.shape[0]
    M = q.idx.shape[0]
    P1 = phis_all[:, q.idx[:, 0], :].reshape(-1, 3)
    P2 = phis_all[:, q.idx[:, 1], :].reshape(-1, 3)
    P3 = phis_all[:, q.idx[:, 2], :].reshape(-1, 3)
    b2 = np.broadcast_to(q.beta[None, :, 2:3], (P, M, 1)).reshape(-1, 1)
    b3 = np.broadcast_to(q.beta[None, :, 3:4], (P, M, 1)).reshape(-1, 1)
    E2 = so3_exp_batch(b2 * P2)
    E3 = so3_exp_batch(b3 * P3)
    E23 = E2 @ E3
    d1 = np.broadcast_to(q.dbeta[None, :, 1:2], (P, M, 1)).reshape(-1, 1)
    d2 = np.broadcast_to(q.dbeta[None, :, 2:3], (P, M, 1)).reshape(-1, 1)
    d3 = np.broadcast_to(q.dbeta[None, :, 3:4], (P, M, 1)).reshape(-1, 1)
    out = (d1 * np.einsum('nji,nj->ni', E23, P1)
           + d2 * np.einsum('nji,nj->ni', E3, P2)
           + d3 * P3)
    return out.reshape(P, M, 3)


def _alpha_batch_multi(phis_all, q):
    """Vektorisasi _alpha_batch untuk banyak perturbasi sekaligus: (P, n, 3) -> (P, M, 3)."""
    P = phis_all.shape[0]
    M = q.idx.shape[0]
    P1 = phis_all[:, q.idx[:, 0], :].reshape(-1, 3)
    P2 = phis_all[:, q.idx[:, 1], :].reshape(-1, 3)
    P3 = phis_all[:, q.idx[:, 2], :].reshape(-1, 3)
    b2 = np.broadcast_to(q.beta[None, :, 2:3], (P, M, 1)).reshape(-1, 1)
    b3 = np.broadcast_to(q.beta[None, :, 3:4], (P, M, 1)).reshape(-1, 1)
    E2 = so3_exp_batch(b2 * P2)
    E3 = so3_exp_batch(b3 * P3)
    E23 = E2 @ E3
    d1 = np.broadcast_to(q.dbeta[None, :, 1:2], (P, M, 1)).reshape(-1, 1)
    d2 = np.broadcast_to(q.dbeta[None, :, 2:3], (P, M, 1)).reshape(-1, 1)
    d3 = np.broadcast_to(q.dbeta[None, :, 3:4], (P, M, 1)).reshape(-1, 1)
    a1 = np.broadcast_to(q.d2beta[None, :, 1:2], (P, M, 1)).reshape(-1, 1)
    a2 = np.broadcast_to(q.d2beta[None, :, 2:3], (P, M, 1)).reshape(-1, 1)
    a3 = np.broadcast_to(q.d2beta[None, :, 3:4], (P, M, 1)).reshape(-1, 1)
    E2tP1 = np.einsum('nji,nj->ni', E2, P1)
    out = (a1 * np.einsum('nji,nj->ni', E23, P1)
           + a2 * np.einsum('nji,nj->ni', E3, P2)
           + a3 * P3
           - d1 * d3 * np.einsum('nji,nj->ni', E3, np.cross(P3, E2tP1))
           - d1 * d2 * np.einsum('nji,nj->ni', E23, np.cross(P2, P1))
           + d2 * d3 * np.einsum('nji,nj->ni', E3, np.cross(P2, P3)))
    return out.reshape(P, M, 3)


def _fit_jacobian(Rs, phis, q, gyro, eps=_FIT_EPS):
    """J = ∂r/∂θ (beda hingga sentral ter-vektorisasi penuh, identik secara matematis)."""
    n = len(Rs)
    n_free = n - 2
    n_cols = 3 * n_free
    n_pert = 2 * n_cols
    if eps == _FIT_EPS:
        pm = _PERT_MATS_DEFAULT
    else:
        pm = np.stack([
            so3_exp(np.array([sgn * eps if a == ax else 0.0 for a in range(3)]))
            for ax in range(3) for sgn in (+1.0, -1.0)
        ])

    R_p = Rs[1:n - 1, None, :, :] @ pm[None, :, :, :]                  # (n_free, 6, 3, 3)
    R_prev_T = np.swapaxes(Rs[0:n - 2], -1, -2)[:, None, :, :]
    ph_prev = so3_log_batch((R_prev_T @ R_p).reshape(-1, 3, 3)).reshape(n_free, 6, 3)
    R_next = Rs[2:n, None, :, :]
    ph_next = so3_log_batch((np.swapaxes(R_p, -1, -2) @ R_next).reshape(-1, 3, 3)).reshape(n_free, 6, 3)

    phis_all = np.broadcast_to(phis, (n_free, 6, n, 3)).copy()
    fi_idx = np.arange(n_free)
    phis_all[fi_idx, :, fi_idx, :] = ph_prev
    phis_all[fi_idx, :, fi_idx + 1, :] = ph_next
    phis_all = phis_all.reshape(n_pert, n, 3)

    om = _omega_batch_multi(phis_all, q).reshape(n_cols, 2, -1)
    J = ((om[:, 0, :] - om[:, 1, :]) / (2.0 * eps)).T                  # (3M, n_cols)

    reg = getattr(q, 'reg', None)
    if reg is not None:
        qq, sw = reg
        al = (sw[None, :, :] * _alpha_batch_multi(phis_all, qq)).reshape(n_cols, 2, -1)
        J_reg = ((al[:, 0, :] - al[:, 1, :]) / (2.0 * eps)).T
        J = np.vstack([J, J_reg])
    return J


def _jacobian_cond(J):
    """σ_max/σ_min atas SEMUA parameter; inf bila rank-deficient (mis. M·3 < jumlah parameter).

    (np.linalg.cond pada J tipis hanya melihat min(m,n) nilai singular dan menyembunyikan
    arah parameter yang tak teramati.)
    """
    sv = np.linalg.svd(J, compute_uv=False)
    if sv.size < J.shape[1] or sv[-1] <= 1e-14 * max(sv[0], 1e-300):
        return float('inf')
    return float(sv[0] / sv[-1])


def _apply_step(Rs, step):
    Rn = Rs.copy()
    n_free = len(Rs) - 2
    if n_free > 0:
        Rn[1:-1] = Rs[1:-1] @ so3_exp_batch(step.reshape(n_free, 3))
    return Rn, _phis_from_rotations(Rn)


def _lm_step(J, r, lam):
    """Selesaikan (JᵀJ + λI) Δθ = −Jᵀr."""
    H = J.T @ J
    return np.linalg.solve(H + lam * np.eye(H.shape[0]), -(J.T @ r))


def _pack_result(control_points, Rs):
    out = []
    for j, T0 in enumerate(control_points):
        T = T0.copy()
        T[:3, :3] = Rs[j]
        out.append(T)
    return out


def levenberg_marquardt_bspline(control_points, gyro_times, gyro_data,
                                t_knots, dt, max_iter=10, tol=1e-6,
                                lam_init=1e-3, smooth_lambda=0.0, return_info=False):
    """Levenberg-Marquardt: (JᵀJ + λI)Δθ = −Jᵀr dengan λ adaptif.

    Langkah diterima hanya bila E turun (λ←λ/3), selain itu λ←4λ dan dicoba
    lagi. Berhenti bila: gradien ≈ 0, penurunan relatif E < tol·(1+E), langkah
    ≈ 0, tidak ada langkah menurun (minimum numerik), atau max_iter.
    Mengembalikan (control_points, E[, info]).
    """
    n, Rs, q, gyro = _fit_setup(control_points, gyro_times, gyro_data, t_knots, dt, smooth_lambda)
    phis = _phis_from_rotations(Rs)
    r = _fit_residual(phis, q, gyro)
    cost = cost0 = float(r @ r)
    lam, it, converged, reason, cond = max(float(lam_init), 1e-12), 0, False, 'max_iter', float('nan')
    I_h = np.eye(3 * (n - 2))

    for it in range(1, max_iter + 1):
        J = _fit_jacobian(Rs, phis, q, gyro)
        g = J.T @ r
        cond = _jacobian_cond(J)
        if np.max(np.abs(g)) < 1e-12:
            converged, reason = True, 'gradient'
            it -= 1
            break
        H = J.T @ J
        neg_g = -g
        accepted = False
        while lam <= _LM_MAX_LAMBDA:
            try:
                step = np.linalg.solve(H + lam * I_h, neg_g)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            if not np.all(np.isfinite(step)):
                lam *= 10.0
                continue
            step_norm = float(np.linalg.norm(step))
            if step_norm < 1e-12:
                # Langkah sudah di bawah presisi numerik — tidak perlu ulang hingga lam=1e12
                break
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
        if step_norm < 1e-12:
            converged, reason = True, 'step'
            break

    out = _pack_result(control_points, Rs)
    if return_info:
        return out, cost, {'iterations': it, 'converged': converged, 'reason': reason,
                           'cost_initial': cost0, 'cost_final': cost,
                           'lambda': lam, 'cond_J': cond, **_cost_split(phis, q, gyro)}
    return out, cost


def gauss_newton_bspline(control_points, gyro_times, gyro_data,
                         t_knots, dt, max_iter=10, tol=1e-6, smooth_lambda=0.0, return_info=False):
    """Gauss-Newton murni: (JᵀJ)Δθ = −Jᵀr, tanpa damping dan tanpa tes penurunan.

    Δθ dihitung lewat least-squares berbasis SVD pada J (setara persamaan normal,
    tetapi stabil dan memberi solusi norma-minimum bila J singular / rank-deficient).
    cond(J) dilaporkan di info. Untuk operasi normal gunakan LM (lebih robust).
    """
    n, Rs, q, gyro = _fit_setup(control_points, gyro_times, gyro_data, t_knots, dt, smooth_lambda)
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
        return out, cost, {'iterations': it, 'converged': converged, 'reason': reason,
                           'cost_initial': cost0, 'cost_final': cost,
                           'lambda': 0.0, 'cond_J': cond, **_cost_split(phis, q, gyro)}
    return out, cost


def deskew_points_batch(control_points, t_rays, t_knots, dt, pts, t_ref=None):
    """Deskew seluruh titik sekaligus. pts:(N,3) -> (N,3).

    p_world = T(tᵢ)·pᵢ                      bila t_ref=None (kompat. lama: frame world spline)
    p_ref   = T⁻¹(t_ref)·T(tᵢ)·pᵢ           bila t_ref diberikan — semua titik dibawa ke
                                             frame body pada SATU waktu referensi.
    T = pose body di world (rotasi saja). t_ref harus di dalam domain spline.
    """
    n_cp = len(control_points)
    q = _SplineQuery(t_rays, t_knots, dt, n_cp)
    Cs = np.stack(control_points)                       # (n,4,4)
    Om = np.zeros((n_cp, 6))
    for j in range(n_cp - 1):
        Om[j] = se3_log(se3_inv(control_points[j]) @ control_points[j + 1])

    R = Cs[q.idx[:, 0], :3, :3]
    t = Cs[q.idx[:, 0], :3, 3]
    for k in range(1, 4):
        xi = Om[q.idx[:, k - 1]] * q.beta[:, k:k + 1]
        Rk, tk = se3_exp_batch(xi)
        t = t + np.einsum('nij,nj->ni', R, tk)
        R = R @ Rk
    p = np.einsum('nij,nj->ni', R, pts) + t
    if t_ref is not None:
        T_ref = bspline_eval(control_points, t_ref, t_knots, dt)   # ValueError bila di luar domain
        p = (p - T_ref[:3, 3]) @ T_ref[:3, :3]                      # R_refᵀ (p − t_ref)
    return p


def legacy_gradient_descent_ref(control_points, gyro_times, gyro_data,
                                t_knots, dt, max_iter=10, tol=1e-6):
    """[LEGACY — BUKAN Gauss-Newton] Gradient descent beda-hingga dari baseline.

    Dipertahankan HANYA sebagai pembanding: tanpa Jacobian/persamaan normal, langkah
    tetap 0.01, dan `cost` dasar gradien basi dalam satu iterasi (bug: dengan gyro nol
    cost naik dari 0 ke ±75). Jangan dipakai di node. Semula bernama
    gauss_newton_bspline_ref.

    Optimasi (nama lama) untuk estimasi trajektori B-Spline.

    Minimasi fungsi biaya (sesuai proposal Eq. 3.4):
      e(θ) = Σₖ ‖ω_spline(tₖ; θ) - ω̂ₖ‖²

    dimana:
      θ       = parameter (control points dalam ruang Lie)
      ω_spline = kecepatan angular yang diprediksi spline
      ω̂ₖ     = pengukuran giroskop pada tₖ

    Menggunakan Gauss-Newton dengan Jacobian numerik sederhana.
    """
    n_knots = len(control_points)
    n_meas = len(gyro_times)

    prev_cost = float('inf')

    for iteration in range(max_iter):
        # Hitung residual r = ω_spline(tₖ) - ω̂ₖ
        residuals = []
        for k in range(n_meas):
            omega_pred = bspline_angular_velocity(
                control_points, gyro_times[k], t_knots, dt)
            r = omega_pred - gyro_data[k]
            residuals.append(r)

        residuals = np.array(residuals)  # (n_meas, 3)
        cost = np.sum(residuals**2)

        # Cek konvergensi
        if abs(prev_cost - cost) < tol * (1.0 + cost):
            break
        prev_cost = cost

        # Update control points dengan gradient descent sederhana
        # (Jacobian penuh terlalu berat untuk RPi5 — pakai approx grad)
        eps = 1e-4
        step_size = 0.01 / (1.0 + iteration * 0.5)

        for ci in range(1, n_knots - 1):
            # Gradien numerik terhadap komponen rotasi control point ci
            grad = np.zeros(3)
            for ax in range(3):
                # Perturb positif
                delta_p = np.zeros(6)
                delta_p[3 + ax] = eps
                cp_p = [T.copy() for T in control_points]
                cp_p[ci] = control_points[ci] @ se3_exp(delta_p)

                res_p = []
                for k in range(n_meas):
                    omega_pred = bspline_angular_velocity(
                        cp_p, gyro_times[k], t_knots, dt)
                    res_p.append(omega_pred - gyro_data[k])
                cost_p = np.sum(np.array(res_p)**2)

                grad[ax] = (cost_p - cost) / eps

            # Update via gradient descent
            delta_xi = np.zeros(6)
            delta_xi[3:] = -step_size * grad

            if np.linalg.norm(delta_xi[3:]) > 0.1:
                delta_xi[3:] *= 0.1 / np.linalg.norm(delta_xi[3:])

            control_points[ci] = control_points[ci] @ se3_exp(delta_xi)

    return control_points, cost


# ============================================================
# VALIDASI WAKTU SENSOR (P0)
# ============================================================
# Fungsi murni (tanpa ROS) agar bisa diuji unit. Prinsip: bila data tidak
# mencakup waktu yang dibutuhkan, kembalikan ALASAN KEGAGALAN — jangan
# mengunci ke endpoint (np.interp) dan jangan membuat data pengganti.

def stamp_to_sec(stamp):
    """builtin_interfaces/Time -> detik (float64)."""
    return stamp.sec + stamp.nanosec * 1e-9


def scan_ray_times(t_stamp, n_rays, time_increment, scan_time, stamp_is='start',
                   allow_scan_time_fallback=False):
    """Waktu akuisisi tiap ray LaserScan.

    Konvensi ROS: header.stamp = waktu ray pertama (ray ke-0); ray ke-j diambil
    pada stamp + j·time_increment. Beberapa driver menandai akhir scan, maka
    parameter `stamp_is` ('start'|'end') eksplisit, bukan diasumsikan.

    time_increment <= 0 -> scan DITOLAK. Menurut definisi pesan, `scan_time` adalah waktu antar-
    DUA scan, bukan durasi pengambilan ray; memakainya sebagai pengganti hanya bila
    `allow_scan_time_fallback=True` (asumsi eksplisit: scan menyambung tanpa jeda).
    Mengembalikan (array waktu | None, alasan | None).
    """
    if n_rays < 2:
        return None, 'SCAN_TOO_SHORT'
    if time_increment > 0.0 and math.isfinite(time_increment):
        inc = time_increment
    elif allow_scan_time_fallback and scan_time > 0.0 and math.isfinite(scan_time):
        inc = scan_time / (n_rays - 1)
    else:
        return None, 'SCAN_NO_TIMING'
    t_first = t_stamp if stamp_is == 'start' else t_stamp - (n_rays - 1) * inc
    return t_first + np.arange(n_rays) * inc, None


def check_imu_coverage(imu_t, t_first, t_last, max_gap, min_samples):
    """None bila sampel IMU mencakup [t_first, t_last] tanpa celah > max_gap.

    Alasan lain: 'IMU_INSUFFICIENT_SAMPLES', 'IMU_NOT_COVERING_START',
    'IMU_NOT_COVERING_END' (bisa karena data belum tiba), 'IMU_GAP'.
    """
    imu_t = np.asarray(imu_t)
    if imu_t.size < max(min_samples, 2):
        return 'IMU_INSUFFICIENT_SAMPLES'
    if imu_t[0] > t_first:
        return 'IMU_NOT_COVERING_START'
    if imu_t[-1] < t_last:
        return 'IMU_NOT_COVERING_END'
    lo = int(np.searchsorted(imu_t, t_first, side='right')) - 1   # sampel <= t_first
    hi = int(np.searchsorted(imu_t, t_last, side='left'))         # sampel >= t_last
    seg = imu_t[max(lo, 0):hi + 1]
    if seg.size >= 2 and np.max(np.diff(seg)) > max_gap:
        return 'IMU_GAP'
    return None


def check_stepper_coverage(st, t_first, t_last):
    """None bila stempel stepper mencakup [t_first, t_last]."""
    st = np.asarray(st)
    if st.size < 2:
        return 'STEPPER_INSUFFICIENT_SAMPLES'
    if st[0] > t_first:
        return 'STEPPER_NOT_COVERING_START'
    if st[-1] < t_last:
        return 'STEPPER_NOT_COVERING_END'
    return None


def interp_stepper_strict(t_query, st, sa, max_gap, max_jump):
    """Interpolasi linear sudut stepper (rad) pada t_query — KETAT.

    - Sudut di-unwrap (periode 2π) sebelum interpolasi.
    - Menolak: sampel < 2, stempel tidak naik ketat (menurun ATAU duplikat), query di luar [st[0], st[-1]],
      celah waktu antar sampel yang dipakai > max_gap, lompatan sudut antar
      sampel yang dipakai > max_jump (mis. reset per-sweep tanpa unwrap).
    Mengembalikan (sudut | None, alasan | None). Tidak pernah mengunci/membuat data.
    """
    t_query = np.asarray(t_query)
    st = np.asarray(st)
    sa = np.asarray(sa)
    if t_query.size == 0:
        return np.empty(0), None
    if st.size < 2:
        return None, 'STEPPER_INSUFFICIENT_SAMPLES'
    if np.any(np.diff(st) <= 0.0):          # termasuk stempel duplikat (selang nol)
        return None, 'STEPPER_NON_MONOTONIC'
    reason = check_stepper_coverage(st, float(t_query.min()), float(t_query.max()))
    if reason:
        return None, reason
    sa_u = np.unwrap(sa)
    j = np.clip(np.searchsorted(st, t_query, side='right') - 1, 0, st.size - 2)
    dts = st[j + 1] - st[j]
    if np.max(dts) > max_gap:
        return None, 'STEPPER_GAP'
    if np.max(np.abs(sa_u[j + 1] - sa_u[j])) > max_jump:
        return None, 'STEPPER_DISCONTINUITY'
    frac = np.divide(t_query - st[j], dts, out=np.zeros_like(dts), where=dts > 0.0)
    return sa_u[j] + frac * (sa_u[j + 1] - sa_u[j]), None


# ============================================================
# GEOMETRI & FRAME (P2)
# ============================================================
# Rantai frame:  p_lidar --(stepper, sumbu k, sudut a(tᵢ))--> p_base(tᵢ)
#                p_base(tᵢ) --T(tᵢ)--> world (frame orientasi spline)
#                world --T⁻¹(t_ref)--> p_base(t_ref)       (keluaran deskewing)
# T(t) = pose body (base_link) di world, hanya ROTASI (translasi = 0, lihat
# BATAS LINGKUP di docstring modul).

_AXIS_VECTORS = {'x': (1.0, 0.0, 0.0), 'y': (0.0, 1.0, 0.0), 'z': (0.0, 0.0, 1.0)}


def stepper_axis_vector(axis):
    """'x'|'y'|'z' (opsional awalan '-') -> vektor satuan sumbu rotasi stepper."""
    a = str(axis).strip().lower()
    sign = -1.0 if a.startswith('-') else 1.0
    a = a.lstrip('+-')
    if a not in _AXIS_VECTORS:
        raise ValueError(f"stepper_axis harus 'x','y','z' (opsional '-'), dapat '{axis}'")
    return sign * np.array(_AXIS_VECTORS[a])


def rotate_about_axis_batch(points, angles, axis_vec):
    """Rotasi Rodrigues tiap titik dengan sudutnya sendiri terhadap sumbu satuan k.

    p' = p·cosθ + (k×p)·sinθ + k·(k·p)(1−cosθ).   points:(N,3), angles:(N,).
    """
    k = np.asarray(axis_vec, dtype=np.float64)
    c = np.cos(angles)[:, None]
    s = np.sin(angles)[:, None]
    return (points * c + np.cross(k, points) * s
            + k * ((points @ k)[:, None] * (1.0 - c)))


def stepper_transform_points(x_local, y_local, angles, axis_vec, offset=(0.0, 0.0, 0.0)):
    """Titik LiDAR 2D (x, y, 0) -> frame base lewat rotasi stepper.

    p_base = R_k(a) · (p_lidar + offset), offset = posisi pusat LiDAR relatif
    sumbu putar (frame LiDAR sebelum diputar). Untuk sumbu 'x' dan offset 0 hasilnya
    (x, y·cos a, y·sin a) — sama dengan rumus lama yang di-hardcode.
    """
    p = np.column_stack([x_local, y_local, np.zeros_like(x_local)]) + np.asarray(offset)
    return rotate_about_axis_batch(p, angles, axis_vec)


def rpy_to_matrix(roll, pitch, yaw):
    """R = Rz(yaw)·Ry(pitch)·Rx(roll) (REP-103), sudut dalam radian."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


# ============================================================
# VALIDASI TAMBAHAN & KALIBRASI (menindaklanjuti audit eksternal)
# ============================================================

def validate_scan_metadata(msg):
    """None bila metadata geometri LaserScan masuk akal; selain itu kode alasan."""
    n = len(msg.ranges)
    if n < 2:
        return 'SCAN_TOO_SHORT'
    inc, amin = msg.angle_increment, msg.angle_min
    if not (math.isfinite(inc) and math.isfinite(amin)) or inc == 0.0:
        return 'SCAN_BAD_ANGLE'
    if abs(inc) * n > 2.0 * math.pi * 1.01:         # cakupan sudut tak mungkin > 360°
        return 'SCAN_BAD_ANGLE'
    rmin, rmax = msg.range_min, msg.range_max
    if not (math.isfinite(rmin) and math.isfinite(rmax)) or rmin < 0.0 or rmax <= rmin:
        return 'SCAN_BAD_RANGE'
    if not math.isfinite(msg.time_increment):
        return 'SCAN_NO_TIMING'
    return None


def stamp_from_sec(template, t):
    """Buat stempel (sec, nanosec) bertipe sama dengan `template` dari detik float."""
    st = type(template)()
    sec = int(math.floor(t))
    ns = int(round((t - sec) * 1e9))
    if ns >= 1_000_000_000:
        sec += 1
        ns -= 1_000_000_000
    st.sec, st.nanosec = sec, ns
    return st


def classify_opt(info):
    """Kualitas hasil optimasi: converged | minimum_numerical | max_iter | invalid."""
    r = info.get('reason')
    if r in ('gradient', 'cost_change', 'step'):
        return 'converged'
    if r == 'no_descent':
        return 'minimum_numerical'
    if r == 'max_iter':
        return 'max_iter'
    return 'invalid'


def estimate_gyro_bias(samples, max_std=0.02, max_abs=0.1, min_samples=10):
    """Bias gyro dari segmen DIAM: rata-rata sampel (frame IMU, rad/s).

    Ditolak (ok=False) bila alat tampak bergerak: std > max_std per sumbu, |bias| > max_abs
    (rotasi konstan lambat tidak boleh dikira bias), atau sampel terlalu sedikit.
    """
    a = np.asarray(samples, dtype=np.float64)
    out = {'n': int(len(a)), 'bias': np.zeros(3), 'std': np.full(3, np.nan), 'ok': False,
           'reason': 'TOO_FEW_SAMPLES'}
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


def matrix_to_rpy(R):
    """Kebalikan rpy_to_matrix (R = Rz(yaw)·Ry(pitch)·Rx(roll)); mengembalikan radian."""
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    if abs(math.cos(pitch)) < 1e-8:
        return 0.0, pitch, math.atan2(-R[0, 1], R[1, 1])
    return math.atan2(R[2, 1], R[2, 2]), pitch, math.atan2(R[1, 0], R[0, 0])


def estimate_imu_extrinsic(gyro_segments, base_axes, bias=None):
    """Estimasi rotasi IMU->base_link dari putaran terkendali.

    Tiap segmen: alat diputar murni (arah positif) terhadap sumbu base yang DIKETAHUI
    (mis. yaw di sekitar +z, pitch di sekitar +y). Arah rata-rata gyro (frame IMU, bias
    dikurangi) harus dipetakan R ke sumbu itu:  R d_i ≈ a_i. Dipecahkan dengan Kabsch (SVD);
    butuh ≥ 2 sumbu yang tidak sejajar. Mengembalikan dict R, rpy_deg, residu sudut per segmen.
    """
    b = np.zeros(3) if bias is None else np.asarray(bias, dtype=np.float64)
    D, A, rates = [], [], []
    for seg, ax in zip(gyro_segments, base_axes):
        g = np.asarray(seg, dtype=np.float64).mean(axis=0) - b
        nrm = np.linalg.norm(g)
        if nrm < 1e-6:
            raise ValueError('segmen putaran tanpa rotasi terukur')
        D.append(g / nrm); rates.append(float(nrm))
        a = np.asarray(ax, dtype=np.float64); A.append(a / np.linalg.norm(a))
    D, A = np.array(D), np.array(A)
    if len(D) < 2 or max(np.linalg.norm(np.cross(A[i], A[j]))
                         for i in range(len(A)) for j in range(i + 1, len(A))) < 0.3:
        raise ValueError('butuh minimal 2 sumbu putar yang tidak sejajar')
    U, _, Vt = np.linalg.svd(D.T @ A)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    resid = [math.degrees(math.acos(max(-1.0, min(1.0, float((R @ D[i]) @ A[i])))))
             for i in range(len(D))]
    r, pi, y = matrix_to_rpy(R)
    return {'R': R, 'rpy_deg': [math.degrees(r), math.degrees(pi), math.degrees(y)],
            'residual_deg': resid, 'rates': rates}


_PARAM_RULES = [
    ('dt_knot', lambda v: v > 0, '> 0'),
    ('max_iter_gn', lambda v: v >= 1, '>= 1'),
    ('tol_gn', lambda v: v > 0, '> 0'),
    ('imu_buffer_sec', lambda v: v > 0, '> 0'),
    ('lm_lambda_init', lambda v: v > 0, '> 0 (λ=0 membuat loop damping tak berujung)'),
    ('smooth_lambda', lambda v: v >= 0, '>= 0'),
    ('pending_max', lambda v: v >= 1, '>= 1'),
    ('perf_window', lambda v: v >= 1, '>= 1'),
    ('perf_report_every', lambda v: v >= 0, '>= 0'),
    ('max_imu_gap_s', lambda v: v > 0, '> 0'),
    ('min_imu_samples', lambda v: v >= 2, '>= 2'),
    ('max_stepper_gap_s', lambda v: v > 0, '> 0'),
    ('max_stepper_jump_rad', lambda v: v > 0, '> 0'),
    ('wait_timeout_s', lambda v: v >= 0, '>= 0'),
    ('max_scan_age_s', lambda v: v > 0, '> 0'),
    ('latency_budget_ms', lambda v: v > 0, '> 0'),
    ('val_fraction', lambda v: 0.0 <= v < 1.0, 'dalam [0, 1)'),
    ('val_block', lambda v: v >= 1, '>= 1'),
    ('val_gap_ratio', lambda v: v > 0, '> 0'),
    ('min_data_ratio', lambda v: v > 0, '> 0'),
    ('max_cond_J', lambda v: v > 0, '> 0'),
    ('gyro_bias_calib_s', lambda v: v >= 0, '>= 0'),
    ('gyro_bias_max_std', lambda v: v > 0, '> 0'),
    ('gyro_bias_max_abs', lambda v: v > 0, '> 0'),
    ('min_valid_rate', lambda v: 0.0 <= v <= 1.0, 'dalam [0, 1]'),
]


def validate_node_params(p):
    """Daftar pesan galat untuk parameter di luar rentang (kosong = valid). p: dict nama->nilai."""
    errs = []
    for key, ok, msg in _PARAM_RULES:
        if key not in p:
            continue
        v = p[key]
        try:
            good = math.isfinite(v) and ok(v)
        except TypeError:
            good = False
        if not good:
            errs.append(f'{key}={v!r} harus {msg}')
    return errs


# ============================================================
# PERFORMA REAL-TIME (P6)
# ============================================================
# Pemisahan istilah (semua dalam ms):
#   transport_ms = t_terima − t_ray_terakhir   (driver + DDS + antrean executor sebelum callback)
#   queue_ms     = t_mulai_proses − t_terima   (menunggu data IMU/stepper + antrean internal)
#   proc_ms      = waktu komputasi node (jam monotonic)
#   opt_ms       = bagian proc_ms yang dipakai optimizer (train + final)
#   e2e_ms       = t_publish − t_ray_terakhir  (latensi akuisisi -> publish; ≈ transport+queue+proc)
#   e2e_start_ms = t_publish − t_ray_pertama   (termasuk durasi scan itu sendiri)

def latency_stats(values):
    """n, mean, median, p95, p99, max (NaN bila kosong)."""
    a = np.asarray(list(values), dtype=np.float64)
    a = a[np.isfinite(a)]
    if a.size == 0:
        nan = float('nan')
        return {'n': 0, 'mean': nan, 'median': nan, 'p95': nan, 'p99': nan, 'max': nan}
    return {'n': int(a.size), 'mean': float(a.mean()), 'median': float(np.median(a)),
            'p95': float(np.percentile(a, 95)), 'p99': float(np.percentile(a, 99)),
            'max': float(a.max())}


def rate_stats(stamps):
    """Laju efektif, celah terbesar, dan periode median dari deret stempel (detik)."""
    t = np.asarray(list(stamps), dtype=np.float64)
    nan = float('nan')
    if t.size < 2:
        return {'n': int(t.size), 'rate_hz': nan, 'max_gap_ms': nan, 'median_period_ms': nan}
    d = np.diff(t)
    span = t[-1] - t[0]
    return {'n': int(t.size), 'rate_hz': float((t.size - 1) / span) if span > 0 else nan,
            'max_gap_ms': float(d.max() * 1e3), 'median_period_ms': float(np.median(d) * 1e3)}


def realtime_verdict(proc_p99_ms, e2e_p99_ms, period_ms, budget_ms, n_dropped, n_missed,
                     n_done=0, n_ok=0, min_valid_rate=0.9):
    """Keputusan real-time EKSPLISIT dengan DUA indikator terpisah.

    computational_ok : tidak ada scan terbuang/terlewat, proc p99 < periode scan, e2e p99 ≤ anggaran.
    deskew_valid_ok  : fraksi scan yang benar-benar menghasilkan deskewed VALID (state OK) ≥ min_valid_rate.
                       (hanya dievaluasi bila n_done > 0)
    ok               : keduanya. Node yang cepat tetapi hampir semua scan gagal TIDAK real-time.
    """
    nan = float('nan')
    if not (np.isfinite(proc_p99_ms) and np.isfinite(e2e_p99_ms)):
        return {'ok': False, 'computational_ok': False, 'deskew_valid_ok': False,
                'valid_rate': nan, 'reasons': ['NO_DATA']}
    comp = []
    if n_dropped > 0:
        comp.append('SCANS_DROPPED')
    if n_missed > 0:
        comp.append('SCANS_MISSED')
    if proc_p99_ms >= period_ms:
        comp.append('COMPUTE_EXCEEDS_PERIOD')
    if e2e_p99_ms > budget_ms:
        comp.append('E2E_EXCEEDS_BUDGET')
    valid_rate = (n_ok / n_done) if n_done > 0 else nan
    valid_ok = True if n_done <= 0 else bool(valid_rate >= min_valid_rate)
    reasons = list(comp) + ([] if valid_ok else ['DESKEW_VALID_RATE_LOW'])
    return {'ok': not reasons, 'computational_ok': not comp, 'deskew_valid_ok': valid_ok,
            'valid_rate': valid_rate, 'reasons': reasons}


def _rss_mb():
    try:
        with open('/proc/self/statm') as f:
            pages = int(f.read().split()[1])
        import os
        return pages * os.sysconf('SC_PAGE_SIZE') / 1e6
    except Exception:
        pass
    try:
        import psutil
        return psutil.Process().memory_info().rss / 1e6
    except Exception:
        return float('nan')


class ProcessMonitor:
    """CPU (% satu core; seluruh thread proses) sejak pemanggilan sebelumnya + RSS (MB)."""

    def __init__(self):
        self._t = time.perf_counter()
        self._c = time.process_time()

    def sample(self):
        now, c = time.perf_counter(), time.process_time()
        cpu = 100.0 * (c - self._c) / max(now - self._t, 1e-9)
        self._t, self._c = now, c
        return {'cpu_pct': cpu, 'rss_mb': _rss_mb()}


# ============================================================
# NODE ROS 2
# ============================================================

class BSplineDeskewNode(Node):
    """Node deskewing berbasis cumulative B-Spline rotasional (SO(3)).

    Subscribe:
      /scan           (sensor_msgs/LaserScan)
      /imu/data_raw   (sensor_msgs/Imu)
      /stepper/angle  (std_msgs/Float32)

    Publish:
      /point_cloud_deskewed  (sensor_msgs/PointCloud2)
      /point_cloud_raw       (sensor_msgs/PointCloud2) — tanpa deskewing, baseline
    """

    def __init__(self):
        super().__init__('bspline_deskew_node')

        # Parameter node
        self.declare_parameter('imu_topic', '/imu/data_raw')
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('dt_knot', 0.06)       # interval knot (detik), 60ms = 2 segmen konsisten untuk scan 10 Hz (hingga 120ms)
        self.declare_parameter('max_iter_gn', 10)      # iterasi Gauss-Newton
        self.declare_parameter('tol_gn', 1e-6)         # toleransi konvergensi
        self.declare_parameter('imu_buffer_sec', 1.0)  # panjang buffer IMU (detik)
        self.declare_parameter('stepper_axis', 'y')    # sumbu rotasi stepper
        self.declare_parameter('invert_rotation', True)
        self.declare_parameter('tilt_offset_deg', 0.0)
        self.declare_parameter('publish_raw', True)    # publish baseline tanpa deskewing
        # --- P0: validasi waktu sensor ---
        self.declare_parameter('scan_stamp_is', 'start')       # 'start'|'end' — VERIFIKASI di hardware
        self.declare_parameter('max_imu_gap_s', 0.05)          # celah maks antar sampel IMU
        self.declare_parameter('min_imu_samples', 5)
        self.declare_parameter('max_stepper_gap_s', 0.25)      # celah maks antar sampel stepper
        self.declare_parameter('max_stepper_jump_rad', 0.2)    # lompatan sudut maks antar sampel
        self.declare_parameter('stepper_angle_unit', 'rad')    # 'rad'|'deg'
        self.declare_parameter('wait_timeout_s', 0.25)         # tunggu data sampai akhir scan
        self.declare_parameter('pending_max', 5)
        # --- P2: geometri/frame ---
        self.declare_parameter('deskew_reference', 'start')       # 'start'|'mid'|'end'
        self.declare_parameter('lidar_offset_xyz', [0.0, 0.0, 0.0])    # m, pusat LiDAR vs sumbu putar
        self.declare_parameter('imu_to_base_rpy_deg', [0.0, 0.0, 0.0]) # extrinsic IMU -> base_link
        self.declare_parameter('gyro_unit', 'rad')                # 'rad'|'deg' (per detik)
        # --- P3: optimasi ---
        self.declare_parameter('optimizer', 'lm')                 # 'lm' (Levenberg-Marquardt) | 'gn'
        self.declare_parameter('lm_lambda_init', 1e-3)
        # --- P4: validasi & regularisasi ---
        self.declare_parameter('smooth_lambda', 0.0)       # λ pada λ∫‖α‖²dt ; 0 = tanpa regularisasi
        self.declare_parameter('val_fraction', 0.0)        # 0 = off di mode real-time (set >0 saat evaluasi offline agar tidak 2x solve)
        self.declare_parameter('val_block', 3)             # panjang blok kontigu validasi
        self.declare_parameter('val_gap_ratio', 2.0)       # val_rms/train_rms di atas ini -> val_gap=True
        self.declare_parameter('min_data_ratio', 2.5)      # (3M persamaan)/(DOF) minimum (aman untuk IMU 100Hz + jitter periode LiDAR)
        # --- P6: real-time ---
        self.declare_parameter('use_worker', True)         # optimasi di thread terpisah dari callback
        self.declare_parameter('latency_budget_ms', 100.0) # anggaran akuisisi->publish (p99)
        self.declare_parameter('max_scan_age_s', 0.3)      # scan lebih tua dari ini dibuang (basi)
        self.declare_parameter('perf_window', 500)         # jumlah scan terakhir untuk statistik
        self.declare_parameter('perf_report_every', 20)    # laporan /bspline/perf tiap N scan
        # --- tindak lanjut audit eksternal ---
        self.declare_parameter('allow_scan_time_fallback', False)  # pakai scan_time bila time_increment tak ada
        self.declare_parameter('stepper_stamped_topic', '')        # sensor_msgs/JointState bertimestamp (opsional)
        self.declare_parameter('init_policy', 'hold')              # 'hold' (ekstrapolasi dilaporkan) | 'wait' (tunggu data)
        self.declare_parameter('gyro_bias_xyz', [0.0, 0.0, 0.0])   # rad/s, frame IMU
        self.declare_parameter('gyro_bias_calib_s', 0.0)           # >0: kalibrasi bias saat diam di awal
        self.declare_parameter('gyro_bias_max_std', 0.02)
        self.declare_parameter('gyro_bias_max_abs', 0.1)
        self.declare_parameter('raw_frame_id', '')                 # kosong = sama dengan frame_id
        self.declare_parameter('max_cond_J', 1e8)                  # tolak solusi bila cond(J) lebih besar
        self.declare_parameter('require_convergence', False)       # tolak bila optimizer tidak konvergen
        self.declare_parameter('min_valid_rate', 0.9)              # ambang fraksi scan deskew valid (vonis RT)

        self.frame_id      = str(self.get_parameter('frame_id').value)
        self.dt_knot       = float(self.get_parameter('dt_knot').value)
        self.max_iter_gn   = int(self.get_parameter('max_iter_gn').value)
        self.tol_gn        = float(self.get_parameter('tol_gn').value)
        self.buf_sec       = float(self.get_parameter('imu_buffer_sec').value)
        self.stepper_axis  = str(self.get_parameter('stepper_axis').value)
        self.rot_sign      = -1.0 if self.get_parameter('invert_rotation').value else 1.0
        self.tilt_offset   = math.radians(float(self.get_parameter('tilt_offset_deg').value))
        self.publish_raw   = bool(self.get_parameter('publish_raw').value)
        self.scan_stamp_is = str(self.get_parameter('scan_stamp_is').value)
        if self.scan_stamp_is not in ('start', 'end'):
            raise ValueError("scan_stamp_is harus 'start' atau 'end'")
        self.max_imu_gap       = float(self.get_parameter('max_imu_gap_s').value)
        self.min_imu_samples   = int(self.get_parameter('min_imu_samples').value)
        self.max_stepper_gap   = float(self.get_parameter('max_stepper_gap_s').value)
        self.max_stepper_jump  = float(self.get_parameter('max_stepper_jump_rad').value)
        self.stepper_angle_unit = str(self.get_parameter('stepper_angle_unit').value)
        if self.stepper_angle_unit not in ('rad', 'deg'):
            raise ValueError("stepper_angle_unit harus 'rad' atau 'deg'")
        self.wait_timeout      = float(self.get_parameter('wait_timeout_s').value)
        self.stepper_axis_vec  = stepper_axis_vector(self.stepper_axis)
        self.deskew_reference  = str(self.get_parameter('deskew_reference').value)
        if self.deskew_reference not in ('start', 'mid', 'end'):
            raise ValueError("deskew_reference harus 'start', 'mid' atau 'end'")
        self.lidar_offset = np.asarray(
            self.get_parameter('lidar_offset_xyz').value, dtype=np.float64)
        rpy = [math.radians(float(v)) for v in self.get_parameter('imu_to_base_rpy_deg').value]
        self.R_imu_to_base = rpy_to_matrix(*rpy)
        gyro_unit = str(self.get_parameter('gyro_unit').value)
        if gyro_unit not in ('rad', 'deg'):
            raise ValueError("gyro_unit harus 'rad' atau 'deg'")
        self.gyro_scale = math.radians(1.0) if gyro_unit == 'deg' else 1.0
        self.optimizer = str(self.get_parameter('optimizer').value)
        if self.optimizer not in ('lm', 'gn'):
            raise ValueError("optimizer harus 'lm' atau 'gn'")
        self.lm_lambda_init = float(self.get_parameter('lm_lambda_init').value)
        self.smooth_lambda = float(self.get_parameter('smooth_lambda').value)
        self.val_fraction = float(self.get_parameter('val_fraction').value)
        self.val_block = int(self.get_parameter('val_block').value)
        self.val_gap_ratio = float(self.get_parameter('val_gap_ratio').value)
        self.min_data_ratio = float(self.get_parameter('min_data_ratio').value)
        self.use_worker = bool(self.get_parameter('use_worker').value)
        self.latency_budget_ms = float(self.get_parameter('latency_budget_ms').value)
        self.max_scan_age = float(self.get_parameter('max_scan_age_s').value)
        self.perf_window = int(self.get_parameter('perf_window').value)
        self.perf_report_every = int(self.get_parameter('perf_report_every').value)
        self.allow_scan_time_fallback = bool(self.get_parameter('allow_scan_time_fallback').value)
        self.stepper_stamped_topic = str(self.get_parameter('stepper_stamped_topic').value)
        self.stepper_time_source = 'acquisition' if self.stepper_stamped_topic else 'receive'
        self.init_policy = str(self.get_parameter('init_policy').value)
        if self.init_policy not in ('hold', 'wait'):
            raise ValueError("init_policy harus 'hold' atau 'wait'")
        self.gyro_bias = np.asarray(self.get_parameter('gyro_bias_xyz').value, dtype=np.float64)
        self.gyro_bias_calib_s = float(self.get_parameter('gyro_bias_calib_s').value)
        self.gyro_bias_max_std = float(self.get_parameter('gyro_bias_max_std').value)
        self.gyro_bias_max_abs = float(self.get_parameter('gyro_bias_max_abs').value)
        self.raw_frame_id = str(self.get_parameter('raw_frame_id').value) or self.frame_id
        self.max_cond_J = float(self.get_parameter('max_cond_J').value)
        self.require_convergence = bool(self.get_parameter('require_convergence').value)
        self.min_valid_rate = float(self.get_parameter('min_valid_rate').value)
        _errs = validate_node_params({
            'dt_knot': self.dt_knot, 'max_iter_gn': self.max_iter_gn, 'tol_gn': self.tol_gn,
            'imu_buffer_sec': self.buf_sec, 'lm_lambda_init': self.lm_lambda_init,
            'smooth_lambda': self.smooth_lambda,
            'pending_max': int(self.get_parameter('pending_max').value),
            'perf_window': self.perf_window, 'perf_report_every': self.perf_report_every,
            'max_imu_gap_s': self.max_imu_gap, 'min_imu_samples': self.min_imu_samples,
            'max_stepper_gap_s': self.max_stepper_gap, 'max_stepper_jump_rad': self.max_stepper_jump,
            'wait_timeout_s': self.wait_timeout, 'max_scan_age_s': self.max_scan_age,
            'latency_budget_ms': self.latency_budget_ms, 'val_fraction': self.val_fraction,
            'val_block': self.val_block, 'val_gap_ratio': self.val_gap_ratio,
            'min_data_ratio': self.min_data_ratio, 'max_cond_J': self.max_cond_J,
            'gyro_bias_calib_s': self.gyro_bias_calib_s, 'gyro_bias_max_std': self.gyro_bias_max_std,
            'gyro_bias_max_abs': self.gyro_bias_max_abs, 'min_valid_rate': self.min_valid_rate})
        if _errs:
            raise ValueError('Parameter tidak valid: ' + '; '.join(_errs))

        imu_topic = str(self.get_parameter('imu_topic').value)

        # Buffer IMU: [(timestamp, omega_x, omega_y, omega_z), ...]
        self.imu_buffer = deque()  # (t, np.array([wx, wy, wz]))

        # Buffer stepper angle
        self.stepper_times  = deque(maxlen=200)
        self.stepper_angles = deque(maxlen=200)

        # Antrean scan menunggu cakupan data + penghitung diagnostik
        self.pending = deque(maxlen=int(self.get_parameter('pending_max').value))
        self.n_pending_dropped = 0
        self.n_imu_nostamp = 0
        self.n_imu_nonmono = 0
        self.n_invalid = 0
        self.n_ok = 0
        self.last_imu_lag = float('nan')
        self._init_runtime_state()

        # Subscriber
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Imu, imu_topic, self.imu_callback, 50)
        if self.stepper_stamped_topic:      # stempel akuisisi sungguhan (menggantikan Float32)
            self.create_subscription(JointState, self.stepper_stamped_topic,
                                     self.stepper_stamped_callback, 50)
        else:
            self.create_subscription(Float32, '/stepper/angle', self.stepper_callback, 50)

        # Publisher
        self.pub_deskewed = self.create_publisher(
            PointCloud2, '/point_cloud_deskewed', 10)
        if self.publish_raw:
            self.pub_raw = self.create_publisher(
                PointCloud2, '/point_cloud_raw', 10)
        else:
            self.pub_raw = None

        self.pub_status = self.create_publisher(String, '/bspline/status', 10)
        self.pub_perf = self.create_publisher(String, '/bspline/perf', 10)
        if not self.use_worker:
            self.create_timer(0.02, self._expire_pending)

        self.get_logger().info(
            f'BSplineDeskewNode dimulai. '
            f'dt_knot={self.dt_knot*1000:.0f}ms, '
            f'max_iter={self.max_iter_gn}, '
            f'stepper_axis={self.stepper_axis}, use_worker={self.use_worker}'
        )
        if self.use_worker:
            self._start_worker()

    def _init_runtime_state(self):
        """Keadaan runtime P6 (lock, metrik, penghitung). Dipanggil juga oleh tes."""
        w = int(self.perf_window)
        self._lock = threading.RLock()
        self._cv = threading.Condition(self._lock)
        self._stop = threading.Event()
        self._worker = None
        self.perf = {k: deque(maxlen=w) for k in
                     ('proc_ms', 'queue_ms', 'opt_ms', 'e2e_ms', 'e2e_start_ms',
                      'e2e_raw_ms', 'pub_ms', 'transport_ms', 'imu_lag_ms')}
        self.latency_log = deque(maxlen=w)       # proc_ms scan OK (kompatibilitas)
        self.scan_stamps = deque(maxlen=100)
        self.n_scans_rx = 0
        self.n_done = 0
        self.n_stale = 0
        self.n_missed_gap = 0
        self._opt_acc = 0.0
        self.monitor = ProcessMonitor()
        self._t_raw_pub = None
        self._t_des_pub = None
        self._pub_ms = float('nan')
        self.n_stepper_nonmono = 0
        self.n_stepper_nostamp = 0
        self.reason_counts = Counter()
        self._bias_samples = []
        self._bias_t0 = None
        self.bias_info = None
        self.bias_state = 'collecting' if getattr(self, 'gyro_bias_calib_s', 0.0) > 0.0 else 'off'

    def _start_worker(self):
        self._worker = threading.Thread(target=self._worker_loop, name='bspline_worker',
                                        daemon=True)
        self._worker.start()

    def shutdown_worker(self):
        self._stop.set()
        with self._cv:
            self._cv.notify_all()
        if self._worker is not None:
            self._worker.join(timeout=2.0)

    def _worker_loop(self):
        """Thread pemroses: callback sensor hanya mengisi buffer, komputasi berat di sini."""
        while not self._stop.is_set():
            with self._cv:
                self._cv.wait(timeout=0.02)
            try:
                self._drain_pending()
            except Exception as e:      # jangan biarkan thread mati diam-diam
                self.get_logger().error(f'Worker: {type(e).__name__}: {e}',
                                        throttle_duration_sec=2.0)

    def _wake(self):
        """Mode worker: bangunkan thread pemroses. Mode sinkron (tes): proses di tempat."""
        if self.use_worker:
            with self._cv:
                self._cv.notify()
        else:
            self._drain_pending()

    # ----------------------------------------------------------
    # Callback sensor — P0: basis waktu AKUISISI (header.stamp), bukan
    # waktu callback diterima. Semua waktu dalam ROS time (detik, float64).
    # ----------------------------------------------------------

    def _now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def imu_callback(self, msg):
        t = stamp_to_sec(msg.header.stamp)
        if t <= 0.0:
            # Driver tidak mengisi stempel: JANGAN diganti waktu terima.
            self.n_imu_nostamp += 1
            return
        now = self._now_sec()
        # Buffer menyimpan gyro dalam FRAME IMU (rad/s). Bias dan extrinsic diterapkan saat
        # dibaca (`_gyro_to_base`), sehingga kalibrasi bias tidak mencemari sampel awal.
        omega = self.gyro_scale * np.array([
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z,
        ])
        with self._lock:
            buf = self.imu_buffer
            if buf and t <= buf[-1][0]:
                self.n_imu_nonmono += 1
                return
            self.last_imu_lag = now - t
            self.perf['imu_lag_ms'].append((now - t) * 1e3)
            buf.append((t, omega))
            self._bias_update(t, omega)
            # Buang data lama (> buf_sec) — O(1) per sampel
            cutoff = t - self.buf_sec
            while buf and buf[0][0] < cutoff:
                buf.popleft()
        self._wake()   # sampel baru bisa melengkapi cakupan scan yang menunggu

    def _gyro_to_base(self, arr):
        """Gyro (frame IMU, rad/s) -> base_link: (ω − bias) diputar extrinsic. arr: (3,) atau (M,3)."""
        a = np.atleast_2d(np.asarray(arr, dtype=np.float64))
        return (a - self.gyro_bias) @ self.R_imu_to_base.T

    def _bias_update(self, t, omega):
        """Kalibrasi bias awal (opsional): kumpulkan gyro `gyro_bias_calib_s` detik saat DIAM."""
        if self.bias_state != 'collecting':
            return
        if self._bias_t0 is None:
            self._bias_t0 = t
        self._bias_samples.append(omega)
        if t - self._bias_t0 >= self.gyro_bias_calib_s:
            est = estimate_gyro_bias(np.array(self._bias_samples), self.gyro_bias_max_std,
                                     self.gyro_bias_max_abs)
            self.bias_info = est
            self._bias_samples = []
            if est['ok']:
                self.gyro_bias = est['bias']
                self.bias_state = 'done'
                self.get_logger().info(
                    f'Bias gyro terkalibrasi (n={est["n"]}): {np.round(est["bias"], 5).tolist()} rad/s, '
                    f'std={np.round(est["std"], 5).tolist()}')
            else:
                self.bias_state = 'failed'
                self.get_logger().error(
                    f'Kalibrasi bias gyro GAGAL ({est["reason"]}): alat harus DIAM selama '
                    f'{self.gyro_bias_calib_s:g} s di awal. Deskew diblokir.')

    def stepper_stamped_callback(self, msg):
        """Sudut stepper dengan stempel AKUISISI (sensor_msgs/JointState: position[0], rad atau deg)."""
        t = stamp_to_sec(msg.header.stamp)
        if t <= 0.0:
            self.n_stepper_nostamp += 1
            return
        if not msg.position:
            return
        a = float(msg.position[0])
        if not math.isfinite(a):
            return
        if self.stepper_angle_unit == 'deg':
            a = math.radians(a)
        with self._lock:
            if self.stepper_times and t <= self.stepper_times[-1]:
                self.n_stepper_nonmono += 1
                return
            self.stepper_times.append(t)
            self.stepper_angles.append(a)
        self._wake()

    def stepper_callback(self, msg):
        # KETERBATASAN: std_msgs/Float32 tidak punya stempel akuisisi, jadi
        # satu-satunya waktu yang tersedia adalah waktu terima (ROS time).
        # Galatnya = latensi publish->callback; dilaporkan di status.
        a = float(msg.data)
        if not math.isfinite(a):
            return
        if self.stepper_angle_unit == 'deg':
            a = math.radians(a)
        now = self._now_sec()
        with self._lock:
            if self.stepper_times and now <= self.stepper_times[-1]:
                self.n_stepper_nonmono += 1      # duplikat/mundur: selang waktu nol tak terdefinisi
                return
            self.stepper_times.append(now)
            self.stepper_angles.append(a)
        self._wake()

    def scan_callback(self, msg):
        # Scan tidak langsung diproses: tunggu sampai IMU/stepper mencakup
        # seluruh rentang waktu scan (data masa depan belum tentu sudah tiba).
        now = self._now_sec()
        stamp = stamp_to_sec(msg.header.stamp)
        with self._lock:
            self.n_scans_rx += 1
            self._track_scan_stamp(stamp)
            if len(self.pending) == self.pending.maxlen:
                self.n_pending_dropped += 1      # deque membuang scan tertua
            self.pending.append((msg, now))
        self._wake()

    def _track_scan_stamp(self, stamp):
        """Deteksi scan terlewat dari celah stempel (> 1.5× periode median)."""
        if stamp <= 0.0:
            return
        if len(self.scan_stamps) >= 5:
            recent = list(self.scan_stamps)[-20:]
            period = float(np.median(np.diff(recent)))
            gap = stamp - self.scan_stamps[-1]
            if period > 0.0 and gap > 1.5 * period:
                self.n_missed_gap += max(int(round(gap / period)) - 1, 0)
        self.scan_stamps.append(stamp)

    # ----------------------------------------------------------
    # Antrean scan + validasi cakupan waktu
    # ----------------------------------------------------------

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
                    continue                      # kepala antrean berubah (terbuang) -> ulang
                self.pending.popleft()
            # Scan basi (backlog): jangan proses data lama — buang & catat.
            t_all = ctx['t_all']
            if (t_all is not None and ctx['scan_reason'] is None
                    and self._now_sec() - float(t_all[-1]) > self.max_scan_age):
                ctx['scan_reason'] = 'STALE_SCAN'
                self.n_stale += 1
            self._process_scan(msg, t_rx, ctx)

    def _check_scan(self, msg):
        """Hitung waktu per-ray dan validasi cakupan IMU/stepper (tanpa memproses)."""
        ctx = {'wait': False, 'scan_reason': None, 'imu_reason': None,
               'st_reason': None, 't_all': None}
        n = len(msg.ranges)
        t_stamp = stamp_to_sec(msg.header.stamp)
        if t_stamp <= 0.0:
            ctx['scan_reason'] = 'SCAN_NO_STAMP'
            return ctx
        bad = validate_scan_metadata(msg)
        if bad:
            ctx['scan_reason'] = bad
            return ctx
        t_all, reason = scan_ray_times(t_stamp, n, msg.time_increment, msg.scan_time,
                                       self.scan_stamp_is, self.allow_scan_time_fallback)
        if reason:
            ctx['scan_reason'] = reason
            return ctx
        ctx['t_all'] = t_all
        t_first, t_last = float(t_all[0]), float(t_all[-1])

        with self._lock:     # snapshot konsisten; komputasi di luar lock
            imu_snapshot = list(self.imu_buffer)
            st = np.fromiter(self.stepper_times, dtype=np.float64,
                             count=len(self.stepper_times))
            sa = np.fromiter(self.stepper_angles, dtype=np.float64,
                             count=len(self.stepper_angles))
        imu_t = np.fromiter((ts for ts, _ in imu_snapshot), dtype=np.float64,
                            count=len(imu_snapshot))
        ctx['st_t'] = st
        ctx['st_a'] = sa
        ctx['imu_t'] = imu_t
        ctx['imu_snapshot'] = imu_snapshot
        need_lo, need_hi = t_first, t_last
        if self.init_policy == 'wait':
            # Kebijakan 'wait': tuntut data gyro nyata sampai titik tengah knot terakhir (dan sejak
            # titik tengah knot pertama) — tanpa ekstrapolasi, dengan latensi tambahan.
            K = build_knots(t_first, t_last, self.dt_knot)
            mids = 0.5 * (K[:-1] + K[1:])
            need_lo, need_hi = min(t_first, float(mids.min())), max(t_last, float(mids.max()))
        ctx['imu_reason'] = check_imu_coverage(
            imu_t, need_lo, need_hi, self.max_imu_gap, self.min_imu_samples)

        ctx['st_reason'] = check_stepper_coverage(st, t_first, t_last)

        # Hanya kegagalan "belum ada data sampai akhir scan" yang ditunggu,
        # dengan batas waktu; kegagalan lain final.
        waitable = {'IMU_NOT_COVERING_END', 'STEPPER_NOT_COVERING_END'}
        wants_wait = (ctx['imu_reason'] in waitable) or (ctx['st_reason'] in waitable)
        # Tunggu dibatasi dua hal: batas tunggu setelah data terakhir yang dibutuhkan, DAN 90% umur
        # maksimum scan — supaya timeout (alasan jelas: data kurang) terjadi sebelum dibuang sebagai basi.
        now = self._now_sec()
        if wants_wait and (now - need_hi) < self.wait_timeout and (now - t_last) < 0.9 * self.max_scan_age:
            ctx['wait'] = True
        return ctx

    def _publish_status(self, state, reasons, extra=''):
        if state != 'OK':
            with self._lock:
                for r in reasons:
                    self.reason_counts[r] += 1
        msg = String()
        msg.data = (f'state={state} reasons={",".join(reasons) if reasons else "-"} '
                    f'stepper_time_source={self.stepper_time_source} scan_stamp_is={self.scan_stamp_is} '
                    f'init_policy={self.init_policy} bias_state={self.bias_state} '
                    f'imu_lag_ms={self.last_imu_lag * 1000.0:.1f} '
                    f'dropped_pending={self.n_pending_dropped} '
                    f'imu_nostamp={self.n_imu_nostamp} imu_nonmono={self.n_imu_nonmono}'
                    f'{" " + extra if extra else ""}')
        self.pub_status.publish(msg)
        return msg.data

    # ----------------------------------------------------------
    # Pemrosesan scan
    # ----------------------------------------------------------

    def _process_scan(self, msg, t_rx, ctx):
        """Bungkus pemrosesan: ukur transport/antrean/komputasi/e2e untuk SEMUA hasil."""
        t_start_ros = self._now_sec()
        t0m = time.perf_counter()
        self._opt_acc = 0.0
        self._t_raw_pub = self._t_des_pub = None
        self._pub_ms = float('nan')
        self._t_rx_cur, self._t_start_cur = t_rx, t_start_ros
        try:
            self._process_scan_inner(msg, t_rx, ctx)
        finally:
            proc_ms = (time.perf_counter() - t0m) * 1e3
            self._record_perf(ctx, t_rx, t_start_ros, proc_ms, self._now_sec())

    def _record_perf(self, ctx, t_rx, t_start_ros, proc_ms, t_pub_ros):
        t_all = ctx.get('t_all')
        with self._lock:
            self.n_done += 1
            self.perf['proc_ms'].append(proc_ms)
            self.perf['queue_ms'].append((t_start_ros - t_rx) * 1e3)
            self.perf['opt_ms'].append(self._opt_acc * 1e3)
            if t_all is not None:
                self.perf['transport_ms'].append((t_rx - float(t_all[-1])) * 1e3)
                if self._t_des_pub is not None:      # e2e dihitung pada MOMEN PUBLIKASI deskewed
                    self.perf['e2e_ms'].append((self._t_des_pub - float(t_all[-1])) * 1e3)
                    self.perf['e2e_start_ms'].append((self._t_des_pub - float(t_all[0])) * 1e3)
                    self.perf['pub_ms'].append(self._pub_ms)
                if self._t_raw_pub is not None:
                    self.perf['e2e_raw_ms'].append((self._t_raw_pub - float(t_all[-1])) * 1e3)
            report = self.perf_report_every > 0 and self.n_done % self.perf_report_every == 0
        if report:
            self._report_perf()

    def perf_summary(self):
        """Statistik lengkap (mean/median/p95/p99/max), laju sensor, penghitung, CPU/RAM, vonis RT."""
        with self._lock:
            out = {k: latency_stats(v) for k, v in self.perf.items()}
            imu_t = [t for t, _ in self.imu_buffer]
            st_t = list(self.stepper_times)
            scan_t = list(self.scan_stamps)
            out['counters'] = {
                'scans_rx': self.n_scans_rx, 'scans_done': self.n_done,
                'dropped_pending': self.n_pending_dropped, 'stale': self.n_stale,
                'missed_gap': self.n_missed_gap, 'invalid_or_rawonly': self.n_invalid,
                'ok': self.n_ok, 'imu_nostamp': self.n_imu_nostamp,
                'imu_nonmono': self.n_imu_nonmono, 'pending_now': len(self.pending)}
        out['rates'] = {'lidar': rate_stats(scan_t), 'imu': rate_stats(imu_t),
                        'stepper': rate_stats(st_t)}
        out['process'] = self.monitor.sample()
        period = out['rates']['lidar']['median_period_ms']
        if not np.isfinite(period):
            period = 1000.0 / 12.0
        out['period_ms'] = period
        c = out['counters']
        out['reason_counts'] = dict(self.reason_counts)
        out['verdict'] = realtime_verdict(
            out['proc_ms']['p99'], out['e2e_ms']['p99'], period, self.latency_budget_ms,
            c['dropped_pending'] + c['stale'], c['missed_gap'],
            n_done=c['scans_done'], n_ok=c['ok'], min_valid_rate=self.min_valid_rate)
        return out

    @staticmethod
    def format_perf(s):
        f = lambda k: (f"{k}: mean={s[k]['mean']:.1f} med={s[k]['median']:.1f} "
                       f"p95={s[k]['p95']:.1f} p99={s[k]['p99']:.1f} max={s[k]['max']:.1f}")
        r, c, v = s['rates'], s['counters'], s['verdict']
        lines = [f(k) for k in ('proc_ms', 'opt_ms', 'queue_ms', 'transport_ms', 'e2e_ms',
                                'e2e_start_ms', 'e2e_raw_ms', 'pub_ms', 'imu_lag_ms')]
        lines.append(f"rate_hz lidar={r['lidar']['rate_hz']:.2f} imu={r['imu']['rate_hz']:.1f} "
                     f"stepper={r['stepper']['rate_hz']:.1f} | max_gap_ms lidar={r['lidar']['max_gap_ms']:.0f} "
                     f"imu={r['imu']['max_gap_ms']:.0f} stepper={r['stepper']['max_gap_ms']:.0f}")
        lines.append(f"cpu_pct={s['process']['cpu_pct']:.0f} rss_mb={s['process']['rss_mb']:.0f} "
                     f"period_ms={s['period_ms']:.1f}")
        lines.append('counters ' + ' '.join(f'{k}={v}' for k, v in c.items()))
        lines.append('non-OK reasons ' + (' '.join(f'{k}={n}' for k, n in s['reason_counts'].items()) or '-'))
        lines.append(f"realtime_ok={v['ok']} computational_ok={v['computational_ok']} "
                     f"deskew_valid_ok={v['deskew_valid_ok']} valid_rate={v['valid_rate']:.3f} "
                     f"reasons={','.join(v['reasons']) or '-'}")
        return '\n'.join(lines)

    def _report_perf(self):
        s = self.perf_summary()
        text = self.format_perf(s)
        self.get_logger().info('PERF (jendela terakhir)\n' + text)
        m = String()
        m.data = text
        self.pub_perf.publish(m)

    def _process_scan_inner(self, msg, t_rx, ctx):
        t_start_proc = time.perf_counter()
        log = self.get_logger()

        if ctx['scan_reason']:
            self.n_invalid += 1
            self._publish_status('INVALID', [ctx['scan_reason']])
            log.warn(f'Scan dilewati: {ctx["scan_reason"]}', throttle_duration_sec=2.0)
            return

        t_all = ctx['t_all']
        off = float(t_all[0])           # semua waktu dihitung relatif off (presisi float)
        reasons = []

        ranges = np.asarray(msg.ranges, dtype=np.float64)
        idxs = np.where(
            (ranges > msg.range_min) & (ranges < msg.range_max) & np.isfinite(ranges)
        )[0]
        if len(idxs) == 0:
            self._publish_status('INVALID', ['NO_VALID_RAYS'])
            return

        t_rays = t_all[idxs] - off
        r_valid = ranges[idxs]
        scan_angles = msg.angle_min + idxs * msg.angle_increment
        x_local = r_valid * np.cos(scan_angles)
        y_local = r_valid * np.sin(scan_angles)

        # --- Sudut stepper per-ray (ketat: tanpa clamp, tanpa data sintetis) ---
        st = ctx['st_t'] - off
        sa = ctx['st_a']
        angles, st_reason = interp_stepper_strict(
            t_rays, st, sa, self.max_stepper_gap, self.max_stepper_jump)
        if angles is None:
            # Tanpa sudut stepper geometri 3D tidak terdefinisi: raw pun tidak bisa dibentuk.
            self.n_invalid += 1
            self._publish_status('INVALID', [st_reason])
            log.warn(f'Scan dilewati: {st_reason}', throttle_duration_sec=2.0)
            return

        a_all = self.rot_sign * angles + self.tilt_offset
        # Rotasi stepper terhadap sumbu `stepper_axis` (Rodrigues), pusat LiDAR
        # boleh berjarak `lidar_offset_xyz` dari sumbu putar.
        pts = stepper_transform_points(x_local, y_local, a_all,
                                       self.stepper_axis_vec, self.lidar_offset)   # (N, 3)

        stamp_msg = msg.header.stamp
        # Raw selalu terbit selama sudut stepper valid, walau IMU/optimasi gagal.
        if self.pub_raw:
            self.pub_raw.publish(self._make_cloud(pts, stamp_msg, self.raw_frame_id))
            self._t_raw_pub = self._now_sec()

        # --- IMU: wajib valid untuk deskew ---
        if ctx['imu_reason']:
            self.n_invalid += 1
            self._publish_status('RAW_ONLY', [ctx['imu_reason']],
                                 f'n_points={len(pts)}')
            log.warn(f'Deskew dilewati (raw tetap terbit): {ctx["imu_reason"]}',
                     throttle_duration_sec=2.0)
            return

        if self.bias_state in ('collecting', 'failed'):
            why = ('GYRO_BIAS_CALIBRATING' if self.bias_state == 'collecting'
                   else 'GYRO_BIAS_NOT_STATIC')
            self.n_invalid += 1
            self._publish_status('RAW_ONLY', [why], f'n_points={len(pts)}')
            log.warn(f'Deskew dilewati (raw tetap terbit): {why}', throttle_duration_sec=2.0)
            return

        imu_snapshot = ctx['imu_snapshot']
        all_t = ctx['imu_t'] - off
        all_data = self._gyro_to_base([w for _, w in imu_snapshot])  # (M, 3) frame base, bias dikurangi
        t_scan_start, t_scan_end = 0.0, float(t_all[-1] - off)

        # Knot seragam eksplisit. Segmen Sᵢ=[tᵢ,tᵢ₊₁) memakai control point
        # i-1..i+2, jadi domain valid spline = [t₁, t_{n-2}] dan harus memuat
        # seluruh waktu ray: t₁ = awal scan, t_{n-2} = awal + n_seg·dt ≥ akhir scan.
        t_knots = build_knots(t_scan_start, t_scan_end, self.dt_knot)

        # Residual gyro HANYA pada sampel di dalam domain valid (tidak ada
        # evaluasi ter-clamp di luar domain).
        sel = np.nonzero((all_t >= t_knots[1]) & (all_t <= t_knots[-2]))[0]
        if len(sel) < self.min_imu_samples:
            self.n_invalid += 1
            self._publish_status('RAW_ONLY', ['IMU_INSUFFICIENT_IN_DOMAIN'],
                                 f'n_points={len(pts)} imu_in_domain={len(sel)}')
            log.warn('Deskew dilewati (raw tetap terbit): sampel IMU di domain spline '
                     f'{len(sel)} < {self.min_imu_samples}', throttle_duration_sec=2.0)
            return
        gyro_times = all_t[sel]
        gyro_data  = all_data[sel]

        # Rasio data/DOF: persamaan (3 per sampel) vs parameter (3 per control point bebas).
        n_par = 3 * (len(t_knots) - 2)
        data_ratio = 3.0 * len(sel) / n_par
        if data_ratio < self.min_data_ratio:
            self.n_invalid += 1
            self._publish_status('RAW_ONLY', ['DATA_INSUFFICIENT_FOR_DOF'],
                                 f'n_points={len(pts)} data_ratio={data_ratio:.2f} '
                                 f'min={self.min_data_ratio:g}')
            log.warn(f'Deskew dilewati (raw tetap terbit): data/DOF={data_ratio:.2f} < '
                     f'{self.min_data_ratio:g}', throttle_duration_sec=2.0)
            return

        # Inisialisasi control point (imu_preintegrate memakai np.interp = tahan
        # nilai ujung, yaitu ekstrapolasi kecepatan sudut konstan). Dilaporkan
        # eksplisit: seberapa jauh titik tengah knot melewati sampel gyro terakhir/pertama.
        mids = 0.5 * (t_knots[:-1] + t_knots[1:])
        extrap_future_ms = max(0.0, float(mids.max() - all_t[-1])) * 1000.0
        extrap_past_ms = max(0.0, float(all_t[0] - mids.min())) * 1000.0
        imu_extrapolated = (extrap_future_ms > 0.0) or (extrap_past_ms > 0.0)

        try:
            # Validasi silang (diagnostik): fit pada sampel train, ukur RMS pada blok val yang
            # TIDAK ikut optimasi. Inisialisasi model validasi juga TANPA sampel val (independen);
            # lintasan akhir kemudian di-fit pada semua sampel.
            val = None
            tr_i, va_i = split_train_val(len(gyro_times), self.val_fraction, self.val_block)
            if len(va_i) > 0 and 3 * len(tr_i) >= n_par:
                keep = np.ones(len(all_t), dtype=bool)
                keep[sel[va_i]] = False
                init_tr = imu_preintegrate(all_t[keep], all_data[keep], t_knots)
                cps_tr, _, _ = self._solve(init_tr, gyro_times[tr_i], gyro_data[tr_i], t_knots)
                val = (gyro_rms_batch(cps_tr, gyro_times[tr_i], gyro_data[tr_i],
                                      t_knots, self.dt_knot),
                       gyro_rms_batch(cps_tr, gyro_times[va_i], gyro_data[va_i],
                                      t_knots, self.dt_knot))
            control_points = imu_preintegrate(all_t, all_data, t_knots)
            control_points, final_cost, opt_info = self._solve(
                control_points, gyro_times, gyro_data, t_knots)
            t_ref = {'start': t_scan_start,
                     'mid': 0.5 * (t_scan_start + t_scan_end),
                     'end': t_scan_end}[self.deskew_reference]
            points_deskewed = deskew_points_batch(
                control_points, t_rays, t_knots, self.dt_knot, pts, t_ref=t_ref)
        except SplineDomainError as e:      # kueri di luar domain valid spline
            self.n_invalid += 1
            self._publish_status('RAW_ONLY', ['SPLINE_DOMAIN'], f'n_points={len(pts)}')
            log.warn(f'Deskew dilewati (raw tetap terbit): {e}', throttle_duration_sec=2.0)
            return
        except Exception as e:       # kegagalan numerik/tak terduga: raw tetap terbit, node tetap hidup
            self.n_invalid += 1
            self._publish_status('RAW_ONLY', ['DESKEW_EXCEPTION'],
                                 f'n_points={len(pts)} error={type(e).__name__}')
            log.error(f'Deskew gagal ({type(e).__name__}: {e}); raw tetap terbit.',
                      throttle_duration_sec=2.0)
            return
        if not (np.isfinite(final_cost)
                and all(np.all(np.isfinite(T)) for T in control_points)
                and np.all(np.isfinite(points_deskewed))):
            self.n_invalid += 1
            self._publish_status('RAW_ONLY', ['OPT_NONFINITE'], f'n_points={len(pts)}')
            log.warn('Optimasi menghasilkan nilai tak hingga; deskew dilewati (raw tetap terbit).',
                     throttle_duration_sec=2.0)
            return
        # Penerimaan solusi: kondisi Jacobian, konvergensi, dan biaya tidak boleh memburuk.
        quality = classify_opt(opt_info)
        reject = None
        if not np.isfinite(opt_info['cond_J']) or opt_info['cond_J'] > self.max_cond_J:
            reject = 'ILL_CONDITIONED'
        elif self.require_convergence and quality not in ('converged', 'minimum_numerical'):
            reject = 'OPT_NOT_CONVERGED'
        elif opt_info['cost_final'] > opt_info['cost_initial'] * (1.0 + 1e-9) + 1e-12:
            reject = 'OPT_COST_INCREASED'
        if reject:
            self.n_invalid += 1
            self._publish_status('RAW_ONLY', [reject],
                                 f'n_points={len(pts)} opt_quality={quality} '
                                 f'cond_J={opt_info["cond_J"]:.3g} max_cond_J={self.max_cond_J:.3g} '
                                 f'cost0={opt_info["cost_initial"]:.4g} cost={opt_info["cost_final"]:.4g}')
            log.warn(f'Deskew dilewati (raw tetap terbit): {reject} '
                     f'(quality={quality}, cond_J={opt_info["cond_J"]:.3g})',
                     throttle_duration_sec=2.0)
            return

        # Stempel keluaran = waktu referensi (semantik frame hasil). Bila t_ref sama dengan
        # stempel scan (kombinasi bawaan) pakai stempel asli persis.
        t_abs_ref = off + t_ref
        if abs(t_abs_ref - stamp_to_sec(stamp_msg)) < 1e-6:
            stamp_des = stamp_msg
        else:
            stamp_des = stamp_from_sec(stamp_msg, t_abs_ref)
        t_p0 = time.perf_counter()
        self.pub_deskewed.publish(self._make_cloud(points_deskewed, stamp_des))   # hanya setelah valid
        self._pub_ms = (time.perf_counter() - t_p0) * 1e3
        self._t_des_pub = self._now_sec()
        gyro_rms = math.sqrt(opt_info['cost_data'] / max(gyro_times.size * 3, 1))
        if val is None:
            val_txt = 'val=NA'
        else:
            train_rms, val_rms = val
            ratio = val_rms / max(train_rms, 1e-12)
            val_txt = (f'train_rms={train_rms:.4g} val_rms={val_rms:.4g} '
                       f'val_ratio={ratio:.2f} val_gap={ratio > self.val_gap_ratio}')

        # --- Status & latensi ---
        now = self._t_des_pub        # momen publikasi deskewed
        latency_ms = (time.perf_counter() - t_start_proc) * 1000.0
        age_ms = (now - float(t_all[0])) * 1000.0     # akuisisi (stempel scan) -> publish
        with self._lock:
            self.latency_log.append(latency_ms)
            self.n_ok += 1
        self._publish_status(
            'OK', [], f'n_points={len(pts)} imu_n={len(sel)} deskew_ref={self.deskew_reference} '
                      f'opt={self.optimizer} opt_quality={quality} iters={opt_info["iterations"]} conv={opt_info["converged"]} '
                      f'reason={opt_info["reason"]} cost0={opt_info["cost_initial"]:.4g} '
                      f'cost={final_cost:.4g} cost_data={opt_info["cost_data"]:.4g} cost_smooth={opt_info["cost_smooth"]:.4g} '
                      f'gyro_rms={gyro_rms:.4g} cond_J={opt_info["cond_J"]:.3g} '
                      f'data_ratio={data_ratio:.2f} smooth_lambda={self.smooth_lambda:g} {val_txt} '
                      f'imu_extrapolated_init={imu_extrapolated} '
                      f'extrap_future_ms={extrap_future_ms:.1f} extrap_past_ms={extrap_past_ms:.1f} '
                      f'scan_lag_ms={(t_rx - float(t_all[0])) * 1000.0:.1f} '
                      f'proc_ms={latency_ms:.1f} opt_ms={self._opt_acc * 1e3:.1f} '
                      f'queue_ms={(self._t_start_cur - t_rx) * 1e3:.1f} '
                      f'transport_ms={(t_rx - float(t_all[-1])) * 1e3:.1f} pub_ms={self._pub_ms:.2f} '
                      f'e2e_ms={(now - float(t_all[-1])) * 1e3:.1f} age_ms={age_ms:.1f}')

        e2e_end_ms = (now - float(t_all[-1])) * 1e3
        flag = 'OK' if e2e_end_ms <= self.latency_budget_ms else 'OVER BUDGET'
        log.info(
            f'[{flag}] Deskewing selesai: {len(points_deskewed)} titik, '
            f'proc={latency_ms:.1f}ms (opt={self._opt_acc * 1e3:.1f}ms), '
            f'e2e(akuisisi->publish)={e2e_end_ms:.1f}ms, '
            f'opt={self.optimizer} iter={opt_info["iterations"]} cost_opt={final_cost:.4f}'
        )
        if imu_extrapolated:
            log.warn('Inisialisasi knot memakai gyro di luar cakupan sampel '
                     '(np.interp mengunci di ujung) — ditangani di P1.',
                     throttle_duration_sec=5.0)

    def _solve(self, cps0, times, data, t_knots):
        """Jalankan optimizer terpilih; mengembalikan (cps, biaya, info)."""
        kw = dict(max_iter=self.max_iter_gn, tol=self.tol_gn,
                  smooth_lambda=self.smooth_lambda, return_info=True)
        t0 = time.perf_counter()
        try:
            if self.optimizer == 'lm':
                return levenberg_marquardt_bspline(cps0, times, data, t_knots, self.dt_knot,
                                                   lam_init=self.lm_lambda_init, **kw)
            return gauss_newton_bspline(cps0, times, data, t_knots, self.dt_knot, **kw)
        finally:
            self._opt_acc += time.perf_counter() - t0

    def _expire_pending(self):
        """Timer: scan yang menunggu data diproses/ditolak setelah batas waktu."""
        self._drain_pending()

    # ----------------------------------------------------------
    # Utility: buat PointCloud2
    # ----------------------------------------------------------

    def _make_cloud(self, points, stamp, frame_id=None):
        fields = getattr(self, '_pc2_fields', None)
        if fields is None:
            fields = [
                PointField(name='x', offset=0,  datatype=PointField.FLOAT32, count=1),
                PointField(name='y', offset=4,  datatype=PointField.FLOAT32, count=1),
                PointField(name='z', offset=8,  datatype=PointField.FLOAT32, count=1),
            ]
            self._pc2_fields = fields
        data = np.ascontiguousarray(points, dtype=np.float32).tobytes()

        msg = PointCloud2()
        msg.header = Header()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id or self.frame_id
        msg.height = 1
        msg.width = len(points)
        msg.fields = fields
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(points)
        msg.data = data
        msg.is_dense = True
        return msg


# ============================================================
# MAIN
# ============================================================

def main():
    rclpy.init()
    node = BSplineDeskewNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_worker()
        s = node.perf_summary()
        node.get_logger().info(
            f'Node berhenti. Scan diterima={s["counters"]["scans_rx"]} '
            f'diproses={s["counters"]["scans_done"]} OK={s["counters"]["ok"]}\n'
            + node.format_perf(s)
        )
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
