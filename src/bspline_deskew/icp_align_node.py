#!/usr/bin/env python3
"""Penyelarasan ICP (tambahan, TERPISAH dari node B-spline) untuk uji meja putar.

    python3 icp_align_node.py --map-seconds 65                # ICP rotasi 3 sumbu
    python3 icp_align_node.py --map-seconds 65 --dof yaw      # hanya putaran sumbu z

Masukan : /point_cloud_deskewed (frame base_link pada stempel header), /imu/data_raw
Keluaran: /point_cloud_imu  (kerangka 'odom', orientasi dari gyro saja)
          /point_cloud_icp  (kerangka 'odom', gyro + koreksi ICP; hanya bila ICP diterima)
          /icp/status
Node dan topic yang sudah ada TIDAK diubah.

Cara kerja
1. FASE PETA: alat DIAM selama `--map-seconds` sejak cloud pertama (>= satu putaran stepper,
   sekitar 60 s). 5 detik pertama juga dipakai mengukur bias gyro. Peta lalu DIBEKUKAN.
2. FASE LACAK: meja boleh bergerak. Prediksi orientasi = orientasi scan sebelumnya + integrasi
   gyro; ICP titik-ke-bidang memperbaiki ROTASI di sekitar pusat putar (`--pivot`).
   Translasi tidak diestimasi.

Batasan (penting untuk skripsi)
- Satu scan hanya irisan bidang, jadi ICP bisa lemah/degeneratif; arah yang tidak teramati tidak
  dikoreksi dan dilaporkan (`dof_used`).
- Koreksi ditolak bila titik cocok sedikit atau koreksinya terlalu besar; saat ditolak,
  /point_cloud_icp TIDAK terbit untuk scan itu.
- Hasil ICP sengaja didekatkan ke peta, sehingga RMSE-nya terhadap scan diam BUKAN bukti akurasi
  independen. Laporkan sebagai metode terpisah, jangan digabung dengan hasil B-spline.
- Butuh numpy dan scipy.
"""
import argparse
import math
import threading
from bisect import bisect_right

import numpy as np
from scipy.spatial import cKDTree


def so3_exp(v):
    th = float(np.linalg.norm(v))
    K = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
    if th < 1e-9:
        return np.eye(3) + K
    return np.eye(3) + math.sin(th) / th * K + (1.0 - math.cos(th)) / th ** 2 * (K @ K)


def rotation_angle_deg(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))))


def rpy_matrix(rpy_deg):
    r, p, y = np.radians(rpy_deg)
    return so3_exp(np.array([0, 0, y])) @ so3_exp(np.array([0, p, 0])) @ so3_exp(np.array([r, 0, 0]))


def voxel_downsample(P, voxel):
    keys = np.floor(P / voxel).astype(np.int64)
    _, inv = np.unique(keys, axis=0, return_inverse=True)
    inv = inv.ravel()
    n = np.bincount(inv)
    return np.column_stack([np.bincount(inv, weights=P[:, a]) / n for a in range(3)])


def build_map(points, voxel=0.03, k=12):
    """Peta titik + normal; hanya lingkungan yang benar-benar berbentuk bidang dipakai."""
    P = voxel_downsample(points, voxel)
    if len(P) < 5 * k:
        raise ValueError(f'peta terlalu sedikit titik ({len(P)})')
    tree = cKDTree(P)
    _, idx = tree.query(P, k=k)
    q = P[idx] - P[idx].mean(axis=1, keepdims=True)
    w, v = np.linalg.eigh(np.einsum('mki,mkj->mij', q, q) / k)
    planar = (w[:, 1] > 0.05 * w[:, 2]) & (w[:, 0] < 0.25 * w[:, 1])   # bukan garis, bukan gumpalan
    if planar.sum() < 200:
        raise ValueError(f'titik bidang pada peta terlalu sedikit ({int(planar.sum())}); '
                         'perpanjang --map-seconds')
    P, N = P[planar], v[planar, :, 0]
    return cKDTree(P), P, N


def icp_rotation(src, tree, P, N, pivot, dof='rot', max_dist=0.2, iters=15, huber=0.03,
                 min_eig_ratio=0.01):
    """Rotasi koreksi dR (di sekitar `pivot`) yang mendekatkan `src` ke peta (titik-ke-bidang).

    Mengembalikan (dR, info). info: matched, rmse (m), dof_used.
    """
    dR = np.eye(3)
    info = {'matched': 0.0, 'rmse': float('nan'), 'dof_used': 0}
    axes = np.eye(3) if dof == 'rot' else np.array([[0.0], [0.0], [1.0]])
    arm = src - pivot
    for it in range(iters):
        gate = max(max_dist * 0.7 ** it, 0.05)
        cur = arm @ dR.T + pivot
        d, i = tree.query(cur)
        ok = d <= gate
        info['matched'] = float(ok.mean())
        if ok.sum() < 30:
            break
        n = N[i[ok]]
        r = np.einsum('mi,mi->m', cur[ok] - P[i[ok]], n)
        J = np.cross(cur[ok] - pivot, n) @ axes
        wgt = np.minimum(1.0, huber / np.maximum(np.abs(r), 1e-9))
        H = (J * wgt[:, None]).T @ J
        g = (J * wgt[:, None]).T @ r
        eig, vec = np.linalg.eigh(H)
        good = eig > min_eig_ratio * eig[-1]          # buang arah yang tidak teramati
        step = -(vec[:, good] / eig[good]) @ (vec[:, good].T @ g)
        dR = so3_exp(axes @ step) @ dR
        info['dof_used'] = int(good.sum())
        info['rmse'] = float(np.sqrt(np.mean(r ** 2)))
        if np.linalg.norm(step) < 1e-5:
            break
    return dR, info


class IcpTracker:
    """Inti tanpa ROS: masukkan sampel IMU dan cloud, keluar hasil per cloud."""

    def __init__(self, map_seconds=65.0, dof='rot', pivot=(0, 0, 0), imu_rpy_deg=(0, 0, 0),
                 bias_seconds=5.0, max_corr_deg=5.0, min_matched=0.3, max_dist=0.2,
                 voxel=0.03, imu_max_gap=0.2, still_limit_deg=1.5):
        self.map_seconds, self.dof, self.bias_seconds = map_seconds, dof, bias_seconds
        self.o = np.asarray(pivot, float)          # posisi base_link relatif pusat putar
        self.R_ext = rpy_matrix(imu_rpy_deg)
        self.max_corr_deg, self.min_matched, self.max_dist = max_corr_deg, min_matched, max_dist
        self.voxel, self.imu_max_gap, self.still_limit_deg = voxel, imu_max_gap, still_limit_deg
        self.bias = None
        self.error = None
        self._cal = []
        self.t_imu, self.R_imu, self.w_imu = [], [], []
        self._imu_lock = threading.Lock()
        self.pending = []
        self.map_points, self.map = [], None
        self.t_map_start = None
        self.R_zero = np.eye(3)                    # nol-kan drift gyro fase peta (tetap)
        self.R_corr = np.eye(3)                    # koreksi terkumpul: R = R_corr · R_gyro

    # ---- IMU -----------------------------------------------------------
    def add_imu(self, t, omega, drain=True):
        if self.error:
            return []
        omega = np.asarray(omega, float)
        if self.bias is None:
            self._cal.append((t, omega))
            if t - self._cal[0][0] >= self.bias_seconds:
                W = np.array([w for _, w in self._cal])
                if W.std(axis=0).max() > 0.02 or np.abs(W.mean(axis=0)).max() > 0.1:
                    self.error = 'IMU tidak diam saat kalibrasi bias; ulangi dengan alat diam'
                else:
                    self.bias = W.mean(axis=0)
                self._cal = []
            return []
        w = self.R_ext @ (omega - self.bias)
        if self.t_imu:
            dt = t - self.t_imu[-1]
            if dt <= 0:
                return []
            if dt > self.imu_max_gap:
                self.error = f'celah IMU {dt:.2f} s: orientasi putus, jalankan ulang'
                return []
            R_new = self.R_imu[-1] @ so3_exp(0.5 * (self.w_imu[-1] + w) * dt)
        else:
            R_new = np.eye(3)
        with self._imu_lock:
            self.t_imu.append(t)
            self.R_imu.append(R_new)
            self.w_imu.append(w)
            if len(self.t_imu) > 4000:
                del self.t_imu[:2000], self.R_imu[:2000], self.w_imu[:2000]
        return self._drain() if drain else []

    def _orientation(self, t):
        with self._imu_lock:
            k = bisect_right(self.t_imu, t) - 1
            if k < 0:
                return None
            tk, Rk, wk = self.t_imu[k], self.R_imu[k], self.w_imu[k]
        return Rk @ so3_exp(wk * (t - tk))

    # ---- cloud ---------------------------------------------------------
    def add_cloud(self, t, points):
        if self.error:
            return []
        self.pending.append((t, np.asarray(points, float)))
        del self.pending[:-20]
        return self._drain()

    def _drain(self):
        out = []
        while self.pending and self.t_imu and self.pending[0][0] <= self.t_imu[-1]:
            t, pts = self.pending.pop(0)
            res = self._process(t, pts)
            if res:
                out.append(res)
            if self.error:
                break
        return out

    def _process(self, t, pts):
        R_g = self._orientation(t)
        if R_g is None or len(pts) < 30:
            return None
        o = self.o
        if self.map is None:
            if self.t_map_start is None:
                self.t_map_start = t
            if rotation_angle_deg(R_g) > self.still_limit_deg:
                self.error = ('alat bergerak (atau gyro drift) saat fase peta: '
                              f'{rotation_angle_deg(R_g):.1f} deg; ulangi dengan alat diam')
                return None
            self.map_points.append(pts)          # diam: kerangka scan = kerangka peta
            if t - self.t_map_start >= self.map_seconds:
                try:
                    self.map = build_map(np.vstack(self.map_points), self.voxel)
                except ValueError as e:
                    self.error = str(e)
                    return None
                self.map_points = []
                self.R_zero = self.R_corr = R_g.T              # nol-kan drift selama fase peta
            return {'t': t, 'state': 'MAPPING', 'imu': None, 'icp': None,
                    'elapsed': t - self.t_map_start}

        R_pred = self.R_corr @ R_g
        w_pred = (pts + o) @ R_pred.T - o
        w_imu = (pts + o) @ (self.R_zero @ R_g).T - o      # gyro saja, bebas dari ICP
        tree, P, N = self.map
        dR, info = icp_rotation(w_pred, tree, P, N, -o, self.dof, self.max_dist)
        corr = rotation_angle_deg(dR)
        reason = None
        if info['matched'] < self.min_matched or info['dof_used'] == 0:
            reason = 'FEW_MATCHES'
        elif corr > self.max_corr_deg:
            reason = 'CORRECTION_TOO_LARGE'
        res = {'t': t, 'state': 'ICP_REJECTED' if reason else 'OK', 'reason': reason,
               'imu': w_imu, 'icp': None, 'corr_deg': corr, **info}
        if not reason:
            self.R_corr = dR @ self.R_corr
            R = dR @ R_pred
            res['icp'] = (pts + o) @ R.T - o
            res['R'] = R
        return res


def status_text(res):
    if res['state'] == 'MAPPING':
        return f'state=MAPPING elapsed_s={res["elapsed"]:.1f} (JANGAN gerakkan alat)'
    return (f'state={res["state"]} reason={res["reason"] or "-"} matched={res["matched"]:.2f} '
            f'rmse_map_cm={res["rmse"] * 100:.2f} corr_deg={res["corr_deg"]:.3f} '
            f'dof_used={res["dof_used"]}')


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.utilities import remove_ros_args
    from sensor_msgs.msg import Imu, PointCloud2, PointField
    from std_msgs.msg import String
    import sys

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map-seconds', type=float, default=65.0)
    ap.add_argument('--dof', choices=['rot', 'yaw'], default='rot')
    ap.add_argument('--pivot', type=float, nargs=3, default=[0.0, 0.0, 0.0],
                    help='posisi base_link relatif pusat putar meja (m)')
    ap.add_argument('--imu-rpy', type=float, nargs=3, default=[0.0, 0.0, 0.0])
    ap.add_argument('--cloud-topic', default='/point_cloud_deskewed')
    ap.add_argument('--imu-topic', default='/imu/data_raw')
    ap.add_argument('--frame', default='odom')
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])

    class IcpNode(Node):
        def __init__(self):
            super().__init__('icp_align_node')
            self.tr = IcpTracker(a.map_seconds, a.dof, a.pivot, a.imu_rpy)
            self.pub_imu = self.create_publisher(PointCloud2, '/point_cloud_imu', 10)
            self.pub_icp = self.create_publisher(PointCloud2, '/point_cloud_icp', 10)
            self.pub_status = self.create_publisher(String, '/icp/status', 10)
            self.stamps = {}
            self.last_error = None
            self.create_subscription(Imu, a.imu_topic, self.on_imu, 200)
            self.create_subscription(PointCloud2, a.cloud_topic, self.on_cloud, 10)
            self.get_logger().info(f'ICP: alat harus DIAM {a.map_seconds:g} s (fase peta).')

        def on_imu(self, m):
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            w = (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
            self.emit(self.tr.add_imu(t, w))

        def on_cloud(self, m):
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            raw = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step)[:, :12]
            pts = np.ascontiguousarray(raw).view(np.float32).reshape(-1, 3).astype(float)
            self.stamps[t] = m.header.stamp
            while len(self.stamps) > 30:
                del self.stamps[next(iter(self.stamps))]
            self.emit(self.tr.add_cloud(t, pts))

        def cloud(self, pts, stamp):
            m = PointCloud2()
            m.header.stamp, m.header.frame_id = stamp, a.frame
            m.height, m.width = 1, len(pts)
            m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, n in enumerate('xyz')]
            m.point_step, m.row_step = 12, 12 * len(pts)
            m.data = np.ascontiguousarray(pts, np.float32).tobytes()
            m.is_dense = True
            return m

        def emit(self, results):
            if self.tr.error and self.tr.error != self.last_error:
                self.last_error = self.tr.error
                self.get_logger().error(self.tr.error)
                self.pub_status.publish(String(data=f'state=ERROR reason={self.tr.error}'))
            for r in results:
                stamp = self.stamps.get(r['t'])
                self.pub_status.publish(String(data=status_text(r)))
                if r['state'] == 'MAPPING':
                    self.get_logger().info(status_text(r), throttle_duration_sec=5.0)
                if stamp is not None and r['imu'] is not None:
                    self.pub_imu.publish(self.cloud(r['imu'], stamp))
                if stamp is not None and r['icp'] is not None:
                    self.pub_icp.publish(self.cloud(r['icp'], stamp))

    rclpy.init()
    node = IcpNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
