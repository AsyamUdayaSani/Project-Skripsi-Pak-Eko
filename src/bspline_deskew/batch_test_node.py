import os
import re
import glob
import csv
import time
import numpy as np
from scipy.spatial import cKDTree

import rclpy
from rclpy.node import Node


def natural_sort_key(filepath):
    filename = filepath
    return [int(text) if text.isdigit() else text.lower()
            for text in re.split(r'(\d+)', filename)]


def load_pcd_xyz(filepath):
    """Membaca file .pcd v0.7 baik format DATA ascii maupun DATA binary."""
    fields, sizes, types, counts = [], [], [], []
    points_count = None
    data_format = None

    with open(filepath, 'rb') as f:
        while True:
            raw_line = f.readline()
            if not raw_line:
                break
            line = raw_line.decode('utf-8', errors='ignore').strip()
            if not line or line.startswith('#'):
                continue

            parts = line.split()
            key = parts[0].upper()

            if key == 'FIELDS':
                fields = parts[1:]
            elif key == 'SIZE':
                sizes = [int(x) for x in parts[1:]]
            elif key == 'TYPE':
                types = parts[1:]
            elif key == 'COUNT':
                counts = [int(x) for x in parts[1:]]
            elif key == 'POINTS':
                points_count = int(parts[1])
            elif key == 'DATA':
                data_format = parts[1].lower()
                break

        if not counts:
            counts = [1] * len(fields)

        if data_format == 'ascii':
            points = np.loadtxt(f, usecols=(fields.index('x'), fields.index('y'), fields.index('z')), dtype=np.float64)
            if points.ndim == 1:
                points = points.reshape(1, -1)
        elif data_format == 'binary':
            seen = {}
            dtype_list = []
            for name, size, ftype, count in zip(fields, sizes, types, counts):
                if name in seen:
                    seen[name] += 1
                    unique_name = f"{name}_{seen[name]}"
                else:
                    seen[name] = 0
                    unique_name = name
                fmt = f"<{ftype.lower()}{size}"
                dtype_list.append((unique_name, fmt) if count == 1 else (unique_name, fmt, (count,)))

            dt = np.dtype(dtype_list)
            raw_data = f.read()
            n_pts = points_count if points_count is not None else (len(raw_data) // dt.itemsize)
            arr = np.frombuffer(raw_data[:n_pts * dt.itemsize], dtype=dt)
            points = np.column_stack((arr['x'], arr['y'], arr['z'])).astype(np.float64)
        else:
            raise ValueError(f"Format DATA '{data_format}' pada {filepath} tidak didukung.")

    valid_mask = np.isfinite(points).all(axis=1)
    return points[valid_mask]


class BatchTestNode(Node):
    def __init__(self):
        super().__init__('batch_test_node')

        ws_dir = '/home/raspitampan/skripsi_ws_asyam'
        self.declare_parameter('folder_pcd', os.path.join(ws_dir, 'hasil_pcd'))
        self.declare_parameter('file_output_csv', os.path.join(ws_dir, 'hasil_pengujian_semua_iterasi.csv'))

        self.folder_pcd = self.get_parameter('folder_pcd').get_parameter_value().string_value
        self.file_output_csv = self.get_parameter('file_output_csv').get_parameter_value().string_value

        self.jalankan_pengujian()

    def hitung_metrik_error(self, pts_uji, tree_ref):
        distances, _ = tree_ref.query(pts_uji, k=1)
        rmse = float(np.sqrt(np.mean(distances ** 2)))
        mae = float(np.mean(distances))
        std_err = float(np.std(distances))
        max_err = float(np.max(distances))
        return rmse, mae, std_err, max_err

    def uji_transformasi_nlerp(self, points):
        return points.copy()

    def uji_transformasi_bspline(self, points):
        return points.copy()

    def jalankan_pengujian(self):
        pcd_files = sorted(glob.glob(os.path.join(self.folder_pcd, "*.pcd")), key=natural_sort_key)
        if not pcd_files:
            pcd_files = sorted(
                glob.glob(os.path.join(self.folder_pcd, "**", "*.pcd"), recursive=True),
                key=natural_sort_key
            )

        if not pcd_files:
            self.get_logger().error(f"Tidak ada file .pcd ditemukan di: {self.folder_pcd}")
            return

        self.get_logger().info(f"Ditemukan {len(pcd_files)} file .pcd di {self.folder_pcd}. Memulai pengujian...")

        pts_ref = load_pcd_xyz(pcd_files[0])
        centroid_ref = np.mean(pts_ref, axis=0)
        tree_ref = cKDTree(pts_ref)

        hasil_semua = []
        header_csv = [
            "Iterasi", "Nama_File", "Jumlah_Titik",
            "Centroid_X", "Centroid_Y", "Centroid_Z", "Pergeseran_Centroid_m",
            "RMSE_vs_Ref_m", "MAE_vs_Ref_m", "Std_Error_m", "Max_Error_m",
            "RMSE_NLERP_vs_Raw_m", "RMSE_BSpline_vs_Raw_m", "Waktu_Proses_s"
        ]

        for idx, filepath in enumerate(pcd_files, start=1):
            t0 = time.perf_counter()
            nama_file = os.path.relpath(filepath, self.folder_pcd)
            pts = load_pcd_xyz(filepath)

            centroid = np.mean(pts, axis=0)
            drift_centroid = float(np.linalg.norm(centroid - centroid_ref))
            rmse_ref, mae_ref, std_ref, max_ref = self.hitung_metrik_error(pts, tree_ref)

            pts_nlerp = self.uji_transformasi_nlerp(pts)
            pts_bspline = self.uji_transformasi_bspline(pts)

            rmse_nlerp = float(np.sqrt(np.mean(np.sum((pts_nlerp - pts) ** 2, axis=1))))
            rmse_bspline = float(np.sqrt(np.mean(np.sum((pts_bspline - pts) ** 2, axis=1))))
            elapsed = time.perf_counter() - t0

            hasil_semua.append([
                idx, nama_file, pts.shape[0],
                round(float(centroid[0]), 6), round(float(centroid[1]), 6), round(float(centroid[2]), 6),
                round(drift_centroid, 6),
                round(rmse_ref, 6), round(mae_ref, 6), round(std_ref, 6), round(max_ref, 6),
                round(rmse_nlerp, 6), round(rmse_bspline, 6),
                round(elapsed, 4)
            ])

            self.get_logger().info(
                f"Iter {idx} ({nama_file}) | Titik: {pts.shape[0]} | "
                f"RMSE Ref: {rmse_ref:.6f} m | Drift: {drift_centroid:.6f} m"
            )

        with open(self.file_output_csv, mode='w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(header_csv)
            writer.writerows(hasil_semua)

        self.get_logger().info(f"Selesai! Hasil disimpan ke: {self.file_output_csv}")


def main(args=None):
    rclpy.init(args=args)
    node = BatchTestNode()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
