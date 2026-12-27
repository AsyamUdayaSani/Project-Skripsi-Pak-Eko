#!/usr/bin/env python3

import argparse
import csv
import shutil
from pathlib import Path

import numpy as np
import rosbag2_py

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


# Topik yang akan diekstrak
RAW_TOPIC = '/point_cloud_raw'
DESKEW_TOPIC = '/point_cloud_deskewed'
STEPPER_TOPIC = '/stepper/angle'


def write_pcd_header(file, point_count):
    """Menulis header PCD versi 0.7 dengan empat field float32."""
    header = (
        '# .PCD v0.7 - Point Cloud Data file format\n'
        'VERSION 0.7\n'
        'FIELDS x y z intensity\n'
        'SIZE 4 4 4 4\n'
        'TYPE F F F F\n'
        'COUNT 1 1 1 1\n'
        f'WIDTH {point_count}\n'
        'HEIGHT 1\n'
        'VIEWPOINT 0 0 0 1 0 0 0\n'
        f'POINTS {point_count}\n'
        'DATA binary\n'
    )
    file.write(header.encode('ascii'))


def finalize_pcd(raw_path, output_path, point_count):
    """Menggabungkan header PCD dengan data binary sementara."""
    with open(output_path, 'wb') as output_file:
        write_pcd_header(output_file, point_count)

        with open(raw_path, 'rb') as raw_file:
            shutil.copyfileobj(raw_file, output_file)

    raw_path.unlink(missing_ok=True)


def export_pointcloud(msg, raw_file):
    """
    Mengambil x, y, z, dan intensity dari PointCloud2.
    Mengembalikan jumlah titik yang berhasil ditulis.
    """
    field_names = {field.name for field in msg.fields}

    if not {'x', 'y', 'z'}.issubset(field_names):
        print('PERINGATAN: PointCloud2 tidak memiliki field x, y, z.')
        return 0

    selected_fields = ['x', 'y', 'z']

    has_intensity = 'intensity' in field_names
    if has_intensity:
        selected_fields.append('intensity')

    points = point_cloud2.read_points(
        msg,
        field_names=selected_fields,
        skip_nans=True
    )

    points = np.asarray(points).reshape(-1)

    if points.size == 0:
        return 0

    if points.dtype.names is None:
        raise RuntimeError(
            'Format hasil read_points bukan structured NumPy array.'
        )

    # PCD disimpan sebagai empat float32 little-endian.
    output_points = np.empty(
        points.size,
        dtype=[
            ('x', '<f4'),
            ('y', '<f4'),
            ('z', '<f4'),
            ('intensity', '<f4')
        ]
    )

    output_points['x'] = points['x']
    output_points['y'] = points['y']
    output_points['z'] = points['z']

    if has_intensity:
        output_points['intensity'] = points['intensity']
    else:
        output_points['intensity'] = 0.0

    # Menulis data titik secara binary.
    output_points.tofile(raw_file)

    return points.size


def extract_stepper(msg):
    """Mendukung Float32, Float64, dan JointState."""
    type_name = type(msg).__name__

    if type_name == 'Float32' or type_name == 'Float64':
        return float(msg.data)

    if type_name == 'JointState':
        if len(msg.position) > 0:
            return float(msg.position[0])

    return None


def main():
    parser = argparse.ArgumentParser(
        description='Ekspor point cloud MCAP ROS 2 menjadi PCD.'
    )

    parser.add_argument(
        'bag',
        help='Path folder rosbag2 yang berisi metadata.yaml dan file MCAP.'
    )

    parser.add_argument(
        '-o',
        '--output',
        default=None,
        help='Folder output. Jika tidak diisi, otomatis dibuat di hasil_pcd.'
    )

    args = parser.parse_args()

    bag_path = Path(args.bag).expanduser().resolve()

    if not bag_path.is_dir():
        raise SystemExit(f'Folder MCAP tidak ditemukan: {bag_path}')

    metadata_path = bag_path / 'metadata.yaml'

    if not metadata_path.exists():
        raise SystemExit(
            f'metadata.yaml tidak ditemukan di: {bag_path}'
        )

    if args.output:
        output_dir = Path(args.output).expanduser().resolve()
    else:
        workspace = Path.home() / 'skripsi_ws_asyam'
        output_dir = workspace / 'hasil_pcd' / bag_path.name

    output_dir.mkdir(parents=True, exist_ok=True)

    raw_temp = output_dir / 'point_cloud_raw.tmp'
    deskew_temp = output_dir / 'point_cloud_deskewed.tmp'

    raw_output = output_dir / 'point_cloud_raw_all.pcd'
    deskew_output = output_dir / 'point_cloud_deskewed_all.pcd'
    angle_output = output_dir / 'stepper_angle.csv'

    # Hapus file sementara dari proses sebelumnya jika ada.
    raw_temp.unlink(missing_ok=True)
    deskew_temp.unlink(missing_ok=True)

    storage_options = rosbag2_py.StorageOptions(
        uri=str(bag_path),
        storage_id='mcap'
    )

    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr'
    )

    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    topic_types = {
        topic.name: topic.type
        for topic in reader.get_all_topics_and_types()
    }

    print('\n=== TOPIK DALAM MCAP ===')

    for topic_name, type_name in topic_types.items():
        print(f'{topic_name}: {type_name}')

    required_topics = [RAW_TOPIC, DESKEW_TOPIC, STEPPER_TOPIC]

    print('\n=== STATUS TOPIK ===')

    for topic in required_topics:
        if topic in topic_types:
            print(f'[OK] {topic}: {topic_types[topic]}')
        else:
            print(f'[TIDAK ADA] {topic}')

    raw_count = 0
    deskew_count = 0
    raw_messages = 0
    deskew_messages = 0
    stepper_messages = 0

    with open(raw_temp, 'wb') as raw_file, \
         open(deskew_temp, 'wb') as deskew_file, \
         open(angle_output, 'w', newline='') as csv_file:

        csv_writer = csv.writer(csv_file)
        csv_writer.writerow([
            'timestamp_bag_sec',
            'angle',
            'message_type'
        ])

        while reader.has_next():
            topic, serialized_data, timestamp_ns = reader.read_next()

            if topic not in required_topics:
                continue

            message_type = get_message(topic_types[topic])
            msg = deserialize_message(serialized_data, message_type)

            timestamp_sec = timestamp_ns / 1_000_000_000.0

            if topic == RAW_TOPIC:
                if not isinstance(msg, PointCloud2):
                    continue

                count = export_pointcloud(msg, raw_file)
                raw_count += count
                raw_messages += 1

            elif topic == DESKEW_TOPIC:
                if not isinstance(msg, PointCloud2):
                    continue

                count = export_pointcloud(msg, deskew_file)
                deskew_count += count
                deskew_messages += 1

            elif topic == STEPPER_TOPIC:
                angle = extract_stepper(msg)

                if angle is not None:
                    csv_writer.writerow([
                        f'{timestamp_sec:.9f}',
                        angle,
                        type(msg).__name__
                    ])
                    stepper_messages += 1

            total_messages = (
                raw_messages + deskew_messages + stepper_messages
            )

            if total_messages % 500 == 0:
                print(
                    f'Pesan diproses: {total_messages} | '
                    f'Raw: {raw_count:,} titik | '
                    f'Deskewed: {deskew_count:,} titik'
                )

    finalize_pcd(raw_temp, raw_output, raw_count)
    finalize_pcd(deskew_temp, deskew_output, deskew_count)

    print('\n========== HASIL EKSPOR ==========')
    print(f'Raw messages       : {raw_messages}')
    print(f'Deskewed messages  : {deskew_messages}')
    print(f'Stepper messages   : {stepper_messages}')
    print(f'Raw points         : {raw_count:,}')
    print(f'Deskewed points    : {deskew_count:,}')
    print(f'\nOutput folder      : {output_dir}')
    print(f'Raw PCD            : {raw_output}')
    print(f'Deskewed PCD       : {deskew_output}')
    print(f'Stepper CSV        : {angle_output}')
    print('==================================')

    if raw_count == 0:
        print('PERINGATAN: Tidak ada titik raw yang berhasil diekspor.')

    if deskew_count == 0:
        print('PERINGATAN: Tidak ada titik deskewed yang berhasil diekspor.')


if __name__ == '__main__':
    main()
