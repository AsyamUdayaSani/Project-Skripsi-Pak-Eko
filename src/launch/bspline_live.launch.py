"""Launch B-Spline deskewing pipeline — skripsi Asyam Udaya Sani, FILKOM UB 2026.

Memakai node-node hardware dari ros2_ws (lidar, IMU, stepper) yang sudah
terpasang di sistem, dan menambahkan node B-Spline deskewing dari paket ini.

Contoh:
    ros2 launch bspline_deskew bspline_live.launch.py
    ros2 launch bspline_deskew bspline_live.launch.py record:=true bag_dir:=~/bags/uji_diam
    ros2 launch bspline_deskew bspline_live.launch.py gyro_bias_calib_s:=5.0
"""

import os
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    args = [
        # --- Parameter Motor Stepper ---
        DeclareLaunchArgument(
            'sweeps',
            default_value='0',
            description='Jumlah sweep. 0 = muter terus tanpa henti.',
        ),
        DeclareLaunchArgument(
            'delay',
            default_value='0.018',
            description='Detik per step motor.',
        ),
        DeclareLaunchArgument(
            'rpm',
            default_value='0.0',
            description='Kecepatan putar (RPM). Dipakai kalau > 0.',
        ),
        DeclareLaunchArgument(
            'direction',
            default_value='1',
            description='Arah putar motor: 1 atau 0.',
        ),
        DeclareLaunchArgument(
            'steps_per_rev',
            default_value='1600',
            description='Step motor per satu putaran (microstepping).',
        ),
        DeclareLaunchArgument(
            'gear_ratio',
            default_value='0.5',
            description='Pulley motor / pulley LiDAR. 30T/60T = 0.5.',
        ),

        # --- Parameter Geometri & Kalibrasi ---
        DeclareLaunchArgument(
            'stepper_axis',
            default_value='x',
            description="Sumbu putar stepper: 'x' | 'y' | 'z' (opsional '-').",
        ),
        DeclareLaunchArgument(
            'invert_rotation',
            default_value='true',
            description='true = rotasi -sudut.',
        ),
        DeclareLaunchArgument(
            'tilt_offset_deg',
            default_value='0.0',
            description='Koreksi kemiringan tetap (derajat).',
        ),
        DeclareLaunchArgument(
            'tilt_smooth_s',
            default_value='0.3',
            description='Setengah jendela smoothing sudut stepper (detik); 0 = mati.',
        ),
        DeclareLaunchArgument(
            'scan_order',
            default_value='reversed',
            description="Urutan waktu ranges sllidar_ros2: 'reversed' | 'forward'.",
        ),
        DeclareLaunchArgument(
            'range_min',
            default_value='0.25',
            description='Batas jarak minimum valid (meter) untuk memotong rangka LiDAR.',
        ),
        DeclareLaunchArgument(
            'range_max',
            default_value='6.0',
            description='Batas jarak maksimum valid (meter); 0.0 = ikuti driver.',
        ),

        # --- Parameter IMU & B-Spline ---
        DeclareLaunchArgument(
            'imu_topic',
            default_value='/imu/data_raw',
            description='Topic sensor_msgs/Imu.',
        ),
        DeclareLaunchArgument(
            'dt_knot',
            default_value='0.05',
            description='Interval knot B-Spline (detik), 0.05s = 50ms.',
        ),
        DeclareLaunchArgument(
            'max_iter_gn',
            default_value='10',
            description='Iterasi maksimum optimizer Levenberg-Marquardt / Gauss-Newton.',
        ),
        DeclareLaunchArgument(
            'smooth_lambda',
            default_value='1e-4',
            description='Bobot regularisasi kehalusan percepatan sudut spline.',
        ),
        DeclareLaunchArgument(
            'world_frame',
            default_value='odom',
            description="Frame tetap untuk kompensasi antar-scan & peta 3D (mis. 'odom').",
        ),
        DeclareLaunchArgument(
            'gyro_bias_calib_s',
            default_value='0.0',
            description='>0: kalibrasi bias gyro saat DIAM di awal (mis. 5.0 detik).',
        ),
        DeclareLaunchArgument(
            'pivot_to_base',
            default_value='[0.0, 0.0, 0.0]',
            description='Posisi base_link relatif pusat putar meja (m, frame base).',
        ),
        DeclareLaunchArgument(
            'imu_rpy',
            default_value='[0.0, 0.0, 0.0]',
            description='Rotasi IMU -> base_link (derajat).',
        ),

        # --- Parameter Peta Akumulasi, Foxglove & Rosbag ---
        DeclareLaunchArgument(
            'publish_map',
            default_value='true',
            description='Terbitkan peta 3D penuh pada /point_cloud_map.',
        ),
        DeclareLaunchArgument(
            'map_max_points',
            default_value='300000',
            description='Batas maksimum titik pada /point_cloud_map.',
        ),
        DeclareLaunchArgument(
            'foxglove',
            default_value='true',
            description='Nyalakan foxglove_bridge.',
        ),
        DeclareLaunchArgument(
            'record',
            default_value='false',
            description='Rekam bag. true = aktifkan rosbag2.',
        ),
        DeclareLaunchArgument(
            'bag_dir',
            default_value=os.path.expanduser('~/bags/bspline'),
            description='Awalan folder rekaman bag (ditambah timestamp otomatis).',
        ),
    ]

    # ── Node hardware (dari paket yang sudah terpasang di ros2_ws) ────────────

    imu_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('wit_ros2_imu'),
                'launch',
                'rviz_and_imu.launch.py',
            )
        )
    )

    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('sllidar_ros2'),
                'launch',
                'sllidar_c1_launch.py',
            )
        )
    )

    stepper_node = Node(
        package='sweep_mapping',
        executable='stepper_sweep_node1',
        name='stepper_sweep_node',
        output='screen',
        sigterm_timeout='3',
        sigkill_timeout='5',
        parameters=[{
            'num_sweeps': ParameterValue(
                LaunchConfiguration('sweeps'), value_type=int),
            'delay': ParameterValue(
                LaunchConfiguration('delay'), value_type=float),
            'rpm': ParameterValue(
                LaunchConfiguration('rpm'), value_type=float),
            'direction': ParameterValue(
                LaunchConfiguration('direction'), value_type=int),
            'steps_per_rev': ParameterValue(
                LaunchConfiguration('steps_per_rev'), value_type=int),
            'gear_ratio': ParameterValue(
                LaunchConfiguration('gear_ratio'), value_type=float),
        }],
    )

    # ── Node B-Spline deskewing (dari paket ini) ──────────────────────────────

    bspline_node = Node(
        package='bspline_deskew',
        executable='bspline_deskew_node',
        name='bspline_deskew_node',
        output='screen',
        sigterm_timeout='3',
        sigkill_timeout='5',
        parameters=[
            {'imu_topic': LaunchConfiguration('imu_topic')},
            {'dt_knot': ParameterValue(
                LaunchConfiguration('dt_knot'), value_type=float)},
            {'max_iter_gn': ParameterValue(
                LaunchConfiguration('max_iter_gn'), value_type=int)},
            {'smooth_lambda': ParameterValue(
                LaunchConfiguration('smooth_lambda'), value_type=float)},
            {'stepper_axis': ParameterValue(
                LaunchConfiguration('stepper_axis'), value_type=str)},
            {'frame_id': ParameterValue('base_link', value_type=str)},
            {'invert_rotation': ParameterValue(
                LaunchConfiguration('invert_rotation'), value_type=bool)},
            {'tilt_offset_deg': ParameterValue(
                LaunchConfiguration('tilt_offset_deg'), value_type=float)},
            {'tilt_smooth_s': ParameterValue(
                LaunchConfiguration('tilt_smooth_s'), value_type=float)},
            {'range_min_override': ParameterValue(
                LaunchConfiguration('range_min'), value_type=float)},
            {'range_max_override': ParameterValue(
                LaunchConfiguration('range_max'), value_type=float)},
            {'publish_raw': True},
            {'publish_map': ParameterValue(
                LaunchConfiguration('publish_map'), value_type=bool)},
            {'map_max_points': ParameterValue(
                LaunchConfiguration('map_max_points'), value_type=int)},
            {'scan_order': ParameterValue(
                LaunchConfiguration('scan_order'), value_type=str)},
            {'world_frame_id': ParameterValue(
                LaunchConfiguration('world_frame'), value_type=str)},
            {'gyro_bias_calib_s': ParameterValue(
                LaunchConfiguration('gyro_bias_calib_s'), value_type=float)},
            {'pivot_to_base_xyz': ParameterValue(
                LaunchConfiguration('pivot_to_base'), value_type=List[float])},
            {'imu_to_base_rpy_deg': ParameterValue(
                LaunchConfiguration('imu_rpy'), value_type=List[float])},
        ],
    )

    # ── Foxglove bridge ───────────────────────────────────────────────────────

    foxglove_node = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        sigterm_timeout='3',
        sigkill_timeout='5',
        condition=IfCondition(LaunchConfiguration('foxglove')),
    )

    # ── Rosbag recorder (opsional: record:=true) ──────────────────────────────

    bag_out = [
        PythonExpression([
            "__import__('os').path.expanduser('",
            LaunchConfiguration('bag_dir'),
            "')",
        ]),
        '_',
        PythonExpression([
            "__import__('datetime').datetime.now().strftime('%Y%m%d_%H%M%S')"
        ]),
    ]

    recorder = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'record',
            '-s', 'mcap',
            '-o', bag_out,
            '--topics',
            '/scan', '/imu/data_raw',
            '/stepper/angle', '/stepper/sweep_count',
            '/stepper/angle_stamped',
            '/point_cloud_raw', '/point_cloud_deskewed',
            '/point_cloud_raw_world', '/point_cloud_deskewed_world',
            '/point_cloud_map',
            '/bspline/status', '/bspline/perf',
        ],
        output='screen',
        sigterm_timeout='15',
        sigkill_timeout='20',
        condition=IfCondition(LaunchConfiguration('record')),
    )

    return LaunchDescription(args + [
        imu_launch,
        lidar_launch,
        stepper_node,
        bspline_node,
        foxglove_node,
        recorder,
    ])