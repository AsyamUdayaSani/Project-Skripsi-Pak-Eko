"""Launch sensor hardware saja (LiDAR, IMU, Stepper) untuk perekaman data mentah rosbag."""

import os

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
        # --- Parameter Motor Stepper (sama persis dengan bspline_live.launch.py) ---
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

        # --- Parameter Foxglove & Rosbag ---
        DeclareLaunchArgument(
            'foxglove',
            default_value='false',
            description='Nyalakan foxglove_bridge (default false agar CPU ringan).',
        ),
        DeclareLaunchArgument(
            'record',
            default_value='false',
            description='Rekam bag topik sensor mentah saja. true = aktifkan rosbag2.',
        ),
        DeclareLaunchArgument(
            'bag_dir',
            default_value=os.path.expanduser('~/bags/sensors_raw'),
            description='Awalan folder rekaman bag (ditambah timestamp otomatis).',
        ),
    ]

    # ── Node hardware (IMU, LiDAR, Stepper) ───────────────────────────────────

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

    # ── Foxglove bridge (opsional: foxglove:=true) ────────────────────────────

    foxglove_node = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        sigterm_timeout='3',
        sigkill_timeout='5',
        condition=IfCondition(LaunchConfiguration('foxglove')),
    )

    # ── Rosbag recorder khusus topik mentah (opsional: record:=true) ──────────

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
            '/scan',
            '/imu/data_raw',
            '/stepper/angle',
            '/stepper/sweep_count',
            '/stepper/angle_stamped',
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
        foxglove_node,
        recorder,
    ])
