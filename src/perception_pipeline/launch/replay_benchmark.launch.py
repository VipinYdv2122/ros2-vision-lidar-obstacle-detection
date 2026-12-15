import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('perception_pipeline')

    bag_path = LaunchConfiguration('bag_path')
    rate = LaunchConfiguration('rate')
    loop = LaunchConfiguration('loop')
    csv_output_path = LaunchConfiguration('csv_output_path')

    declare_bag_path = DeclareLaunchArgument(
        'bag_path',
        default_value=os.path.join(pkg_share, 'bags', 'sample_run'),
        description='Path to the recorded rosbag2 directory to replay',
    )
    declare_rate = DeclareLaunchArgument(
        'rate',
        default_value='1.0',
        description='Playback speed multiplier',
    )
    declare_loop = DeclareLaunchArgument(
        'loop',
        default_value='false',
        description='Loop rosbag2 playback continuously',
    )
    declare_csv_output = DeclareLaunchArgument(
        'csv_output_path',
        default_value='',
        description='Optional CSV path for per-frame latency benchmark output',
    )

    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'perception.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    benchmark_logger = Node(
        package='perception_pipeline',
        executable='benchmark_logger.py',
        name='benchmark_logger',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'obstacles_topic': '/perception/obstacles',
            'csv_output_path': csv_output_path,
        }],
    )

    bag_play = ExecuteProcess(
        condition=UnlessCondition(loop),
        cmd=['ros2', 'bag', 'play', bag_path, '--clock', '--rate', rate],
        output='screen',
    )

    bag_play_loop = ExecuteProcess(
        condition=IfCondition(loop),
        cmd=['ros2', 'bag', 'play', bag_path, '--clock', '--rate', rate, '--loop'],
        output='screen',
    )

    return LaunchDescription([
        declare_bag_path,
        declare_rate,
        declare_loop,
        declare_csv_output,
        perception_launch,
        benchmark_logger,
        bag_play,
        bag_play_loop,
    ])
