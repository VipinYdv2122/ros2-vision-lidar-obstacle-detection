from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    image_topic = LaunchConfiguration('image_topic')
    scan_topic = LaunchConfiguration('scan_topic')
    camera_hfov_rad = LaunchConfiguration('camera_hfov_rad')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation or rosbag2 /clock time',
    )
    declare_image_topic = DeclareLaunchArgument(
        'image_topic',
        default_value='/camera/image_raw',
        description='Input RGB image topic',
    )
    declare_scan_topic = DeclareLaunchArgument(
        'scan_topic',
        default_value='/scan',
        description='Input 2D LaserScan topic',
    )
    declare_camera_hfov = DeclareLaunchArgument(
        'camera_hfov_rad',
        default_value='1.0472',
        description='Camera horizontal field of view in radians',
    )

    obstacle_detector = Node(
        package='perception_pipeline',
        executable='obstacle_detector_node',
        name='obstacle_detector_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'image_topic': image_topic,
            'scan_topic': scan_topic,
            'camera_hfov_rad': camera_hfov_rad,
        }],
    )

    action_server = Node(
        package='perception_pipeline',
        executable='scan_sector_action_server.py',
        name='scan_sector_action_server',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'obstacles_topic': '/perception/obstacles',
        }],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_image_topic,
        declare_scan_topic,
        declare_camera_hfov,
        obstacle_detector,
        action_server,
    ])
