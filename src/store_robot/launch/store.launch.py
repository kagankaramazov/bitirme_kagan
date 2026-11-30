import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('store_robot')
    world = os.path.join(share, 'worlds', 'store.sdf')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='-s',
                              description='-s for server only, -v1 for server and GUI'),
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', LaunchConfiguration('mode'), world],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml')}],
            output='screen',
        ),
        Node(
            package='store_robot',
            executable='mission_node',
            parameters=[{'tree_file': os.path.join(share, 'config', 'mission.xml')}],
            output='screen',
        ),
    ])
