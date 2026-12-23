from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('config'),
        Node(package='path_ladrc',executable='trial',output='screen',respawn=False,
             parameters=[{'config':LaunchConfiguration('config')}])])
