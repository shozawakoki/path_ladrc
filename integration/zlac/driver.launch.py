import os
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    if (os.getenv('ROS_DOMAIN_ID')!='94' or os.getenv('ROS_LOCALHOST_ONLY')!='1'
            or not Path(os.environ['AXLE_REPLAY']).is_file()):
        raise RuntimeError('isolated local replay only')
    root=Path(get_package_share_directory('axle_current_bench'))
    description=(root/'disabled.urdf').read_text()
    model=ET.fromstring(description)
    if ([p.text for p in model.iter('plugin')]!=['axle_current_bench/ZlacDisabled']
            or len(model.findall('ros2_control'))!=1):
        raise RuntimeError('disabled plugin required')
    return LaunchDescription([
        Node(package='controller_manager',executable='ros2_control_node',namespace='axle_memory',
             output='screen',parameters=[{'robot_description':description},str(root/'bench.yaml')]),
        Node(package='controller_manager',executable='spawner',namespace='axle_memory',
             output='screen',arguments=['current_replay','-c','/axle_memory/controller_manager'])])
