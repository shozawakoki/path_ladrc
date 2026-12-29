import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    if (os.getenv('ROS_DOMAIN_ID')!='93' or os.getenv('ROS_LOCALHOST_ONLY')!='1'
            or not Path(os.environ['AXLE_REPLAY']).is_file()):
        raise RuntimeError('isolated local replay only')
    config=Path(get_package_share_directory('axle_current_bench'))/'bench.yaml'
    model='<robot name="memory"><link name="base"/>'
    system='<ros2_control name="MemoryOnly" type="system"><hardware><plugin>axle_current_bench/ReplaySystem</plugin></hardware>'
    for side in ('left','right'):
        joint=side+'_wheel_joint'
        model+=f'<link name="{side}"/><joint name="{joint}" type="continuous"><parent link="base"/><child link="{side}"/><axis xyz="0 1 0"/></joint>'
        system+=f'<joint name="{joint}"><command_interface name="current_command_a"/><command_interface name="bench_sequence"/><state_interface name="sim_applied_a"/><state_interface name="bench_ack"/></joint>'
    description=model+system+'</ros2_control></robot>'
    return LaunchDescription([
        Node(package='controller_manager',executable='ros2_control_node',namespace='axle_memory',
             output='screen',parameters=[{'robot_description':description},str(config)]),
        Node(package='controller_manager',executable='spawner',namespace='axle_memory',
             output='screen',arguments=['current_replay','-c','/axle_memory/controller_manager'])])
