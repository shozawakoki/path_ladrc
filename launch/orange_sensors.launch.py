"""Optional sensor groups only. Do not start a second running instance."""
from launch import LaunchDescription
from pathlib import Path
import sys
from launch.actions import ExecuteProcess, DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def groups(context):
    def value(k):
        return LaunchConfiguration(k).perform(context)

    actions=[]
    if value('imu')=='true':
        actions.extend([
            Node(package='cxd5602pwbimu',executable='cxd5602pwbimu_node',
                 parameters=[dict(port=value('imu_port'),frame_id='imu_link',
                                  imu_topic='/imu/spresense',time_out=10.,baudrate=921600,
                                  gyro_bias_correction=True,gyro_bias_samples=4800)]),
            Node(package='imu_filter_madgwick',executable='imu_filter_madgwick_node',
                 name='madgwick_filter',
                 parameters=[PathJoinSubstitution([FindPackageShare('cxd5602pwbimu'),
                                                   'config','madgwick.yaml']),
                             {'publish_tf':False}],
                 remappings=[('/imu/data_raw','/imu/spresense'),
                             ('/imu/data','/imu/spresense/madgwick')]),
            Node(package='cxd5602pwbimu',executable='initial_yaw_corrector',
                 name='spimu_yaw_corrector',
                 parameters=[dict(input_topic='/imu/spresense/madgwick',
                                  output_topic='/imu/spresense/inityaw')]),
            Node(package='cxd5602pwbimu',executable='wheel_spimu_odom',
                 parameters=[dict(odom_topic=value('wheel_input'),imu_topic='/imu/spresense/inityaw',
                                  fused_odom_topic='/odom/wheel_spimu',scale_factor=1.0,
                                  publish_TF=False)])])
    if value('experiment')=='true':
        if value('gnss')=='true' or value('ekf')=='true':
            raise ValueError('experiment owns GNSS conversion and EKF')
        script=Path(__file__).resolve().parents[1]/'courtyard_ekf.py'
        actions.append(ExecuteProcess(cmd=[sys.executable,str(script)],output='screen'))
    if value('gnss')=='true':
        actions.append(Node(package='orange_gnss',executable='gnss_odom_publisher_ttyUSB'))
    if value('combine')=='true':
        mapping=[('/odom/UM982','/path_ladrc/gnss_axle')] if value('experiment')=='true' else []
        actions.append(Node(package='orange_gnss',executable='odom_combination',remappings=mapping))
    if value('ekf')=='true':
        actions.append(Node(package='try_navigation',executable='ekf_myself_gps',
                            parameters=[{'ekf_publish_TF':False}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        *(DeclareLaunchArgument(k,default_value='false',choices=['false','true'])
          for k in ['imu','gnss','combine','ekf','experiment']),
        DeclareLaunchArgument('imu_port',default_value='/dev/sensors/spresense_imu'),
        DeclareLaunchArgument('wheel_input',default_value='/odom',
                              choices=['/odom','/path_ladrc/wheel_odom']),
        DeclareLaunchArgument('wheel_scale',default_value='1.0',choices=['1.0'],
                              description='Fixed at 1.0 for this experiment'),
        OpaqueFunction(function=groups)])
