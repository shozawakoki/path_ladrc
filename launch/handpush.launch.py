"""Sensor only. No motor driver, control manager, CAN, wheel odometry or EKF."""
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
            Node(package='cxd5602pwbimu',executable='cxd5602pwbimu_node',
                 parameters=[dict(port='/dev/sensors/spresense_imu',frame_id='imu_link',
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
            Node(package='orange_gnss',executable='gnss_odom_publisher_ttyUSB')
    ])
