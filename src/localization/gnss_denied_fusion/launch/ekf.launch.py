"""Kendi EKF'imiz, takımın füzyon arayüzüyle.

Simülasyon publish_odom_tf:=false ile açılmış olmalı ve robot_localization aynı
anda TF yayınlamamalıdır. Dropout testinde:
  odom_topic:=/faulted/odom imu_topic:=/faulted/imu
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('imu_topic', default_value='/imu'),
        DeclareLaunchArgument('output_topic', default_value='/odometry/filtered'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        # m²/m; 0 = kapalı. high_noise için önerilen değer 0.01 (gerekçe: ekf.py).
        DeclareLaunchArgument('distance_noise', default_value='0.0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='gnss_denied_fusion',
            executable='ekf_node',
            name='ekf_node',
            output='screen',
            parameters=[{
                'publish_tf': ParameterValue(
                    LaunchConfiguration('publish_tf'), value_type=bool),
                'distance_noise': ParameterValue(
                    LaunchConfiguration('distance_noise'), value_type=float),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
            remappings=[('odom', LaunchConfiguration('odom_topic')),
                        ('imu', LaunchConfiguration('imu_topic')),
                        ('odometry/filtered', LaunchConfiguration('output_topic'))],
        ),
    ])
