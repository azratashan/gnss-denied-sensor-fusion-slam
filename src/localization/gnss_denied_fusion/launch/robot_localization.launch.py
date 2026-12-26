"""Geçici çözüm: robot_localization EKF'i, takımın füzyon arayüzüyle.

Simülasyon publish_odom_tf:=false ile açılmış olmalıdır. Dropout testinde:
  odom_topic:=/faulted/odom imu_topic:=/faulted/imu
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_params = PathJoinSubstitution([
        FindPackageShare('gnss_denied_fusion'), 'config', 'robot_localization_ekf.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('imu_topic', default_value='/imu'),
        DeclareLaunchArgument('output_topic', default_value='/odometry/filtered'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    # Topic isimleri doğrudan parametreyle veriliyor (remap ile eşdeğer).
                    'odom0': LaunchConfiguration('odom_topic'),
                    'imu0': LaunchConfiguration('imu_topic'),
                    'publish_tf': ParameterValue(
                        LaunchConfiguration('publish_tf'), value_type=bool),
                    'use_sim_time': ParameterValue(
                        LaunchConfiguration('use_sim_time'), value_type=bool),
                },
            ],
            remappings=[('odometry/filtered', LaunchConfiguration('output_topic'))],
        ),
    ])
