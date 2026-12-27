"""Sunum demosu: simülasyon + EKF + SLAM + izler + RViz, tek komutla.

    docker/run.sh demo          (ana sistemden; pencereleri de yan yana dizer)
    docker/run.sh loop          (ayrı terminalde loop rotasını başlatır)

Ham odometrinin TF'i kapalıdır; odom → base_footprint'i yalnızca EKF yayınlar.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include(package, name, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), 'launch', name])),
        launch_arguments=arguments.items())


def generate_launch_description():
    rviz_config = PathJoinSubstitution([
        FindPackageShare('gnss_denied_fusion'), 'rviz', 'demo.rviz'])
    return LaunchDescription([
        DeclareLaunchArgument('noise_profile', default_value='normal'),
        # Gazebo kamerası: follow (robotu izler), overview, top, close
        DeclareLaunchArgument('view', default_value='follow'),
        include('gnss_denied_simulation', 'warehouse.launch.py',
                gui='true', rviz='false', publish_odom_tf='false',
                noise_profile=LaunchConfiguration('noise_profile'),
                view=LaunchConfiguration('view')),
        include('gnss_denied_fusion', 'ekf.launch.py'),
        include('gnss_denied_slam', 'slam.launch.py'),
        Node(package='gnss_denied_fusion', executable='path_node', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
             parameters=[{'use_sim_time': True}]),
    ])
