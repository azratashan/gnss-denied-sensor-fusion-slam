"""Sunum demosu: simülasyon + EKF + SLAM + izler + RViz, tek komutla.

    docker/run.sh demo          (ana sistemden; pencereleri de yan yana dizer)
    docker/run.sh loop          (ayrı terminalde loop rotasını başlatır)

IMU kesintisi demosu (EKF, gnss_denied_faults üzerinden beslenir):
    docker/run.sh demo odom_topic:=/faulted/odom imu_topic:=/faulted/imu \
      path_frame:=map
    docker/run.sh loop-imu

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
        # Yalnızca EKF'nin girdileri; path_node ham odometriyi hep /odom'dan çizer.
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('imu_topic', default_value='/imu'),
        # odom: izler SLAM düzeltmesiyle birlikte kayar. map: başlangıca sabit kalır.
        # EKF çok saptığında odom'da gerçek konum haritanın dışına taşmış görünür;
        # kesinti demosunda bu yüzden map kullanılır (izler arası fark aynıdır).
        DeclareLaunchArgument('path_frame', default_value='odom'),
        include('gnss_denied_simulation', 'warehouse.launch.py',
                gui='true', rviz='false', publish_odom_tf='false',
                noise_profile=LaunchConfiguration('noise_profile'),
                view=LaunchConfiguration('view')),
        include('gnss_denied_fusion', 'ekf.launch.py',
                odom_topic=LaunchConfiguration('odom_topic'),
                imu_topic=LaunchConfiguration('imu_topic')),
        include('gnss_denied_slam', 'slam.launch.py'),
        Node(package='gnss_denied_fusion', executable='path_node', output='screen',
             parameters=[{'use_sim_time': True,
                          'frame': LaunchConfiguration('path_frame')}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
             parameters=[{'use_sim_time': True}]),
    ])
