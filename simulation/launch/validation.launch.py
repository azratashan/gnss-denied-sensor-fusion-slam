"""Run one Waffle Pi in a local Gazebo Classic validation world."""

import math
from pathlib import Path
import yaml
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.logging import launch_config
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def configure_view(world, view, x, name):
    if view == 'overview':
        return
    gui = world.find('gui')
    if gui is None:
        gui = ET.SubElement(world, 'gui')
    camera = gui.find('camera')
    if camera is None:
        camera = ET.SubElement(gui, 'camera', name='user_camera')
        ET.SubElement(camera, 'pose')
    poses = {
        'top': '0 0 44 0 1.5707 0',
        'close': f'{x+.32} -.43 .39 0 .49 2.30',
        'follow': f'{x-1.1} 0 .78 0 .59 0',
    }
    if view not in poses:
        raise ValueError('Geçersiz görünüm: ' + view)
    camera.find('pose').text = poses[view]
    if view == 'follow':
        track = ET.SubElement(camera, 'track_visual')
        for key, value in [('name', name), ('static', 'true'), ('use_model_frame', 'true'),
                           ('xyz', '-1.1 0 .78'), ('inherit_yaw', 'true')]:
            ET.SubElement(track, key).text = value


def start(context):
    share = Path(get_package_share_directory('gnss_denied_simulation'))
    assets = Path(get_package_share_directory('turtlebot3_gazebo')) / 'models'
    description = Path(get_package_share_directory('turtlebot3_description'))
    urdf = description / 'urdf/turtlebot3_waffle_pi.urdf'
    environment = LaunchConfiguration('environment').perform(context)
    if environment not in ('validation', 'industrial_warehouse'):
        raise ValueError('Unknown environment ' + environment)
    source = share / 'worlds' / (environment + '.world')
    world = ET.parse(source)
    for uri in world.findall('.//mesh/uri'):
        uri.text = (source.parent / uri.text).resolve(strict=True).as_uri()
    model = ET.parse(share / 'models/waffle_pi/model.sdf').find('model')

    # Resolve both waffle and waffle_pi meshes without Gazebo's model cache.
    for uri in model.findall('.//mesh/uri'):
        if uri.text.startswith('model://'):
            uri.text = (assets / uri.text[len('model://'):]).resolve(strict=True).as_uri()
        else:
            uri.text = (share / 'models/waffle_pi' / uri.text).resolve(strict=True).as_uri()

    if environment == 'industrial_warehouse':
        model.find('pose').text = '-13 0 0 0 0 0'
    configure_view(world.find('world'), LaunchConfiguration('view').perform(context),
                   float(model.findtext('pose').split()[0]), model.get('name'))
    for kind, argument in [('ray', 'show_lidar'), ('camera', 'show_camera')]:
        enabled = IfCondition(LaunchConfiguration(argument)).evaluate(context)
        model.find(".//sensor[@type='%s']/visualize" % kind).text = str(enabled).lower()

    publish_tf = IfCondition(LaunchConfiguration('publish_odom_tf')).evaluate(context)
    profiles = yaml.safe_load((share / 'config/sensor_profiles.yaml').read_text())
    key = LaunchConfiguration('noise_profile').perform(context)
    if key not in profiles:
        raise ValueError('Geçersiz sensör profili: ' + key)
    profile = profiles[key]
    for sensor, field in [('lidar', 'ray/range'), ('gyro', 'imu/angular_velocity'),
                          ('accel', 'imu/linear_acceleration')]:
        sigma = float(profile[sensor])
        if not math.isfinite(sigma) or sigma < 0:
            raise ValueError('Geçersiz standart sapma: ' + sensor)
        path = './/ray/noise/stddev' if sensor == 'lidar' else './/' + field + '/*/noise/stddev'
        elements = model.findall(path)
        if len(elements) != (1 if sensor == 'lidar' else 3):
            raise ValueError('Sensör alanı bulunamadı: ' + sensor)
        for element in elements:
            element.text = str(sigma)
    bias = float(profile['wheel_bias'])
    if not math.isfinite(bias) or bias <= -1:
        raise ValueError('Geçersiz odometri katsayısı')
    drive = model.find("plugin[@name='turtlebot3_diff_drive']")
    drive.find('publish_odom_tf').text = 'false'
    drive.find('odometry_topic').text = 'encoder/odom'
    ET.SubElement(drive.find('ros'), 'remapping').text = 'odom:=/encoder/odom'
    world.find('world').append(model)
    # Keep the exact world used by this run with the launch logs.
    path = Path(launch_config.log_dir) / source.name
    world.write(path, encoding='utf-8', xml_declaration=True)

    return [
        ExecuteProcess(
            cmd=['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so',
                 '-s', 'libgazebo_ros_factory.so', str(path)],
            output='screen', on_exit=Shutdown()),
        ExecuteProcess(cmd=['gzclient'], condition=IfCondition(LaunchConfiguration('gui')),
                       on_exit=Shutdown()),
        Node(package='gnss_denied_simulation', executable='wheel_measurement',
             parameters=[{'use_sim_time': True, 'bias': bias, 'publish_tf': publish_tf}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'rviz/warehouse.rviz')],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True, 'robot_description': urdf.read_text()}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('noise_profile', default_value='normal'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('view', default_value='overview'),
        DeclareLaunchArgument('environment', default_value='validation'),
        DeclareLaunchArgument('show_lidar', default_value='false'),
        DeclareLaunchArgument('show_camera', default_value='false'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('publish_odom_tf', default_value='true'),
        OpaqueFunction(function=start),
    ])
