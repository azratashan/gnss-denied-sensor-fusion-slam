from setuptools import setup

name = 'gnss_denied_fusion'
share = 'share/' + name
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    entry_points={'console_scripts': [
        'ekf_node = gnss_denied_fusion.ekf_node:main',
        'ukf_node = gnss_denied_fusion.ukf_node:main',
        'filter_scenarios = gnss_denied_fusion.filter_scenarios:main',
        'closure_report = gnss_denied_fusion.closure_report:main',
        'path_node = gnss_denied_fusion.path_node:main']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        (share, ['package.xml']),
        (share + '/config', ['config/robot_localization_ekf.yaml']),
        (share + '/rviz', ['rviz/demo.rviz']),
        (share + '/launch', ['launch/demo.launch.py',
                               'launch/ekf.launch.py',
                               'launch/ukf.launch.py',
                               'launch/robot_localization.launch.py']),
    ],
    maintainer='Azra Taşhan',
    maintainer_email='azratashan.24@gmail.com',
    description='Tekerlek odometrisi ve IMU füzyonu (EKF/UKF durum kestirimi)',
    license='Apache-2.0',
)
