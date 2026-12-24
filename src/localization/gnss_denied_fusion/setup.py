from setuptools import setup

name = 'gnss_denied_fusion'
share = 'share/' + name
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        (share, ['package.xml']),
        (share + '/config', ['config/robot_localization_ekf.yaml']),
        (share + '/launch', ['launch/robot_localization.launch.py']),
    ],
    maintainer='Azra Taşhan',
    maintainer_email='fusion@example.invalid',
    description='Tekerlek odometrisi ve IMU füzyonu (EKF/UKF durum kestirimi)',
    license='Apache-2.0',
)
