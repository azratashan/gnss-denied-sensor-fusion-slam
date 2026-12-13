from setuptools import setup

name = 'gnss_denied_simulation'
share = 'share/' + name
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    entry_points={'console_scripts': ['demo = gnss_denied_simulation.demo:main',
                                      'wheel_measurement = gnss_denied_simulation.wheel_measurement:main',
                                      'manual = gnss_denied_simulation.manual:main']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        (share, ['package.xml', 'LICENSE']),
        (share + '/config', ['config/sensor_profiles.yaml']),
        (share + '/rviz', ['rviz/warehouse.rviz']),
        (share + '/launch', ['launch/validation.launch.py', 'launch/warehouse.launch.py']),
        (share + '/worlds', ['worlds/validation.world', 'worlds/industrial_warehouse.world',
                            'worlds/rack.dae', 'worlds/hall.dae']),
        (share + '/models/waffle_pi', ['models/waffle_pi/model.sdf',
                                       'models/waffle_pi/chassis.dae',
                                       'models/waffle_pi/wheel.dae',
                                       'models/waffle_pi/scanner.dae']),
    ],
    maintainer='Simulation Team',
    maintainer_email='simulation@example.invalid',
    description='Endüstriyel Lojistik Deposu ve Waffle Pi doğrulama ortamı',
    license='Apache-2.0',
)
