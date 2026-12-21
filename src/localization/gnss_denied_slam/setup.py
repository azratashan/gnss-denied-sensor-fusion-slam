from setuptools import setup

package_name = 'gnss_denied_slam'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/slam.launch.py']),
        ('share/' + package_name + '/config', ['config/mapper_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Zeynep Zümral Kılıç',
    maintainer_email='zeynep@example.invalid',
    description='LiDAR SLAM integration for the GNSS-denied warehouse simulation',
    license='Apache-2.0',
    entry_points={'console_scripts': []},
)
