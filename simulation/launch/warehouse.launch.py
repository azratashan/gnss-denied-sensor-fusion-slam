"""Launch the warehouse with the same robot and TF policy as validation."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    common = Path(__file__).with_name('validation.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(common)),
            launch_arguments={'environment': 'industrial_warehouse'}.items()),
    ])
