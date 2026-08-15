"""
FAST-LIVO2 launch file for the MARS-LVIG dataset (Livox AVIA).

Thin wrapper around mapping.launch.py with the MARS_LVIG.yaml / camera_MARS_LVIG.yaml configs.
"""

import os.path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """
    Generate the launch description for the MARS-LVIG dataset (Livox AVIA).
    """
    package_path = get_package_share_directory("fast_livo")

    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(package_path, "launch", "mapping.launch.py")
                ),
                launch_arguments={
                    "config_file": "MARS_LVIG.yaml",
                    "camera_config_file": "camera_MARS_LVIG.yaml",
                    "rviz_cfg": os.path.join(package_path, "rviz_cfg", "M300.rviz"),
                    "rviz": LaunchConfiguration("rviz"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                }.items(),
            ),
        ]
    )
