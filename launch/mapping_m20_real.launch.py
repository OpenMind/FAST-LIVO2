"""
FAST-LIVO2 launch file for the real DeepRobotics M20.

Thin wrapper around mapping.launch.py with the m20_real.yaml / camera_m20_real.yaml
configs. Runs on wall time (the robot's sensor drivers stamp with the system clock).
"""

import os.path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """
    Generate the launch description for the real M20.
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
                    "config_file": "m20_real.yaml",
                    "camera_config_file": "camera_m20_real.yaml",
                    "rviz_cfg": os.path.join(
                        package_path, "rviz_cfg", "fast_livo2.rviz"
                    ),
                    "rviz": LaunchConfiguration("rviz"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                }.items(),
            ),
        ]
    )
