"""
Generic FAST-LIVO2 launch file.

Starts the mapping node with a sensor config + a camera config, optionally RViz,
and - when the config enables it - an octomap_server node that removes dynamic
objects from the map by probabilistic ray casting.

Example:
    ros2 launch fast_livo mapping.launch.py config_file:=avia.yaml \\
        camera_config_file:=camera_pinhole.yaml rviz:=true
"""

import os.path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

_OCTOMAP_DEFAULTS = {
    "enable": False,
    "resolution": 0.1,
    "hit": 0.7,
    "miss": 0.4,
    "min": 0.12,
    "max": 0.97,
    "max_range": -1.0,
}


def _octomap_config(config_path: str, config_file: str) -> dict:
    """
    Read the ``octomap`` section from the fast_livo yaml config.

    Parameters
    ----------
    config_path : str
        Path to the config directory.
    config_file : str
        Name of the config file.

    Returns
    -------
    dict
        Octomap configuration, filled with defaults for missing entries.
    """
    cfg = dict(_OCTOMAP_DEFAULTS)
    try:
        with open(os.path.join(config_path, config_file)) as f:
            data = yaml.safe_load(f)
        section = data["/**"]["ros__parameters"].get("octomap", {}) or {}
        cfg.update({k: v for k, v in section.items() if k in cfg})
    except (OSError, KeyError, TypeError):
        pass
    cfg["enable"] = bool(cfg["enable"])
    return cfg


def launch_setup(context, *args, **kwargs):
    """
    Build the node list, adding octomap_server when the config asks for it.
    """
    use_sim_time = LaunchConfiguration("use_sim_time")
    config_path = LaunchConfiguration("config_path")
    config_file = LaunchConfiguration("config_file")
    camera_config_file = LaunchConfiguration("camera_config_file")
    rviz_use = LaunchConfiguration("rviz")
    rviz_cfg = LaunchConfiguration("rviz_cfg")

    octomap_cfg = _octomap_config(
        config_path.perform(context), config_file.perform(context)
    )

    fast_livo_node = Node(
        package="fast_livo",
        executable="fastlivo_mapping",
        name="laserMapping",
        parameters=[
            PathJoinSubstitution([config_path, config_file]),
            PathJoinSubstitution([config_path, camera_config_file]),
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_cfg],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(rviz_use),
    )

    nodes = [fast_livo_node, rviz_node]

    if octomap_cfg["enable"]:
        octomap_node = Node(
            package="octomap_server",
            executable="octomap_server_node",
            name="octomap_server",
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "frame_id": "camera_init",
                    "base_frame_id": "body",
                    "resolution": float(octomap_cfg["resolution"]),
                    "sensor_model.hit": float(octomap_cfg["hit"]),
                    "sensor_model.miss": float(octomap_cfg["miss"]),
                    "sensor_model.min": float(octomap_cfg["min"]),
                    "sensor_model.max": float(octomap_cfg["max"]),
                    "sensor_model.max_range": float(octomap_cfg["max_range"]),
                }
            ],
            remappings=[("cloud_in", "/cloud_registered_body")],
            output="screen",
        )
        nodes.append(octomap_node)

    return nodes


def generate_launch_description():
    """
    Generate the launch description for FAST-LIVO2 mapping.
    """
    package_path = get_package_share_directory("fast_livo")
    default_config_path = os.path.join(package_path, "config")
    default_rviz_config_path = os.path.join(
        package_path, "rviz_cfg", "fast_livo2.rviz"
    )

    ld = LaunchDescription()
    ld.add_action(
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use the /clock topic (rosbag playback with --clock)",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "config_path",
            default_value=default_config_path,
            description="Directory holding the yaml configs",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "config_file",
            default_value="avia.yaml",
            description="Sensor/algorithm config file",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "camera_config_file",
            default_value="camera_pinhole.yaml",
            description="Camera intrinsics config file",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "rviz", default_value="true", description="Start RViz2"
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "rviz_cfg",
            default_value=default_rviz_config_path,
            description="RViz2 config file",
        )
    )
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
