"""HotPotter 底层全链路启动：arm_node + detector_node + control_node。

默认 allow_motion:=false（安全只读模式，可测 /control/transform 与 /detector/detect）；
实机联调动臂时显式传入 allow_motion:=true。
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    det_share = get_package_share_directory("hotpotter_detector")
    default_tags_yaml = os.path.join(det_share, "config", "tags.yaml")
    default_handeye = str(Path.home() / "Workspace" / "HotPotter" / "calib" / "config" / "handeye.yaml")

    args = [
        DeclareLaunchArgument("can_iface", default_value="can1"),
        DeclareLaunchArgument("allow_motion", default_value="false"),
        DeclareLaunchArgument("handeye_yaml", default_value=default_handeye),
        DeclareLaunchArgument("tags_config", default_value=default_tags_yaml),
        DeclareLaunchArgument("confirm_frames", default_value="3"),
        DeclareLaunchArgument("max_speed_ratio", default_value="0.5"),
        DeclareLaunchArgument("min_z_m", default_value="0.02"),
    ]

    arm_node = Node(
        package="hotpotter_arm",
        executable="arm_node",
        name="arm_node",
        output="screen",
        parameters=[{
            "can_iface": LaunchConfiguration("can_iface"),
            "publish_hz": 30.0,
            "allow_motion": LaunchConfiguration("allow_motion"),
            "max_speed_ratio": LaunchConfiguration("max_speed_ratio"),
            "publish_tf": True,
        }],
    )

    detector_node = Node(
        package="hotpotter_detector",
        executable="detector_node",
        name="detector_node",
        output="screen",
        parameters=[{
            "tags_config": LaunchConfiguration("tags_config"),
            "mode": "on_demand",
            "confirm_frames": LaunchConfiguration("confirm_frames"),
            "use_depth_check": True,
            "publish_tf": True,
            "publish_result": True,
            "corner_refine": True,
        }],
    )

    control_node = Node(
        package="hotpotter_control",
        executable="control_node",
        name="control_node",
        output="screen",
        parameters=[{
            "handeye_yaml": LaunchConfiguration("handeye_yaml"),
            "max_speed_ratio": LaunchConfiguration("max_speed_ratio"),
            "min_z_m": LaunchConfiguration("min_z_m"),
        }],
    )

    return LaunchDescription(args + [arm_node, detector_node, control_node])
