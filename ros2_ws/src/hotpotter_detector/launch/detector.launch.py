"""生产模式启动 AprilTag 检测节点（M1 完整版）。

默认按需检测（on_demand）+ 连续 3 帧确认融合（confirm_frames=3）+ 深度交叉校验，
空闲 CPU ≈ 0，由上游调用 /detector/detect 触发。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("hotpotter_detector")
    default_tags_yaml = os.path.join(pkg_share, "config", "tags.yaml")

    args = [
        DeclareLaunchArgument("image_topic", default_value="/camera/color/image_raw"),
        DeclareLaunchArgument("camera_info_topic", default_value="/camera/color/camera_info"),
        DeclareLaunchArgument("depth_topic", default_value="/camera/depth/image_raw"),
        DeclareLaunchArgument("tags_config", default_value=default_tags_yaml),
        DeclareLaunchArgument("tag_family", default_value="tag25h9"),
        DeclareLaunchArgument("tag_size_m", default_value="0.0234"),
        DeclareLaunchArgument("mode", default_value="on_demand"),
        DeclareLaunchArgument("confirm_frames", default_value="3"),
        DeclareLaunchArgument("min_decision_margin", default_value="20.0"),
        DeclareLaunchArgument("max_reproj_err_px", default_value="2.0"),
        DeclareLaunchArgument("use_depth_check", default_value="true"),
        DeclareLaunchArgument("publish_tf", default_value="true"),
        DeclareLaunchArgument("publish_result", default_value="true"),
    ]

    detector_node = Node(
        package="hotpotter_detector",
        executable="detector_node",
        name="detector_node",
        output="screen",
        parameters=[{
            "image_topic": LaunchConfiguration("image_topic"),
            "camera_info_topic": LaunchConfiguration("camera_info_topic"),
            "depth_topic": LaunchConfiguration("depth_topic"),
            "tags_config": LaunchConfiguration("tags_config"),
            "tag_family": LaunchConfiguration("tag_family"),
            "tag_size_m": LaunchConfiguration("tag_size_m"),
            "mode": LaunchConfiguration("mode"),
            "confirm_frames": LaunchConfiguration("confirm_frames"),
            "min_decision_margin": LaunchConfiguration("min_decision_margin"),
            "max_reproj_err_px": LaunchConfiguration("max_reproj_err_px"),
            "use_depth_check": LaunchConfiguration("use_depth_check"),
            "publish_tf": LaunchConfiguration("publish_tf"),
            "publish_result": LaunchConfiguration("publish_result"),
            "corner_refine": True,
        }],
    )

    return LaunchDescription(args + [detector_node])
