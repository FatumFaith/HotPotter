"""HotPotter 下层完整闭环一键启动（MoveIt 2 + control_node + 实机/仿真 + 可选 RViz/检测）。"""
from __future__ import annotations

import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _find_handeye() -> Path:
    for p in Path(__file__).resolve().parents:
        c = p / "calib" / "config" / "handeye.yaml"
        if c.is_file():
            return c
    for b in (Path.home() / "DDC" / "HotPotter", Path.home() / "Workspace" / "HotPotter"):
        c = b / "calib" / "config" / "handeye.yaml"
        if c.is_file():
            return c
    return Path.home() / "Workspace" / "HotPotter" / "calib" / "config" / "handeye.yaml"


def _handeye_tf(path: Path) -> list[str]:
    if not path.is_file():
        return ["--x", "0", "--y", "0", "--z", "0.03", "--qx", "0", "--qy", "0", "--qz", "0", "--qw", "1"]
    cfg = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    t, q = cfg.get("translation_mm", [0.0, 0.0, 30.0]), cfg.get("rotation_quat_xyzw", [0.0, 0.0, 0.0, 1.0])
    return ["--x", str(t[0] * 1e-3), "--y", str(t[1] * 1e-3), "--z", str(t[2] * 1e-3), "--qx", str(q[0]), "--qy", str(q[1]), "--qz", str(q[2]), "--qw", str(q[3])]


def generate_launch_description():
    moveit_pkg = get_package_share_directory("piper_x_gripper_moveit_config")
    det_pkg = get_package_share_directory("hotpotter_detector")
    handeye = _find_handeye()

    args = [
        DeclareLaunchArgument("sim", default_value="true"),
        DeclareLaunchArgument("can_iface", default_value="auto"),
        DeclareLaunchArgument("execute_real", default_value="false"),
        DeclareLaunchArgument("speed_pct", default_value="15"),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument("load_scene", default_value="true"),
        DeclareLaunchArgument("with_detector", default_value="false"),
        DeclareLaunchArgument("plan_only", default_value="false"),
        DeclareLaunchArgument("min_z_m", default_value="0.02"),
        DeclareLaunchArgument("handeye_yaml", default_value=str(handeye)),
    ]

    mc = (
        MoveItConfigsBuilder("piper_x", package_name="piper_x_gripper_moveit_config")
        .robot_description(file_path="config/piper_x.urdf.xacro")
        .robot_description_semantic(file_path="config/piper_x.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"])
        .to_moveit_configs()
    )

    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen", parameters=[mc.robot_description]),
        Node(
            package="controller_manager", executable="ros2_control_node", output="screen",
            condition=IfCondition(LaunchConfiguration("sim")),
            parameters=[mc.robot_description, str(Path(moveit_pkg) / "config" / "ros2_controllers.yaml")],
        ),
        *[
            Node(
                package="controller_manager", executable="spawner", output="screen",
                arguments=[c, "--controller-manager", "/controller_manager"],
                condition=IfCondition(LaunchConfiguration("sim")),
            )
            for c in ("joint_state_broadcaster", "arm_controller", "gripper_controller")
        ],
        Node(
            package="hotpotter_arm", executable="piper_x_bridge", name="piper_x_bridge", output="screen",
            condition=UnlessCondition(LaunchConfiguration("sim")),
            parameters=[{
                "can_iface": LaunchConfiguration("can_iface"),
                "execute_real": LaunchConfiguration("execute_real"),
                "speed_pct": LaunchConfiguration("speed_pct"),
            }],
        ),
        Node(
            package="moveit_ros_move_group", executable="move_group", output="screen",
            parameters=[
                mc.to_dict(),
                {
                    "publish_robot_description_semantic": True,
                    "start_state_max_bounds_error": 0.35,
                    "ompl.start_state_max_bounds_error": 0.35,
                },
            ],
        ),
        Node(
            package="tf2_ros", executable="static_transform_publisher", name="flange_to_camera_tf",
            arguments=[*_handeye_tf(handeye), "--frame-id", "flange_link", "--child-frame-id", "camera_color_optical_frame"],
        ),
        Node(
            package="hotpotter_control", executable="control_node", name="control_node", output="screen",
            parameters=[{
                "handeye_yaml": LaunchConfiguration("handeye_yaml"),
                "min_z_m": LaunchConfiguration("min_z_m"),
                "plan_only": LaunchConfiguration("plan_only"),
                "load_scene": LaunchConfiguration("load_scene"),
            }],
        ),
        Node(
            package="hotpotter_detector", executable="detector_node", name="detector_node", output="screen",
            condition=IfCondition(LaunchConfiguration("with_detector")),
            parameters=[{"tags_config": os.path.join(det_pkg, "config", "tags.yaml"), "mode": "on_demand", "publish_tf": True, "publish_result": True}],
        ),
        Node(
            package="rviz2", executable="rviz2", name="rviz2", output="screen",
            condition=IfCondition(LaunchConfiguration("use_rviz")),
            arguments=["-d", str(Path(moveit_pkg) / "config" / "moveit.rviz")],
            parameters=[mc.robot_description, mc.robot_description_semantic, mc.robot_description_kinematics, mc.planning_pipelines, mc.joint_limits],
        ),
    ]
    return LaunchDescription(args + nodes)
