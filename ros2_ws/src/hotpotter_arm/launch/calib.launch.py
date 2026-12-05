"""手眼标定一键启动：机械臂反馈 + 按需检测 + 网页控制台 + 法兰→相机哑元 TF。

启动后浏览器打开 http://<板卡IP>:8770 ，全部操作都在网页里完成。

关于哑元 TF：easy_handeye2 采样要求 TF 树连通，而相机在法兰上的真实位姿正是要标定的量，
所以先发一条假变换（默认 z=0.1 m）把链接上。它只是初值，不影响标定结果。
本工程的网页控制台不用 TF（直接按时间戳配图与位姿），这条 TF 是给
easy_handeye2 / RViz 交叉验证用的，置空即可关闭。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument("can_iface", default_value="can1"),
        DeclareLaunchArgument("image_topic", default_value="/camera/color/image_raw"),
        DeclareLaunchArgument("camera_info_topic", default_value="/camera/color/camera_info"),
        DeclareLaunchArgument("base_frame", default_value="base_link"),
        DeclareLaunchArgument("flange_frame", default_value="flange"),
        DeclareLaunchArgument("camera_frame", default_value="camera_color_optical_frame"),
        DeclareLaunchArgument("tag_family", default_value="tag25h9"),
        DeclareLaunchArgument("tag_size_m", default_value="0.0234"),
        DeclareLaunchArgument("target_tag_id", default_value="2"),
        DeclareLaunchArgument("stream_fps", default_value="10.0"),
        DeclareLaunchArgument("stream_scale", default_value="0.7"),
        DeclareLaunchArgument("http_port", default_value="8770"),
        DeclareLaunchArgument("arm_publish_hz", default_value="30.0"),
        DeclareLaunchArgument("publish_dummy_tf", default_value="true"),
        DeclareLaunchArgument("dummy_z", default_value="0.1"),
    ]

    arm_node = Node(
        package="hotpotter_arm",
        executable="arm_node",
        name="arm_node",
        output="screen",
        parameters=[{
            "can_iface": LaunchConfiguration("can_iface"),
            "base_frame": LaunchConfiguration("base_frame"),
            "flange_frame": LaunchConfiguration("flange_frame"),
            "publish_hz": LaunchConfiguration("arm_publish_hz"),
            "publish_tf": True,
        }],
    )

    detector_node = Node(
        package="hotpotter_detector",
        executable="detector_node",
        name="detector_node",
        output="screen",
        parameters=[{
            "image_topic": LaunchConfiguration("image_topic"),
            "camera_info_topic": LaunchConfiguration("camera_info_topic"),
            "tag_family": LaunchConfiguration("tag_family"),
            "tag_size_m": LaunchConfiguration("tag_size_m"),
            "mode": "on_demand",
            "confirm_frames": 1,
            "min_decision_margin": 15.0,
            "publish_result": False,
            "publish_tf": True,
            "corner_refine": True,
        }],
    )

    calib_web = Node(
        package="hotpotter_calib_web",
        executable="calib_web",
        name="calib_web",
        output="screen",
        parameters=[{
            "image_topic": LaunchConfiguration("image_topic"),
            "target_tag_id": LaunchConfiguration("target_tag_id"),
            "http_port": LaunchConfiguration("http_port"),
            "stream_fps": LaunchConfiguration("stream_fps"),
            "stream_scale": LaunchConfiguration("stream_scale"),
        }],
    )

    dummy_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="flange_to_camera_dummy",
        condition=IfCondition(LaunchConfiguration("publish_dummy_tf")),
        arguments=[
            "--x", "0", "--y", "0", "--z", LaunchConfiguration("dummy_z"),
            "--qx", "0", "--qy", "0", "--qz", "0", "--qw", "1",
            "--frame-id", LaunchConfiguration("flange_frame"),
            "--child-frame-id", LaunchConfiguration("camera_frame"),
        ],
    )

    return LaunchDescription(args + [arm_node, detector_node, calib_web, dummy_tf])
