#!/usr/bin/env python3
"""PiPER-X CAN 桥接节点（独占 CAN 连接）。

发布：
  /arm/joint_states   sensor_msgs/JointState   6 关节角（rad）
  /arm/flange_pose    geometry_msgs/PoseStamped 法兰在 base_link 下的位姿
  /arm/gripper_state  sensor_msgs/JointState   夹爪开口（m）+ 力矩
  TF: base_link -> flange                       （publish_tf=true 时）

底层控制入口（仅当 allow_motion=true 时生效，供 control 节点调用）：
  订阅 /arm/cmd_joints    sensor_msgs/JointState     position[0..5] (rad), effort[0]=speed_ratio
  订阅 /arm/cmd_end_pose  geometry_msgs/PoseStamped  末端法兰目标位姿（frame_id 可带 speed:<ratio>）
  服务 /arm/cmd_gripper   hotpotter_msgs/GripperCmd  夹爪开合
  服务 /arm/stop          std_srvs/Trigger           原地刹停（保持使能不掉臂）
  服务 /arm/enable        std_srvs/SetBool           显式使能/失能

安全约定：
  默认 allow_motion=false（只读模式，适合标定）；生产模式由 control.launch.py 开启。

单位与约定（来自 piper_sdk，实测于固件 S-V1.9-1）：
  关节     joint_1..6     单位 0.001°   -> rad
  末端位置 X/Y/Z          单位 µm        -> m
  末端姿态 RX/RY/RZ       单位 0.001°   -> rad，外旋 XYZ（R = Rz·Ry·Rx）
  夹爪     grippers_angle 单位 µm        -> m
"""

from __future__ import annotations

import math
import threading

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster

from hotpotter_msgs.srv import GripperCmd
from piper_sdk import C_PiperInterface_V2

DEG1000_TO_RAD = math.pi / 180.0 / 1000.0
RAD_TO_DEG1000 = 180.0 * 1000.0 / math.pi
UM_TO_M = 1e-6
M_TO_UM = 1e6

DEFAULT_JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]


def _qmul(a, b):
    """四元数乘法 (x, y, z, w)。"""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + bw * ax + ay * bz - az * by,
        aw * by + bw * ay + az * bx - ax * bz,
        aw * bz + bw * az + ax * by - ay * bx,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def rpy_to_quat(roll: float, pitch: float, yaw: float):
    """外旋 XYZ：R = Rz(yaw) · Ry(pitch) · Rx(roll)，与 piper_sdk 的 RX/RY/RZ 一致。"""
    qx = (math.sin(roll / 2.0), 0.0, 0.0, math.cos(roll / 2.0))
    qy = (0.0, math.sin(pitch / 2.0), 0.0, math.cos(pitch / 2.0))
    qz = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    return _qmul(qz, _qmul(qy, qx))


def quat_to_rpy(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    """四元数 (x, y, z, w) -> 外旋 XYZ 欧拉角 (roll, pitch, yaw) rad。"""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n > 1e-12:
        x, y, z, w = x / n, y / n, z / n, w / n
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class ArmNode(Node):
    def __init__(self) -> None:
        super().__init__("arm_node")

        self.declare_parameter("can_iface", "can1")
        self.declare_parameter("publish_hz", 30.0)
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("flange_frame", "flange")
        self.declare_parameter("joint_names", DEFAULT_JOINT_NAMES)
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("publish_velocity", False)
        self.declare_parameter("allow_enable", True)
        self.declare_parameter("allow_motion", False)
        self.declare_parameter("max_speed_ratio", 0.5)
        self.declare_parameter("gripper_max_width_m", 0.08)

        self.can_iface = str(self.get_parameter("can_iface").value)
        self.publish_hz = float(self.get_parameter("publish_hz").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.flange_frame = str(self.get_parameter("flange_frame").value)
        self.joint_names = list(self.get_parameter("joint_names").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.publish_velocity = bool(self.get_parameter("publish_velocity").value)
        self.allow_enable = bool(self.get_parameter("allow_enable").value)
        self.allow_motion = bool(self.get_parameter("allow_motion").value)
        self.max_speed_ratio = min(max(float(self.get_parameter("max_speed_ratio").value), 0.05), 0.5)
        self.gripper_max_width_m = float(self.get_parameter("gripper_max_width_m").value)

        if len(self.joint_names) != 6:
            raise ValueError(f"joint_names 需要 6 个，收到 {self.joint_names}")

        self._can_lock = threading.Lock()
        self._last_joints_deg1000: list[int] | None = None

        self.joint_pub = self.create_publisher(JointState, "/arm/joint_states", 10)
        self.pose_pub = self.create_publisher(PoseStamped, "/arm/flange_pose", 10)
        self.gripper_pub = self.create_publisher(JointState, "/arm/gripper_state", 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.create_service(SetBool, "/arm/enable", self._on_enable)
        self.create_service(GripperCmd, "/arm/cmd_gripper", self._on_cmd_gripper)
        self.create_service(Trigger, "/arm/stop", self._on_stop)
        self.create_subscription(JointState, "/arm/cmd_joints", self._on_cmd_joints, 10)
        self.create_subscription(PoseStamped, "/arm/cmd_end_pose", self._on_cmd_end_pose, 10)

        self.get_logger().info(f"连接 CAN {self.can_iface} ...")
        self.piper = C_PiperInterface_V2(self.can_iface)
        self.piper.ConnectPort()
        mode_str = "读写控制模式" if self.allow_motion else "只读模式"
        self.get_logger().info(
            f"已连接。{mode_str}，发布 {self.publish_hz:.0f} Hz；"
            f"TF {self.base_frame} -> {self.flange_frame}"
        )

        self._last_warn = 0.0
        self.create_timer(1.0 / max(self.publish_hz, 1.0), self._tick)

    # ------------------------------------------------------------------
    def _warn_throttled(self, msg: str) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._last_warn > 1.0:
            self._last_warn = now
            self.get_logger().warn(msg)

    def _speed_pct(self, ratio: float) -> int:
        clamped = min(max(float(ratio), 0.05), self.max_speed_ratio)
        return max(1, min(100, int(round(clamped * 100.0))))

    def _tick(self) -> None:
        try:
            with self._can_lock:
                js = self.piper.GetArmJointMsgs().joint_state
                ep = self.piper.GetArmEndPoseMsgs().end_pose
        except Exception as exc:  # 单帧失败不退出，保留上一帧状态
            self._warn_throttled(f"读取机械臂反馈失败：{exc}")
            return

        stamp = self.get_clock().now().to_msg()
        self._last_joints_deg1000 = [
            int(js.joint_1), int(js.joint_2), int(js.joint_3),
            int(js.joint_4), int(js.joint_5), int(js.joint_6),
        ]

        # 关节
        joint_msg = JointState()
        joint_msg.header.stamp = stamp
        joint_msg.name = self.joint_names
        joint_msg.position = [v * DEG1000_TO_RAD for v in self._last_joints_deg1000]
        if not self.publish_velocity:
            joint_msg.velocity = []
        else:
            try:
                with self._can_lock:
                    hs = self.piper.GetArmHighSpdInfoMsgs()
                joint_msg.velocity = [
                    hs.motor_1.motor_speed / 1000.0,
                    hs.motor_2.motor_speed / 1000.0,
                    hs.motor_3.motor_speed / 1000.0,
                    hs.motor_4.motor_speed / 1000.0,
                    hs.motor_5.motor_speed / 1000.0,
                    hs.motor_6.motor_speed / 1000.0,
                ]
            except Exception:
                joint_msg.velocity = []
        self.joint_pub.publish(joint_msg)

        # 法兰位姿
        roll = ep.RX_axis * DEG1000_TO_RAD
        pitch = ep.RY_axis * DEG1000_TO_RAD
        yaw = ep.RZ_axis * DEG1000_TO_RAD
        qx, qy, qz, qw = rpy_to_quat(roll, pitch, yaw)

        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = self.base_frame
        pose_msg.pose.position.x = ep.X_axis * UM_TO_M
        pose_msg.pose.position.y = ep.Y_axis * UM_TO_M
        pose_msg.pose.position.z = ep.Z_axis * UM_TO_M
        pose_msg.pose.orientation.x = qx
        pose_msg.pose.orientation.y = qy
        pose_msg.pose.orientation.z = qz
        pose_msg.pose.orientation.w = qw
        self.pose_pub.publish(pose_msg)

        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.base_frame
            tf.child_frame_id = self.flange_frame
            tf.transform.translation.x = pose_msg.pose.position.x
            tf.transform.translation.y = pose_msg.pose.position.y
            tf.transform.translation.z = pose_msg.pose.position.z
            tf.transform.rotation = pose_msg.pose.orientation
            self.tf_broadcaster.sendTransform(tf)

        # 夹爪
        try:
            with self._can_lock:
                gs = self.piper.GetArmGripperMsgs().gripper_state
            width_m = float(getattr(gs, "grippers_angle", 0)) * UM_TO_M
            effort = float(getattr(gs, "grippers_effort", 0))
            gripper_msg = JointState()
            gripper_msg.header.stamp = stamp
            gripper_msg.name = ["gripper"]
            gripper_msg.position = [width_m]
            gripper_msg.effort = [effort]
            self.gripper_pub.publish(gripper_msg)
        except Exception as exc:
            self._warn_throttled(f"读取夹爪失败：{exc}")

    # ------------------------------------------------------------------
    def _on_cmd_joints(self, msg: JointState) -> None:
        if not self.allow_motion:
            self._warn_throttled("allow_motion=false，忽略 /arm/cmd_joints")
            return
        if len(msg.position) < 6:
            return
        speed = msg.effort[0] if msg.effort else 0.3
        spd_pct = self._speed_pct(speed)
        j = [int(round(float(v) * RAD_TO_DEG1000)) for v in msg.position[:6]]
        try:
            with self._can_lock:
                self.piper.MotionCtrl_2(0x01, 0x01, spd_pct, 0x00)
                self.piper.JointCtrl(j[0], j[1], j[2], j[3], j[4], j[5])
        except Exception as exc:
            self._warn_throttled(f"下发 JointCtrl 失败：{exc}")

    def _on_cmd_end_pose(self, msg: PoseStamped) -> None:
        if not self.allow_motion:
            self._warn_throttled("allow_motion=false，忽略 /arm/cmd_end_pose")
            return
        speed = 0.3
        if msg.header.frame_id.startswith("speed:"):
            try:
                speed = float(msg.header.frame_id.split(":", 1)[1])
            except ValueError:
                pass
        spd_pct = self._speed_pct(speed)
        p = msg.pose.position
        q = msg.pose.orientation
        roll, pitch, yaw = quat_to_rpy(q.x, q.y, q.z, q.w)
        X = int(round(float(p.x) * M_TO_UM))
        Y = int(round(float(p.y) * M_TO_UM))
        Z = int(round(float(p.z) * M_TO_UM))
        RX = int(round(roll * RAD_TO_DEG1000))
        RY = int(round(pitch * RAD_TO_DEG1000))
        RZ = int(round(yaw * RAD_TO_DEG1000))
        try:
            with self._can_lock:
                self.piper.MotionCtrl_2(0x01, 0x00, spd_pct, 0x00)
                self.piper.EndPoseCtrl(X, Y, Z, RX, RY, RZ)
        except Exception as exc:
            self._warn_throttled(f"下发 EndPoseCtrl 失败：{exc}")

    def _on_cmd_gripper(self, request: GripperCmd.Request, response: GripperCmd.Response):
        if not self.allow_motion:
            response.success = False
            response.message = "allow_motion=false，拒绝夹爪指令"
            return response
        width_m = min(max(float(request.width_m), 0.0), self.gripper_max_width_m)
        effort_ratio = min(max(float(request.effort), 0.1), 1.0)
        angle_um = int(round(width_m * M_TO_UM))
        effort_mnm = int(round(effort_ratio * 2000.0))  # 0.2 ~ 2.0 N·m 安全范围
        try:
            with self._can_lock:
                self.piper.GripperCtrl(angle_um, effort_mnm, 0x01, 0x00)
            response.success = True
            response.message = f"夹爪指令已下发：width={width_m*1000:.1f}mm, effort={effort_ratio:.2f}"
        except Exception as exc:
            response.success = False
            response.message = f"夹爪指令失败：{exc}"
        return response

    def _on_stop(self, _request: Trigger.Request, response: Trigger.Response):
        """原地刹停：下发当前关节角锁定位置，保持使能不掉臂。"""
        if not self.allow_motion:
            response.success = True
            response.message = "只读模式，无需刹停"
            return response
        cur = self._last_joints_deg1000
        if cur is None:
            response.success = False
            response.message = "尚无关节反馈，无法锁定当前位置"
            return response
        try:
            with self._can_lock:
                self.piper.MotionCtrl_2(0x01, 0x01, 10, 0x00)
                self.piper.JointCtrl(cur[0], cur[1], cur[2], cur[3], cur[4], cur[5])
            response.success = True
            response.message = "已锁定当前关节角（保持使能）"
            self.get_logger().warn("/arm/stop 被触发：已锁定原地")
        except Exception as exc:
            response.success = False
            response.message = f"刹停失败：{exc}"
        return response

    def _on_enable(self, request: SetBool.Request, response: SetBool.Response):
        if not self.allow_enable:
            response.success = False
            response.message = "allow_enable=false，节点拒绝使能请求"
            return response
        try:
            with self._can_lock:
                if request.data:
                    self.piper.EnableArm(7)
                    response.message = "已发送使能"
                else:
                    self.piper.DisableArm(7)
                    response.message = "已发送失能"
            response.success = True
            self.get_logger().warn(f"/arm/enable 被调用：{response.message}")
        except Exception as exc:
            response.success = False
            response.message = f"调用失败：{exc}"
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArmNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
