#!/usr/bin/env python3
"""HotPotter 控制与手眼坐标变换节点（遵守 R1 / R3 / R4 铁律）。

服务（瞬时 / 开关 / 急停）：
  /control/transform          hotpotter_msgs/srv/Transform     相机系 -> 基座系（按 stamp 查历史缓冲）
  /control/gripper            hotpotter_msgs/srv/GripperCmd    夹爪开合（不含机械臂移动）
  /control/stop               std_srvs/srv/Trigger             急停：打断当前 Action 并刹停（保持使能）

动作（长时物理运动，支持 Cancel 与 Feedback）：
  /control/move_joints        hotpotter_msgs/action/MoveJoints        关节空间运动 + 到位停稳
  /control/go_home            hotpotter_msgs/action/GoHome            回零位
  /control/execute_waypoints  hotpotter_msgs/action/ExecuteWaypoints  逐点笛卡尔执行 + 软限位
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from hotpotter_msgs.action import ExecuteWaypoints, GoHome, MoveJoints
from hotpotter_msgs.srv import GripperCmd, Transform


def _quat_to_rot(q) -> np.ndarray:
    x, y, z, w = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def _rot_to_quat(R: np.ndarray) -> tuple[float, float, float, float]:
    m00, m01, m02 = float(R[0, 0]), float(R[0, 1]), float(R[0, 2])
    m10, m11, m12 = float(R[1, 0]), float(R[1, 1]), float(R[1, 2])
    m20, m21, m22 = float(R[2, 0]), float(R[2, 1]), float(R[2, 2])
    tr = m00 + m11 + m22
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w, x, y, z = 0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        w, x, y, z = (m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        w, x, y, z = (m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
        w, x, y, z = (m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s
    n = math.sqrt(x * x + y * y + z * z + w * w)
    return (x / n, y / n, z / n, w / n)


def _make_T(pos, quat_xyzw) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = _quat_to_rot(quat_xyzw)
    T[:3, 3] = [float(pos[0]), float(pos[1]), float(pos[2])]
    return T


def _pose_to_T(pose) -> np.ndarray:
    p, q = pose.position, pose.orientation
    return _make_T((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


def _T_to_pose_stamped(T: np.ndarray, frame_id: str, stamp) -> PoseStamped:
    msg = PoseStamped()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.pose.position.x = float(T[0, 3])
    msg.pose.position.y = float(T[1, 3])
    msg.pose.position.z = float(T[2, 3])
    qx, qy, qz, qw = _rot_to_quat(T[:3, :3])
    msg.pose.orientation.x = qx
    msg.pose.orientation.y = qy
    msg.pose.orientation.z = qz
    msg.pose.orientation.w = qw
    return msg


def _rot_err_deg(R1: np.ndarray, R2: np.ndarray) -> float:
    c = (float(np.trace(R1.T @ R2)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def _stamp_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class ControlNode(Node):
    def __init__(self) -> None:
        super().__init__("control_node")

        default_he = str(Path.home() / "Workspace" / "HotPotter" / "calib" / "config" / "handeye.yaml")
        self.declare_parameter("handeye_yaml", default_he)
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("joint_buffer_s", 35.0)
        self.declare_parameter("max_stamp_gap_s", 0.5)
        self.declare_parameter("max_speed_ratio", 0.5)
        self.declare_parameter("default_speed_ratio", 0.3)
        self.declare_parameter("default_settle_s", 0.8)
        self.declare_parameter("arrive_tol_mm", 3.0)
        self.declare_parameter("arrive_tol_deg", 1.5)
        self.declare_parameter("joint_tol_deg", 1.5)
        self.declare_parameter("home_joints_rad", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter("tcp_offset_xyz_m", [0.0, 0.0, 0.0])
        self.declare_parameter("min_z_m", 0.02)
        self.declare_parameter("max_radius_m", 0.62)
        self.declare_parameter("gripper_max_width_m", 0.08)
        self.declare_parameter("gripper_default_effort", 0.6)
        self.declare_parameter("gripper_wait_s", 0.8)

        self.handeye_path = Path(str(self.get_parameter("handeye_yaml").value))
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.joint_buffer_s = float(self.get_parameter("joint_buffer_s").value)
        self.max_stamp_gap_s = float(self.get_parameter("max_stamp_gap_s").value)
        self.max_speed_ratio = min(max(float(self.get_parameter("max_speed_ratio").value), 0.05), 0.5)
        self.default_speed_ratio = min(float(self.get_parameter("default_speed_ratio").value), self.max_speed_ratio)
        self.default_settle_s = float(self.get_parameter("default_settle_s").value)
        self.arrive_tol_mm = float(self.get_parameter("arrive_tol_mm").value)
        self.arrive_tol_deg = float(self.get_parameter("arrive_tol_deg").value)
        self.joint_tol_deg = float(self.get_parameter("joint_tol_deg").value)
        self.home_joints_rad = [float(v) for v in self.get_parameter("home_joints_rad").value]
        tcp_xyz = [float(v) for v in self.get_parameter("tcp_offset_xyz_m").value]
        self.T_flange_tcp = _make_T(tcp_xyz, (0.0, 0.0, 0.0, 1.0))
        self.T_tcp_flange = np.linalg.inv(self.T_flange_tcp)
        self.min_z_m = float(self.get_parameter("min_z_m").value)
        self.max_radius_m = float(self.get_parameter("max_radius_m").value)
        self.gripper_max_width_m = float(self.get_parameter("gripper_max_width_m").value)
        self.gripper_default_effort = float(self.get_parameter("gripper_default_effort").value)
        self.gripper_wait_s = float(self.get_parameter("gripper_wait_s").value)

        self.T_flange_cam = self._load_handeye(self.handeye_path)

        self._lock = threading.Lock()
        self._motion_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._flange_buf: deque[tuple[float, np.ndarray]] = deque(maxlen=4000)
        self._latest_flange: tuple[float, np.ndarray] | None = None
        self._latest_joints: tuple[float, list[float]] | None = None

        group = ReentrantCallbackGroup()
        self.create_subscription(PoseStamped, "/arm/flange_pose", self._on_flange, 20, callback_group=group)
        self.create_subscription(JointState, "/arm/joint_states", self._on_joints, 20, callback_group=group)

        self.cmd_joints_pub = self.create_publisher(JointState, "/arm/cmd_joints", 10)
        self.cmd_pose_pub = self.create_publisher(PoseStamped, "/arm/cmd_end_pose", 10)
        self.arm_gripper_cli = self.create_client(GripperCmd, "/arm/cmd_gripper", callback_group=group)
        self.arm_stop_cli = self.create_client(Trigger, "/arm/stop", callback_group=group)

        # Services
        self.create_service(Transform, "/control/transform", self._on_transform, callback_group=group)
        self.create_service(GripperCmd, "/control/gripper", self._on_gripper, callback_group=group)
        self.create_service(Trigger, "/control/stop", self._on_stop, callback_group=group)

        # Actions
        self._move_joints_as = ActionServer(
            self, MoveJoints, "/control/move_joints",
            execute_callback=self._exec_move_joints,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=group,
        )
        self._go_home_as = ActionServer(
            self, GoHome, "/control/go_home",
            execute_callback=self._exec_go_home,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=group,
        )
        self._waypoints_as = ActionServer(
            self, ExecuteWaypoints, "/control/execute_waypoints",
            execute_callback=self._exec_waypoints,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=group,
        )

        self.get_logger().info(
            f"control_node 就绪：handeye={self.handeye_path}，"
            f"max_speed={self.max_speed_ratio}，min_z={self.min_z_m*1000:.0f}mm，buf={self.joint_buffer_s:.0f}s"
        )

    # ------------------------------------------------------------------
    def _load_handeye(self, path: Path) -> np.ndarray | None:
        if not path.is_file():
            self.get_logger().warn(f"handeye.yaml 不存在：{path}（/control/transform 将报错）")
            return None
        cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
        t_mm = cfg["translation_mm"]
        q = cfg["rotation_quat_xyzw"]
        T = _make_T((t_mm[0] * 1e-3, t_mm[1] * 1e-3, t_mm[2] * 1e-3), q)
        self.get_logger().info(f"已加载 handeye.yaml：xyz_mm={t_mm}, quat={q}")
        return T

    def _clamp_speed(self, ratio: float) -> float:
        if not math.isfinite(ratio) or ratio <= 0.0:
            return self.default_speed_ratio
        return min(max(float(ratio), 0.05), self.max_speed_ratio)

    def _on_flange(self, msg: PoseStamped) -> None:
        stamp = _stamp_sec(msg.header.stamp)
        T = _pose_to_T(msg.pose)
        with self._lock:
            self._latest_flange = (stamp, T)
            self._flange_buf.append((stamp, T))
            cutoff = stamp - self.joint_buffer_s
            while len(self._flange_buf) > 2 and self._flange_buf[0][0] < cutoff:
                self._flange_buf.popleft()

    def _on_joints(self, msg: JointState) -> None:
        if len(msg.position) < 6:
            return
        stamp = _stamp_sec(msg.header.stamp)
        with self._lock:
            self._latest_joints = (stamp, [float(v) for v in msg.position[:6]])

    def _lookup_flange(self, target_stamp: float) -> tuple[np.ndarray | None, str]:
        with self._lock:
            buf = list(self._flange_buf)
        if not buf:
            return None, "法兰位姿缓冲为空（arm_node 未运行？）"
        nearest = min(buf, key=lambda item: abs(item[0] - target_stamp))
        gap = abs(nearest[0] - target_stamp)
        if gap > self.max_stamp_gap_s:
            return None, (
                f"缓冲中无匹配法兰位姿：目标 {target_stamp:.3f}，"
                f"最近 {nearest[0]:.3f}（差 {gap*1000:.0f} ms > {self.max_stamp_gap_s*1000:.0f} ms）"
            )
        return nearest[1], ""

    def _transform_cam_to_base(self, pose_cam: PoseStamped) -> tuple[PoseStamped | None, str]:
        if self.T_flange_cam is None:
            return None, f"未加载 handeye.yaml（{self.handeye_path}）"
        stamp = _stamp_sec(pose_cam.header.stamp)
        if stamp <= 0.0:
            return None, "R3 拒绝：camera 位姿缺少有效 header.stamp"
        T_base_flange, err = self._lookup_flange(stamp)
        if T_base_flange is None:
            return None, err
        T_cam_tag = _pose_to_T(pose_cam.pose)
        T_base_tag = T_base_flange @ self.T_flange_cam @ T_cam_tag
        return _T_to_pose_stamped(T_base_tag, self.base_frame, pose_cam.header.stamp), ""

    def _trigger_arm_stop(self) -> tuple[bool, str]:
        if not self.arm_stop_cli.service_is_ready():
            return False, "/arm/stop 服务未就绪"
        fut = self.arm_stop_cli.call_async(Trigger.Request())
        deadline = time.monotonic() + 2.0
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not fut.done():
            return False, "/arm/stop 调用超时"
        res = fut.result()
        return bool(res.success), str(res.message)

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------
    def _on_transform(self, request: Transform.Request, response: Transform.Response):
        pose_out, err = self._transform_cam_to_base(request.pose_in)
        if pose_out is None:
            response.success = False
            response.message = err
            return response
        response.success = True
        response.pose_out = pose_out
        response.message = "ok"
        return response

    def _on_gripper(self, request: GripperCmd.Request, response: GripperCmd.Response):
        if not self.arm_gripper_cli.service_is_ready():
            response.success = False
            response.message = "/arm/cmd_gripper 服务未就绪"
            return response
        req = GripperCmd.Request()
        req.width_m = min(max(float(request.width_m), 0.0), self.gripper_max_width_m)
        req.effort = float(request.effort) if request.effort > 0 else self.gripper_default_effort
        fut = self.arm_gripper_cli.call_async(req)
        deadline = time.monotonic() + 3.0
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not fut.done():
            response.success = False
            response.message = "夹爪服务超时"
            return response
        res = fut.result()
        if res.success and self.gripper_wait_s > 0:
            time.sleep(self.gripper_wait_s)
        response.success = res.success
        response.message = res.message
        return response

    def _on_stop(self, _request: Trigger.Request, response: Trigger.Response):
        self._stop_event.set()
        ok, msg = self._trigger_arm_stop()
        response.success = ok
        response.message = f"急停已触发：{msg}"
        self.get_logger().warn(response.message)
        return response

    # ------------------------------------------------------------------
    # Action Callbacks
    # ------------------------------------------------------------------
    def _on_goal(self, _goal_request):
        if self._motion_lock.locked():
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle):
        self._stop_event.set()
        return CancelResponse.ACCEPT

    def _run_joint_motion(
        self, target_rad: list[float], speed_ratio: float, settle_sec: float,
        goal_handle, feedback_cls,
    ) -> tuple[bool, bool, str]:
        """返回 (succeeded, canceled, message)。"""
        spd = self._clamp_speed(speed_ratio)
        settle = settle_sec if settle_sec > 0 else self.default_settle_s
        self._stop_event.clear()

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.position = [float(v) for v in target_rad[:6]]
        msg.effort = [spd]
        self.cmd_joints_pub.publish(msg)

        t0 = time.monotonic()
        max_wait = 25.0
        arrived_at: float | None = None

        while True:
            if goal_handle.is_cancel_requested or self._stop_event.is_set():
                self._trigger_arm_stop()
                return False, True, "运动已被取消/急停"

            elapsed = time.monotonic() - t0
            if elapsed > max_wait:
                self._trigger_arm_stop()
                return False, False, f"关节运动超时（>{max_wait:.0f}s）"

            with self._lock:
                cur = self._latest_joints
            if cur is None:
                time.sleep(0.05)
                continue

            max_err_deg = max(
                abs(math.degrees(cur[1][i] - target_rad[i])) for i in range(6)
            )
            fb = feedback_cls()
            fb.max_joint_err_deg = float(max_err_deg)
            fb.elapsed_sec = float(elapsed)
            goal_handle.publish_feedback(fb)

            if max_err_deg <= self.joint_tol_deg:
                if arrived_at is None:
                    arrived_at = time.monotonic()
                if time.monotonic() - arrived_at >= settle:
                    return True, False, f"到位并停稳（误差 {max_err_deg:.2f}°）"
            else:
                arrived_at = None
                # 周期性重发指令防丢包
                if int(elapsed * 10) % 5 == 0:
                    msg.header.stamp = self.get_clock().now().to_msg()
                    self.cmd_joints_pub.publish(msg)

            time.sleep(0.05)

    def _exec_move_joints(self, goal_handle):
        res = MoveJoints.Result()
        with self._motion_lock:
            req = goal_handle.request
            ok, canceled, msg = self._run_joint_motion(
                list(req.joints_rad), req.speed_ratio, req.settle_sec,
                goal_handle, MoveJoints.Feedback,
            )
        res.success = ok
        res.message = msg
        if canceled:
            goal_handle.canceled()
        elif ok:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return res

    def _exec_go_home(self, goal_handle):
        res = GoHome.Result()
        with self._motion_lock:
            req = goal_handle.request
            ok, canceled, msg = self._run_joint_motion(
                self.home_joints_rad, req.speed_ratio, 0.3,
                goal_handle, GoHome.Feedback,
            )
        res.success = ok
        res.message = msg
        if canceled:
            goal_handle.canceled()
        elif ok:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return res

    def _exec_waypoints(self, goal_handle):
        res = ExecuteWaypoints.Result()
        with self._motion_lock:
            req = goal_handle.request
            if not req.waypoints:
                res.success = False
                res.message = "途径点列表为空"
                goal_handle.abort()
                return res

            frame = (req.frame or "base").strip().lower()
            resolved: list[PoseStamped] = []
            for wp in req.waypoints:
                if frame == "camera":
                    if _stamp_sec(wp.header.stamp) <= 0.0:
                        wp.header.stamp = req.header.stamp
                    p_base, err = self._transform_cam_to_base(wp)
                    if p_base is None:
                        res.success = False
                        res.message = f"途径点转换失败：{err}"
                        goal_handle.abort()
                        return res
                    resolved.append(p_base)
                elif frame == "base":
                    p_base = PoseStamped()
                    p_base.header = wp.header
                    p_base.header.frame_id = self.base_frame
                    p_base.pose = wp.pose
                    resolved.append(p_base)
                else:
                    res.success = False
                    res.message = f"不支持的 frame={req.frame}"
                    goal_handle.abort()
                    return res

            # 安全软限位检查（全部通过才开始动）
            for idx, p in enumerate(resolved):
                x, y, z = p.pose.position.x, p.pose.position.y, p.pose.position.z
                r = math.sqrt(x * x + y * y + z * z)
                if z < self.min_z_m:
                    res.success = False
                    res.message = f"途径点 #{idx} Z={z*1000:.1f}mm 低于软限位 {self.min_z_m*1000:.1f}mm"
                    goal_handle.abort()
                    return res
                if r > self.max_radius_m:
                    res.success = False
                    res.message = f"途径点 #{idx} 距基座 {r*1000:.1f}mm 超出工作空间 {self.max_radius_m*1000:.1f}mm"
                    goal_handle.abort()
                    return res

            res.resolved_base = resolved
            spd = self._clamp_speed(req.speed_ratio)
            self._stop_event.clear()

            total = len(resolved)
            for idx, wp in enumerate(resolved):
                # TCP -> 法兰目标位姿
                T_base_tcp = _pose_to_T(wp.pose)
                T_base_flange_goal = T_base_tcp @ self.T_tcp_flange
                cmd = _T_to_pose_stamped(
                    T_base_flange_goal, f"speed:{spd:.3f}", self.get_clock().now().to_msg()
                )
                self.cmd_pose_pub.publish(cmd)

                t0 = time.monotonic()
                max_wait = 20.0
                while True:
                    if goal_handle.is_cancel_requested or self._stop_event.is_set():
                        self._trigger_arm_stop()
                        res.success = False
                        res.message = f"途径点 #{idx}/{total} 被取消/急停"
                        goal_handle.canceled()
                        return res

                    elapsed = time.monotonic() - t0
                    if elapsed > max_wait:
                        self._trigger_arm_stop()
                        res.success = False
                        res.message = f"途径点 #{idx}/{total} 运动超时"
                        goal_handle.abort()
                        return res

                    with self._lock:
                        cur = self._latest_flange
                    if cur is None:
                        time.sleep(0.05)
                        continue

                    dist_mm = float(np.linalg.norm(cur[1][:3, 3] - T_base_flange_goal[:3, 3]) * 1000.0)
                    rot_deg = _rot_err_deg(cur[1][:3, :3], T_base_flange_goal[:3, :3])

                    fb = ExecuteWaypoints.Feedback()
                    fb.current_index = idx
                    fb.total = total
                    fb.dist_mm = dist_mm
                    goal_handle.publish_feedback(fb)

                    if dist_mm <= self.arrive_tol_mm and rot_deg <= self.arrive_tol_deg:
                        break
                    time.sleep(0.05)

            res.success = True
            res.message = f"全部 {total} 个途径点执行完成"
            goal_handle.succeed()
            return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ControlNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
