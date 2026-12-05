#!/usr/bin/env python3
"""HotPotter 控制与手眼坐标变换节点（内部接入 MoveIt 2、32cm 火锅碰撞场景与 RViz 目标标记）。"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any

import numpy as np
import rclpy
import tf2_ros
import yaml
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, Pose as RosPose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    OrientationConstraint,
    PositionConstraint,
    RobotState,
)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from hotpotter_msgs.action import ExecuteWaypoints, GoHome, Gripper, MoveJoints
from hotpotter_msgs.srv import GripperCmd, Transform


ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
GRIPPER_JOINTS = ("gripper_joint1", "gripper_joint2")
TARGET_MARKERS_TOPIC = "/hotpotter/target_markers"
LATCHED_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=1,
    reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def _quat_to_rot(q) -> np.ndarray:
    x, y, z, w = [float(v) for v in q]
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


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


def _make_T(pos, quat) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3], T[:3, 3] = _quat_to_rot(quat), [float(v) for v in pos]
    return T


def _pose_to_T(pose) -> np.ndarray:
    p, q = pose.position, pose.orientation
    return _make_T((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


def _T_to_pose_stamped(T: np.ndarray, frame_id: str, stamp) -> PoseStamped:
    msg = PoseStamped()
    msg.header.stamp, msg.header.frame_id = stamp, frame_id
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(T[0, 3]), float(T[1, 3]), float(T[2, 3])
    qx, qy, qz, qw = _rot_to_quat(T[:3, :3])
    msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = qx, qy, qz, qw
    return msg


def _stamp_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _default_handeye_path() -> Path:
    for p in Path(__file__).resolve().parents:
        cand = p / "calib" / "config" / "handeye.yaml"
        if cand.is_file():
            return cand
    for base in (Path.home() / "DDC" / "HotPotter", Path.home() / "Workspace" / "HotPotter"):
        cand = base / "calib" / "config" / "handeye.yaml"
        if cand.is_file():
            return cand
    return Path.home() / "Workspace" / "HotPotter" / "calib" / "config" / "handeye.yaml"


def build_target_markers(targets: list[tuple[str, PoseStamped]], frame_id: str, stamp, highlighted: int | None = None) -> MarkerArray:
    arr = MarkerArray()
    arr.markers.append(Marker(action=Marker.DELETEALL, ns="hotpotter_targets", id=0))
    arr.markers[0].header.frame_id, arr.markers[0].header.stamp = frame_id, stamp
    colors = ((1.0, 0.2, 0.2), (0.2, 0.9, 0.2), (0.2, 0.5, 1.0))
    mid = 1
    for idx, (label, ps) in enumerate(targets):
        hl = highlighted is None or idx == highlighted
        p, q = ps.pose.position, ps.pose.orientation
        R = _quat_to_rot((q.x, q.y, q.z, q.w))

        sp = Marker(type=Marker.SPHERE, action=Marker.ADD, ns="hotpotter_targets", id=mid, pose=ps.pose)
        mid += 1
        sp.header.frame_id, sp.header.stamp = frame_id, stamp
        s = 0.025 if hl else 0.018
        sp.scale.x = sp.scale.y = sp.scale.z = s
        sp.color.r, sp.color.g, sp.color.b, sp.color.a = (0.1, 0.95, 0.85, 0.95) if hl else (0.9, 0.65, 0.1, 0.65)
        arr.markers.append(sp)

        for ax in range(3):
            ar = Marker(type=Marker.ARROW, action=Marker.ADD, ns="hotpotter_targets", id=mid)
            mid += 1
            ar.header.frame_id, ar.header.stamp = frame_id, stamp
            ar.points = [
                Point(x=float(p.x), y=float(p.y), z=float(p.z)),
                Point(x=float(p.x) + float(R[0, ax]) * 0.055, y=float(p.y) + float(R[1, ax]) * 0.055, z=float(p.z) + float(R[2, ax]) * 0.055),
            ]
            ar.scale.x, ar.scale.y, ar.scale.z = 0.005, 0.010, 0.012
            ar.color.r, ar.color.g, ar.color.b, ar.color.a = (*colors[ax], 0.95 if hl else 0.55)
            arr.markers.append(ar)

        tx = Marker(type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, ns="hotpotter_targets", id=mid, text=label)
        mid += 1
        tx.header.frame_id, tx.header.stamp = frame_id, stamp
        tx.pose.position.x, tx.pose.position.y, tx.pose.position.z, tx.pose.orientation.w = float(p.x), float(p.y), float(p.z) + 0.038, 1.0
        tx.scale.z = 0.024
        tx.color.r = tx.color.g = tx.color.b = tx.color.a = 0.95
        arr.markers.append(tx)
    return arr


def _make_pot_and_table(frame_id: str, base_height: float, pot_xy: list[float]) -> list[CollisionObject]:
    table = CollisionObject(id="hotpotos_table", operation=CollisionObject.ADD)
    table.header.frame_id = frame_id
    tp = RosPose()
    tp.position.x, tp.position.y, tp.position.z, tp.orientation.w = 0.30, 0.0, -base_height - 0.02, 1.0
    table.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[1.20, 1.20, 0.04]))
    table.primitive_poses.append(tp)

    cx, cy = float(pot_xy[0]), float(pot_xy[1])
    r, h, depth, wall, segs = 0.16, 0.13, 0.10, 0.003, 32
    bottom = h - depth
    pot = CollisionObject(id="hotpotos_pot", operation=CollisionObject.ADD)
    pot.header.frame_id = frame_id

    def add(kind, dims, x, y, z, yaw=0.0):
        p = RosPose()
        p.position.x, p.position.y, p.position.z = x, y, z - base_height
        p.orientation.z, p.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        pot.primitives.append(SolidPrimitive(type=kind, dimensions=dims))
        pot.primitive_poses.append(p)

    add(SolidPrimitive.CYLINDER, [bottom, r], cx, cy, bottom / 2.0)
    ha = math.pi / segs
    wc, sl = r * math.cos(ha) - wall / 2.0, 2.0 * r * math.sin(ha)
    for i in range(segs):
        yaw = 2.0 * math.pi * i / segs
        add(SolidPrimitive.BOX, [wall, sl, depth], cx + wc * math.cos(yaw), cy + wc * math.sin(yaw), bottom + depth / 2.0, yaw)
    return [table, pot]


class ControlNode(Node):
    def __init__(self) -> None:
        super().__init__("control_node")
        self.declare_parameter("handeye_yaml", str(_default_handeye_path()))
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("flange_frame", "flange_link")
        self.declare_parameter("ee_link", "tcp_link")
        self.declare_parameter("max_speed_ratio", 0.5)
        self.declare_parameter("default_speed_ratio", 0.25)
        self.declare_parameter("home_joints_rad", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter("min_z_m", 0.02)
        self.declare_parameter("max_radius_m", 0.62)
        self.declare_parameter("gripper_max_width_m", 0.08)
        self.declare_parameter("plan_only", False)
        self.declare_parameter("use_cartesian", False)
        self.declare_parameter("pos_tol_m", 0.010)
        self.declare_parameter("ori_tol_rad", 0.15)
        self.declare_parameter("load_scene", True)
        self.declare_parameter("base_height_m", 0.18)
        self.declare_parameter("pot_xy", [0.36, 0.12])

        self.handeye_path = Path(str(self.get_parameter("handeye_yaml").value))
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.flange_frame = str(self.get_parameter("flange_frame").value)
        self.ee_link = str(self.get_parameter("ee_link").value)
        self.max_speed = min(max(float(self.get_parameter("max_speed_ratio").value), 0.05), 0.5)
        self.default_speed = min(float(self.get_parameter("default_speed_ratio").value), self.max_speed)
        self.home_joints = [float(v) for v in self.get_parameter("home_joints_rad").value]
        self.min_z_m = float(self.get_parameter("min_z_m").value)
        self.max_radius_m = float(self.get_parameter("max_radius_m").value)
        self.gripper_max_w = float(self.get_parameter("gripper_max_width_m").value)
        self.plan_only = bool(self.get_parameter("plan_only").value)
        self.use_cartesian = bool(self.get_parameter("use_cartesian").value)
        self.pos_tol_m = float(self.get_parameter("pos_tol_m").value)
        self.ori_tol_rad = float(self.get_parameter("ori_tol_rad").value)
        self.T_flange_cam = self._load_handeye(self.handeye_path)

        self._lock = threading.Lock()
        self._motion_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._active_goal: Any = None
        self._flange_buf: deque[tuple[float, np.ndarray]] = deque(maxlen=4000)
        self._latest_joints: list[float] | None = None
        self._gripper_width_m: float = 0.0

        cb = ReentrantCallbackGroup()
        self.create_subscription(PoseStamped, "/arm/flange_pose", self._on_flange, 20, callback_group=cb)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 20, callback_group=cb)
        self.create_subscription(JointState, "/arm/joint_states", self._on_joints, 20, callback_group=cb)

        self._tf_buf = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buf, self)
        self._marker_pub = self.create_publisher(MarkerArray, TARGET_MARKERS_TOPIC, LATCHED_QOS)

        self._move_ac = ActionClient(self, MoveGroup, "/move_action", callback_group=cb)
        self._exec_ac = ActionClient(self, ExecuteTrajectory, "/execute_trajectory", callback_group=cb)
        self._grip_ctrl_ac = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory", callback_group=cb)
        self._cart_cli = self.create_client(GetCartesianPath, "/compute_cartesian_path", callback_group=cb)
        self._scene_cli = self.create_client(ApplyPlanningScene, "/apply_planning_scene", callback_group=cb)
        self._estop_cli = self.create_client(Trigger, "/arm/emergency_stop", callback_group=cb)

        self.create_service(Transform, "/control/transform", self._on_transform, callback_group=cb)
        self.create_service(GripperCmd, "/control/gripper", self._on_gripper, callback_group=cb)
        self.create_service(Trigger, "/control/stop", self._on_stop, callback_group=cb)
        for cls, name, fn in (
            (MoveJoints, "/control/move_joints", self._exec_move_joints),
            (GoHome, "/control/go_home", self._exec_go_home),
            (ExecuteWaypoints, "/control/execute_waypoints", self._exec_waypoints),
            (Gripper, "/control/gripper_action", self._exec_gripper),
        ):
            ActionServer(
                self, cls, name, execute_callback=fn,
                goal_callback=lambda _: GoalResponse.REJECT if self._motion_lock.locked() else GoalResponse.ACCEPT,
                cancel_callback=self._on_cancel, callback_group=cb,
            )

        if bool(self.get_parameter("load_scene").value):
            bh = float(self.get_parameter("base_height_m").value)
            pxy = list(self.get_parameter("pot_xy").value)
            threading.Thread(target=self._init_scene, args=(bh, pxy), daemon=True).start()

        self.get_logger().info(f"control_node (MoveIt 2) 就绪：ee_link={self.ee_link}, min_z={self.min_z_m*1000:.0f}mm")

    def _init_scene(self, base_height: float, pot_xy: list[float]) -> None:
        if not self._scene_cli.wait_for_service(timeout_sec=120.0):
            self.get_logger().warn("未找到 /apply_planning_scene，跳过场景加载")
            return
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = req.scene.robot_state.is_diff = True
        req.scene.world.collision_objects = _make_pot_and_table(self.base_frame, base_height, pot_xy)
        fut = self._scene_cli.call_async(req)
        deadline = time.monotonic() + 10.0
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if fut.done() and fut.result() and fut.result().success:
            self.get_logger().info("规划场景已加载：hotpotos_table, hotpotos_pot")

    def _load_handeye(self, path: Path) -> np.ndarray | None:
        if not path.is_file():
            return None
        cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
        t = cfg["translation_mm"]
        return _make_T((t[0] * 1e-3, t[1] * 1e-3, t[2] * 1e-3), cfg["rotation_quat_xyzw"])

    def _clamp_spd(self, r: float) -> float:
        return self.default_speed if (not math.isfinite(r) or r <= 0) else min(max(float(r), 0.05), self.max_speed)

    def _on_flange(self, msg: PoseStamped) -> None:
        t = _stamp_sec(msg.header.stamp)
        with self._lock:
            self._flange_buf.append((t, _pose_to_T(msg.pose)))
            while len(self._flange_buf) > 2 and self._flange_buf[0][0] < t - 35.0:
                self._flange_buf.popleft()

    def _on_joints(self, msg: JointState) -> None:
        if len(msg.position) < 6:
            return
        vals = [float(msg.position[msg.name.index(j)]) for j in ARM_JOINTS] if all(j in msg.name for j in ARM_JOINTS) else [float(v) for v in msg.position[:6]]
        gw = None
        if all(g in msg.name for g in GRIPPER_JOINTS):
            gw = abs(float(msg.position[msg.name.index(GRIPPER_JOINTS[0])])) + abs(
                float(msg.position[msg.name.index(GRIPPER_JOINTS[1])])
            )
        with self._lock:
            self._latest_joints = vals
            if gw is not None:
                self._gripper_width_m = gw

    def _lookup_flange(self, stamp: float) -> tuple[np.ndarray | None, str]:
        with self._lock:
            buf = list(self._flange_buf)
        if buf:
            nearest = min(buf, key=lambda it: abs(it[0] - stamp))
            if abs(nearest[0] - stamp) <= 0.5:
                return nearest[1], ""
            return None, f"法兰位姿时间差过大（{abs(nearest[0] - stamp)*1000:.0f}ms）"
        req_t = rclpy.time.Time(seconds=int(stamp), nanoseconds=int((stamp - int(stamp)) * 1e9))
        for cand in (self.flange_frame, "flange"):
            if self._tf_buf.can_transform(self.base_frame, cand, req_t, timeout=Duration(seconds=0.2)):
                tf = self._tf_buf.lookup_transform(self.base_frame, cand, req_t)
                t, q = tf.transform.translation, tf.transform.rotation
                return _make_T((t.x, t.y, t.z), (q.x, q.y, q.z, q.w)), ""
            if self._tf_buf.can_transform(self.base_frame, cand, rclpy.time.Time()):
                tf = self._tf_buf.lookup_transform(self.base_frame, cand, rclpy.time.Time())
                if abs(_stamp_sec(tf.header.stamp) - stamp) <= 0.5:
                    t, q = tf.transform.translation, tf.transform.rotation
                    return _make_T((t.x, t.y, t.z), (q.x, q.y, q.z, q.w)), ""
        return None, "无可用法兰位姿或 TF"

    def _cam_to_base(self, ps: PoseStamped) -> tuple[PoseStamped | None, str]:
        if self.T_flange_cam is None:
            return None, f"未加载 {self.handeye_path}"
        st = _stamp_sec(ps.header.stamp)
        if st <= 0.0:
            return None, "R3 拒绝：缺少有效 header.stamp"
        T_bf, err = self._lookup_flange(st)
        if T_bf is None:
            return None, err
        return _T_to_pose_stamped(T_bf @ self.T_flange_cam @ _pose_to_T(ps.pose), self.base_frame, ps.header.stamp), ""

    def _hw_stop(self) -> None:
        with self._lock:
            h = self._active_goal
        if h is not None:
            try:
                h.cancel_goal_async()
            except Exception:
                pass
        if self._estop_cli.service_is_ready():
            self._estop_cli.call_async(Trigger.Request())

    def _run_moveit(self, ac: ActionClient, goal: Any, timeout_s: float, label: str, gh=None, fb_cb=None) -> tuple[bool, bool, str]:
        if not ac.wait_for_server(timeout_sec=min(timeout_s, 3.0)):
            return False, False, f"{label} 未就绪"
        t0 = time.monotonic()
        sf = ac.send_goal_async(goal)
        while not sf.done():
            if time.monotonic() - t0 > 5.0:
                return False, False, f"{label} 发送超时"
            time.sleep(0.02)
        h = sf.result()
        if not h or not h.accepted:
            return False, False, f"{label} 被 MoveIt 拒绝"
        with self._lock:
            self._active_goal = h
        rf = h.get_result_async()
        try:
            while not rf.done():
                if self._stop_event.is_set() or (gh and gh.is_cancel_requested):
                    h.cancel_goal_async()
                    self._hw_stop()
                    return False, True, "已取消/急停"
                if time.monotonic() - t0 > timeout_s:
                    h.cancel_goal_async()
                    self._hw_stop()
                    return False, False, f"{label} 超时"
                if fb_cb:
                    fb_cb(time.monotonic() - t0)
                time.sleep(0.05)
            w = rf.result()
            code = int(w.result.error_code.val)
            if w.status == GoalStatus.STATUS_CANCELED:
                return False, True, "已取消"
            if w.status != GoalStatus.STATUS_SUCCEEDED or code != MoveItErrorCodes.SUCCESS:
                return False, False, f"{label} 失败（code={code}）"
            return True, False, "ok"
        finally:
            with self._lock:
                if self._active_goal is h:
                    self._active_goal = None

    def _mg_goal(self, group: str, constraints: Constraints, spd: float) -> MoveGroup.Goal:
        g = MoveGroup.Goal()
        g.request.group_name, g.request.num_planning_attempts, g.request.allowed_planning_time = group, 8, 10.0
        g.request.max_velocity_scaling_factor = g.request.max_acceleration_scaling_factor = spd
        g.request.goal_constraints, g.planning_options.plan_only = [constraints], self.plan_only
        # 允许起始关节轻微越界自动拉回合法限位（避免 J2<0 / J3>0 触发 MoveIt 拒规划）
        with self._lock:
            cur = list(self._latest_joints) if self._latest_joints else None
        if cur is not None and group == "arm":
            limits = [(-2.60, 2.60), (0.01, 3.12), (-2.95, -0.01), (-1.80, 1.80), (-1.20, 1.20), (-3.10, 3.10)]
            clamped = [min(max(q, lo), hi) for q, (lo, hi) in zip(cur, limits)]
            if any(abs(a - b) > 1e-4 for a, b in zip(cur, clamped)):
                rs = RobotState()
                rs.is_diff = True
                rs.joint_state.name = list(ARM_JOINTS)
                rs.joint_state.position = clamped
                g.request.start_state = rs
        return g

    # ---- Services ----
    def _on_transform(self, req: Transform.Request, res: Transform.Response):
        p, err = self._cam_to_base(req.pose_in)
        res.success, res.message = (p is not None), ("ok" if p else err)
        if p:
            res.pose_out = p
        return res

    def _run_gripper_direct(self, width_m: float, timeout_s: float = 10.0, gh=None, fb_cb=None) -> tuple[bool, bool, str]:
        """直接下发给 /gripper_controller/follow_joint_trajectory，绕过 MoveIt OMPL 采样超时。"""
        w = min(max(float(width_m), 0.0), self.gripper_max_w)
        if not self._grip_ctrl_ac.wait_for_server(timeout_sec=min(timeout_s, 3.0)):
            return False, False, "/gripper_controller 未就绪"
        traj = JointTrajectory()
        traj.joint_names = list(GRIPPER_JOINTS)
        pt = JointTrajectoryPoint()
        pt.positions = [w / 2.0, -w / 2.0]
        pt.time_from_start.sec = 0
        pt.time_from_start.nanosec = 500_000_000
        traj.points = [pt]

        goal = FollowJointTrajectory.Goal(trajectory=traj)
        t0 = time.monotonic()
        sf = self._grip_ctrl_ac.send_goal_async(goal)
        while not sf.done():
            if time.monotonic() - t0 > 3.0:
                return False, False, "夹爪目标发送超时"
            time.sleep(0.02)
        h = sf.result()
        if not h or not h.accepted:
            return False, False, "夹爪目标被拒绝（检查 execute_real 或急停状态）"
        rf = h.get_result_async()
        while not rf.done():
            if self._stop_event.is_set() or (gh and gh.is_cancel_requested):
                h.cancel_goal_async()
                return False, True, "已取消/急停"
            if time.monotonic() - t0 > timeout_s:
                h.cancel_goal_async()
                return False, False, "夹爪执行超时"
            if fb_cb:
                fb_cb(time.monotonic() - t0)
            time.sleep(0.05)
        wres = rf.result()
        if wres.status == GoalStatus.STATUS_CANCELED:
            return False, True, "已取消"
        if wres.status != GoalStatus.STATUS_SUCCEEDED or wres.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            return False, False, f"夹爪控制器失败：{wres.result.error_string or wres.result.error_code}"
        return True, False, "ok"

    def _on_gripper(self, req: GripperCmd.Request, res: GripperCmd.Response):
        w = min(max(float(req.width_m), 0.0), self.gripper_max_w)
        self._stop_event.clear()
        ok, _, msg = self._run_gripper_direct(w, 10.0)
        res.success, res.message = ok, f"夹爪 {w*1000:.1f}mm: {msg}"
        return res

    def _exec_gripper(self, gh):
        res = Gripper.Result()
        with self._motion_lock:
            w = min(max(float(gh.request.width_m), 0.0), self.gripper_max_w)
            self._stop_event.clear()

            def publish_fb(elapsed: float) -> None:
                with self._lock:
                    cw = self._gripper_width_m
                gh.publish_feedback(Gripper.Feedback(current_width_m=float(cw), elapsed_sec=float(elapsed)))

            ok, canceled, msg = self._run_gripper_direct(w, 10.0, gh=gh, fb_cb=publish_fb)
            with self._lock:
                res.actual_width_m = float(self._gripper_width_m)
            res.success = ok
            res.message = f"夹爪 {w*1000:.1f}mm: {msg}"
            if canceled:
                gh.canceled()
            elif ok:
                gh.succeed()
            else:
                gh.abort()
            return res

    def _on_stop(self, _req: Trigger.Request, res: Trigger.Response):
        self._stop_event.set()
        self._hw_stop()
        res.success, res.message = True, "急停已触发"
        return res

    def _on_cancel(self, _gh):
        self._stop_event.set()
        self._hw_stop()
        return CancelResponse.ACCEPT

    # ---- Actions ----
    def _run_joints(self, target: list[float], spd_r: float, gh, fb_cls) -> tuple[bool, bool, str]:
        self._stop_event.clear()
        c = Constraints()
        for n, v in zip(ARM_JOINTS, target[:6]):
            c.joint_constraints.append(JointConstraint(joint_name=n, position=float(v), tolerance_above=0.01, tolerance_below=0.01, weight=1.0))

        def fb(elapsed: float):
            with self._lock:
                cur = self._latest_joints
            err = max(abs(math.degrees(cur[i] - target[i])) for i in range(6)) if cur else 0.0
            gh.publish_feedback(fb_cls(max_joint_err_deg=float(err), elapsed_sec=float(elapsed)))

        return self._run_moveit(self._move_ac, self._mg_goal("arm", c, self._clamp_spd(spd_r)), 25.0, "move_joints", gh, fb)

    def _exec_move_joints(self, gh):
        res = MoveJoints.Result()
        with self._motion_lock:
            ok, canceled, msg = self._run_joints(list(gh.request.joints_rad), gh.request.speed_ratio, gh, MoveJoints.Feedback)
        res.success, res.message = ok, msg
        (gh.canceled if canceled else (gh.succeed if ok else gh.abort))()
        return res

    def _exec_go_home(self, gh):
        res = GoHome.Result()
        with self._motion_lock:
            ok, canceled, msg = self._run_joints(self.home_joints, gh.request.speed_ratio, gh, GoHome.Feedback)
        res.success, res.message = ok, msg
        (gh.canceled if canceled else (gh.succeed if ok else gh.abort))()
        return res

    def _exec_waypoints(self, gh):
        res = ExecuteWaypoints.Result()
        with self._motion_lock:
            req = gh.request
            if not req.waypoints:
                res.success, res.message = False, "途径点为空"
                gh.abort()
                return res
            frame = (req.frame or "base").strip().lower()
            resolved: list[PoseStamped] = []
            for wp in req.waypoints:
                if frame == "camera":
                    if _stamp_sec(wp.header.stamp) <= 0.0:
                        wp.header.stamp = req.header.stamp
                    p, err = self._cam_to_base(wp)
                    if p is None:
                        res.success, res.message = False, f"转换失败：{err}"
                        gh.abort()
                        return res
                    resolved.append(p)
                else:
                    p = PoseStamped(header=wp.header, pose=wp.pose)
                    p.header.frame_id = self.base_frame
                    resolved.append(p)

            for i, p in enumerate(resolved):
                x, y, z = p.pose.position.x, p.pose.position.y, p.pose.position.z
                if z < self.min_z_m or math.sqrt(x * x + y * y + z * z) > self.max_radius_m:
                    res.success, res.message = False, f"途径点 #{i} 越出安全限位（z={z:.3f}m）"
                    gh.abort()
                    return res

            res.resolved_base = resolved
            self._marker_pub.publish(build_target_markers([(f"wp_{i}", p) for i, p in enumerate(resolved)], self.base_frame, self.get_clock().now().to_msg()))
            spd = self._clamp_spd(req.speed_ratio)
            self._stop_event.clear()

            # 1. 可选笛卡尔直线规划（默认关闭，直接走 OMPL）
            if self.use_cartesian and self._cart_cli.wait_for_service(timeout_sec=2.0):
                cr = GetCartesianPath.Request(
                    group_name="arm", link_name=self.ee_link, max_step=0.01,
                    jump_threshold=0.0, avoid_collisions=True,
                    start_state=RobotState(is_diff=True), waypoints=[p.pose for p in resolved],
                )
                cr.header.frame_id, cr.header.stamp = self.base_frame, self.get_clock().now().to_msg()
                fut = self._cart_cli.call_async(cr)
                dl = time.monotonic() + 10.0
                while not fut.done() and time.monotonic() < dl:
                    time.sleep(0.02)
                if fut.done() and fut.result():
                    r = fut.result()
                    if int(r.error_code.val) == MoveItErrorCodes.SUCCESS and r.fraction >= 0.95 and r.solution.joint_trajectory.points:
                        if self.plan_only:
                            res.success, res.message = True, "笛卡尔规划成功（plan_only）"
                            gh.succeed()
                            return res
                        for pt in r.solution.joint_trajectory.points:
                            t = (pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9) / spd
                            pt.time_from_start.sec, pt.time_from_start.nanosec = int(t), int((t - int(t)) * 1e9)
                            pt.velocities = [v * spd for v in pt.velocities]
                            pt.accelerations = [a * spd * spd for a in pt.accelerations]
                        ok, canceled, msg = self._run_moveit(self._exec_ac, ExecuteTrajectory.Goal(trajectory=r.solution), 30.0, "cartesian", gh)
                        res.success, res.message = ok, f"笛卡尔执行完成（{len(resolved)} 点）" if ok else msg
                        (gh.canceled if canceled else (gh.succeed if ok else gh.abort))()
                        return res

            # 2. OMPL 逐点避障规划（放宽位置/姿态容差）
            for i, ps in enumerate(resolved):
                c = Constraints()
                pc = PositionConstraint(link_name=self.ee_link, weight=1.0)
                pc.header.frame_id = self.base_frame
                pc.constraint_region = BoundingVolume(
                    primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[self.pos_tol_m])],
                    primitive_poses=[ps.pose],
                )
                oc = OrientationConstraint(
                    link_name=self.ee_link, orientation=ps.pose.orientation,
                    absolute_x_axis_tolerance=self.ori_tol_rad,
                    absolute_y_axis_tolerance=self.ori_tol_rad,
                    absolute_z_axis_tolerance=max(self.ori_tol_rad, 0.25),
                    weight=1.0,
                )
                oc.header.frame_id = self.base_frame
                c.position_constraints.append(pc)
                c.orientation_constraints.append(oc)
                gh.publish_feedback(ExecuteWaypoints.Feedback(current_index=i, total=len(resolved), dist_mm=0.0))
                ok, canceled, msg = self._run_moveit(self._move_ac, self._mg_goal("arm", c, spd), 25.0, f"wp#{i}", gh)
                if not ok:
                    res.success, res.message = False, msg
                    (gh.canceled if canceled else gh.abort)()
                    return res

            res.success, res.message = True, f"OMPL 执行完成（{len(resolved)} 点）"
            gh.succeed()
            return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ControlNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
