#!/usr/bin/env python3
"""手眼标定网页控制台：视频流 + 按需检测 + 机械臂状态 + 一键采样/解算。

设计要点
--------
1) **检测按需触发**：一次 AprilTag 检测约 110 ms（848×530，A55），连续跑 30 fps
   会把 CPU 打满、结果还会变陈旧。所以采样时调一次 `/detector/detect` 服务，
   平时不检测。
2) **时间对齐**：相机管道有几十毫秒延迟，服务返回的检测带图像时间戳；
   本节点保留最近几秒的图像与法兰位姿，按同一时间戳取"那一帧的图 + 那一帧的位姿"。
3) 解算用 cv2.calibrateHandEye（AX=XB），误差指标是"同一靶标在基座系下应当处处相同"。

HTTP（默认 0.0.0.0:8770）：
  GET  /                控制台页面
  GET  /stream.mjpg     带叠加的 MJPEG
  GET  /api/state       当前状态
  POST /api/detect      只检测一次（用于对准，不采样）
  POST /api/capture     检测 + 记录样本
  GET  /api/samples     样本列表
  POST /api/delete?i=N  删除样本
  POST /api/solve       解算
  POST /api/save        写 handeye.yaml
  POST /api/reset       清空会话
"""

from __future__ import annotations

import json
import math
import threading
import time
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from hotpotter_msgs.msg import DetectionArray
from hotpotter_msgs.srv import Detect

CTRL_MODE_NAMES = {
    0x00: "STANDBY",
    0x01: "CAN_CTRL",
    0x02: "TEACHING",
    0x03: "ETHERNET",
    0x04: "WIFI",
    0x07: "OFFLINE_TRAJ",
}
ARM_STATUS_NAMES = {
    0x00: "NORMAL",
    0x01: "EMERGENCY_STOP",
    0x02: "NO_SOLUTION",
    0x03: "SINGULARITY",
    0x04: "TARGET_EXCEED_LIMIT",
    0x05: "JOINT_COMM_ERR",
    0x06: "JOINT_BRAKE_NOT_OPEN",
    0x07: "COLLISION",
    0x08: "TEACH_OVERSPEED",
    0x09: "JOINT_STATUS_ABNORMAL",
}

METHODS = {
    "Tsai-Lenz": cv2.CALIB_HAND_EYE_TSAI,
    "Park": cv2.CALIB_HAND_EYE_PARK,
    "Horaud": cv2.CALIB_HAND_EYE_HORAUD,
    "Andreff": cv2.CALIB_HAND_EYE_ANDREFF,
    "Daniilidis": cv2.CALIB_HAND_EYE_DANIILIDIS,
}


# ----------------------------------------------------------------------
# 几何工具
# ----------------------------------------------------------------------
def quat_to_rot(q) -> np.ndarray:
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def rot_to_quat(R: np.ndarray):
    m00, m01, m02 = float(R[0, 0]), float(R[0, 1]), float(R[0, 2])
    m10, m11, m12 = float(R[1, 0]), float(R[1, 1]), float(R[1, 2])
    m20, m21, m22 = float(R[2, 0]), float(R[2, 1]), float(R[2, 2])
    tr = m00 + m11 + m22
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2
        w, x, y, z = (m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2
        w, x, y, z = (m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2
        w, x, y, z = (m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s
    n = math.sqrt(x * x + y * y + z * z + w * w)
    return [x / n, y / n, z / n, w / n]


def make_T(pos, quat) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(quat)
    T[:3, 3] = np.asarray(pos, dtype=float)
    return T


def mat_to_rpy_deg(R: np.ndarray):
    sy = math.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    if sy > 1e-6:
        rx = math.atan2(R[2, 1], R[2, 2])
        ry = math.atan2(-R[2, 0], sy)
        rz = math.atan2(R[1, 0], R[0, 0])
    else:
        rx = math.atan2(-R[1, 2], R[1, 1])
        ry = math.atan2(-R[2, 0], sy)
        rz = 0.0
    return [math.degrees(v) for v in (rx, ry, rz)]


def rot_angle_deg(R: np.ndarray) -> float:
    c = (np.trace(R) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def solve_from_samples(samples: list[dict], method_name: str) -> tuple[np.ndarray, dict]:
    """由样本解 T_flange_cam（相机在法兰系下的位姿）。

    样本需含 flange.T（T_base_flange）与 target.T（T_cam_target）。
    """
    R_g2b, t_g2b, R_t2c, t_t2c = [], [], [], []
    for s in samples:
        T_base_flange = np.array(s["flange"]["T"])
        T_cam_tag = np.array(s["target"]["T"])
        R_g2b.append(T_base_flange[:3, :3])
        t_g2b.append(T_base_flange[:3, 3].reshape(3, 1))
        R_t2c.append(T_cam_tag[:3, :3])
        t_t2c.append(T_cam_tag[:3, 3].reshape(3, 1))

    R_c2g, t_c2g = cv2.calibrateHandEye(
        R_g2b, t_g2b, R_t2c, t_t2c, method=METHODS[method_name]
    )
    T = np.eye(4)
    T[:3, :3] = R_c2g
    T[:3, 3] = t_c2g.reshape(3)

    positions, rot_mats = [], []
    for s in samples:
        T_base_target = np.array(s["flange"]["T"]) @ T @ np.array(s["target"]["T"])
        positions.append(T_base_target[:3, 3])
        rot_mats.append(T_base_target[:3, :3])
    positions = np.array(positions)
    mean_p = positions.mean(axis=0)
    # 用 SVD 投影到 SO(3) 求平均旋转矩阵，再计算测地线旋转角离散度
    U, _, Vt = np.linalg.svd(np.sum(rot_mats, axis=0))
    R_mean = U @ Vt
    if np.linalg.det(R_mean) < 0:
        U[:, -1] *= -1.0
        R_mean = U @ Vt
    rot_errs = [rot_angle_deg(R_mean.T @ R_i) for R_i in rot_mats]
    stats = {
        "target_spread_mm": float(np.linalg.norm(positions - mean_p, axis=1).mean() * 1000.0),
        "target_spread_deg": float(np.mean(rot_errs)),
    }
    return T, stats


# ----------------------------------------------------------------------
class CalibWeb(Node):
    def __init__(self) -> None:
        super().__init__("calib_web")

        self.declare_parameter("http_host", "0.0.0.0")
        self.declare_parameter("http_port", 8770)
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        self.declare_parameter("detections_topic", "/detector/result")
        self.declare_parameter("detect_service", "/detector/detect")
        self.declare_parameter("joint_states_topic", "/arm/joint_states")
        self.declare_parameter("flange_pose_topic", "/arm/flange_pose")
        self.declare_parameter("target_tag_id", 0)
        self.declare_parameter("output_yaml", "")
        self.declare_parameter("data_root", "")
        self.declare_parameter("min_samples", 12)
        self.declare_parameter("default_method", "Park")
        self.declare_parameter("stream_fps", 15.0)
        self.declare_parameter("stream_scale", 0.8)
        self.declare_parameter("detect_timeout_s", 3.0)
        self.declare_parameter("require_ids", [0, 1, 2, 3])
        self.declare_parameter("preview_detect_hz", 1.0)
        self.declare_parameter("axis_length_m", 0.02)
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")

        self.host = str(self.get_parameter("http_host").value)
        self.port = int(self.get_parameter("http_port").value)
        self.target_tag_id = int(self.get_parameter("target_tag_id").value)
        self.min_samples = int(self.get_parameter("min_samples").value)
        self.default_method = str(self.get_parameter("default_method").value)
        self.detect_timeout_s = float(self.get_parameter("detect_timeout_s").value)
        self.require_ids = [int(x) for x in self.get_parameter("require_ids").value if int(x) >= 0]
        self.preview_hz = float(self.get_parameter("preview_detect_hz").value)
        self.axis_length_m = float(self.get_parameter("axis_length_m").value)
        self._stream_period = 1.0 / max(float(self.get_parameter("stream_fps").value), 1.0)
        self._stream_scale = min(max(float(self.get_parameter("stream_scale").value), 0.3), 1.0)
        self._last_encode_t = 0.0

        root = self.get_parameter("data_root").value or ""
        self.data_root = (
            Path(root) if root else Path.home() / "Workspace" / "HotPotter" / "calib" / "data"
        )
        out = self.get_parameter("output_yaml").value or ""
        self.output_yaml = (
            Path(out)
            if out
            else Path.home() / "Workspace" / "HotPotter" / "calib" / "config" / "handeye.yaml"
        )

        self.session_dir = self.data_root / f"session_{datetime.now():%Y%m%d_%H%M%S}"
        self.samples: list[dict] = []
        self.calibration: dict | None = None
        self.last_error = ""

        self._lock = threading.Lock()
        self._preview_lock = threading.Lock()
        self._jpeg: bytes | None = None
        self._frames: deque = deque(maxlen=120)  # (stamp, jpeg bytes)
        self._frame_seq = 0
        self._joints: list[float] = []
        self._hist: deque = deque(maxlen=3000)  # (stamp, T_flange, joints)
        self._flange: dict | None = None
        self._arm_status: dict | None = None
        self._last_det: dict | None = None  # 最近一次服务调用的结果
        self._detect_calls = 0
        self._K = None
        self._stream_clients = 0

        self.bridge = CvBridge()
        group = ReentrantCallbackGroup()
        img_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.create_subscription(
            Image, str(self.get_parameter("image_topic").value), self._on_image, img_qos, callback_group=group
        )
        self.create_subscription(
            DetectionArray, str(self.get_parameter("detections_topic").value), self._on_dets,
            10, callback_group=group,
        )
        self.create_subscription(
            JointState, str(self.get_parameter("joint_states_topic").value), self._on_joints,
            10, callback_group=group,
        )
        self.create_subscription(
            PoseStamped, str(self.get_parameter("flange_pose_topic").value), self._on_flange,
            10, callback_group=group,
        )
        self.client = self.create_client(
            Detect, str(self.get_parameter("detect_service").value), callback_group=group
        )
        self.create_subscription(
            CameraInfo, str(self.get_parameter("camera_info_topic").value), self._on_info,
            10, callback_group=group,
        )
        self.create_subscription(String, "/arm/status", self._on_arm_status, 10, callback_group=group)
        self.arm_enable_cli = self.create_client(SetBool, "/arm/enable", callback_group=group)
        self.arm_recover_cli = self.create_client(Trigger, "/arm/recover", callback_group=group)
        self.arm_stop_cli = self.create_client(Trigger, "/control/stop", callback_group=group)
        self.bridge_stop_cli = self.create_client(Trigger, "/arm/stop", callback_group=group)
        if self.preview_hz > 0:
            self.create_timer(1.0 / self.preview_hz, self._preview_tick, callback_group=group)

        self.get_logger().info(f"控制台：http://{self.host}:{self.port}")
        self.get_logger().info(f"样本目录：{self.session_dir}")
        self.get_logger().info(f"输出：{self.output_yaml}")

    # ------------------------------ 回调 ------------------------------
    def _on_info(self, msg: CameraInfo) -> None:
        self._K = np.array(msg.k, dtype=np.float64).reshape(3, 3)

    def _preview_tick(self) -> None:
        """只有网页在看流时才做预览检测，非阻塞防重入。"""
        if self._stream_clients <= 0:
            return
        if not self.client.service_is_ready():
            return
        if not self._preview_lock.acquire(blocking=False):
            return
        try:
            self.detect_once()
        except Exception as exc:
            self.get_logger().warn(f"预览检测失败：{exc}", throttle_duration_sec=10.0)
        finally:
            self._preview_lock.release()

    def _on_joints(self, msg: JointState) -> None:
        if len(msg.position) >= 6:
            with self._lock:
                self._joints = [float(v) for v in msg.position[:6]]

    def _on_arm_status(self, msg: String) -> None:
        try:
            raw = json.loads(msg.data)
        except Exception:
            return
        cm = int(raw.get("ctrl_mode", 0xFF))
        ast = int(raw.get("arm_status", 0xFF))
        en = raw.get("enabled") or []
        jdeg = raw.get("joints_deg") or []
        warns = []
        if len(jdeg) >= 3:
            if jdeg[1] < 0.0:
                warns.append(f"J2={jdeg[1]:.1f}° < 0° (越限)")
            if jdeg[2] > 0.0:
                warns.append(f"J3={jdeg[2]:.1f}° > 0° (越限)")
        parsed = {
            "can": raw.get("can", ""),
            "execute_real": bool(raw.get("execute_real", False)),
            "busy": bool(raw.get("busy", False)),
            "estop": bool(raw.get("estop", False)),
            "ctrl_mode": cm,
            "ctrl_mode_name": CTRL_MODE_NAMES.get(cm, f"0x{cm:02x}"),
            "arm_status": ast,
            "arm_status_name": ARM_STATUS_NAMES.get(ast, f"0x{ast:02x}"),
            "enabled_count": sum(1 for x in en if x),
            "enabled_total": len(en) or 6,
            "gripper_mm": raw.get("gripper_mm"),
            "limit_warnings": warns,
        }
        with self._lock:
            self._arm_status = parsed

    def _call_trigger(self, cli, name: str, timeout_s: float = 3.0) -> tuple[bool, str]:
        if not cli.service_is_ready():
            return False, f"{name} 服务未就绪"
        fut = cli.call_async(Trigger.Request())
        dl = time.monotonic() + timeout_s
        while not fut.done():
            if time.monotonic() > dl:
                return False, f"{name} 超时"
            time.sleep(0.01)
        res = fut.result()
        return bool(res.success), str(res.message)

    def arm_recover(self) -> tuple[bool, str]:
        return self._call_trigger(self.arm_recover_cli, "/arm/recover", 4.0)

    def arm_enable(self, enable: bool = True) -> tuple[bool, str]:
        if not self.arm_enable_cli.service_is_ready():
            return False, "/arm/enable 服务未就绪"
        fut = self.arm_enable_cli.call_async(SetBool.Request(data=bool(enable)))
        dl = time.monotonic() + 5.0
        while not fut.done():
            if time.monotonic() > dl:
                return False, "/arm/enable 超时"
            time.sleep(0.01)
        res = fut.result()
        return bool(res.success), str(res.message)

    def arm_stop(self) -> tuple[bool, str]:
        if self.arm_stop_cli.service_is_ready():
            return self._call_trigger(self.arm_stop_cli, "/control/stop", 2.0)
        return self._call_trigger(self.bridge_stop_cli, "/arm/stop", 2.0)

    def _on_flange(self, msg: PoseStamped) -> None:
        p, q = msg.pose.position, msg.pose.orientation
        T = make_T([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        with self._lock:
            self._flange = {
                "frame": msg.header.frame_id,
                "xyz_mm": [round(float(v) * 1000.0, 2) for v in (p.x, p.y, p.z)],
                "rpy_deg": [round(v, 2) for v in mat_to_rpy_deg(T[:3, :3])],
                "T": T.tolist(),
                "stamp": stamp,
            }
            self._hist.append((stamp, T, list(self._joints)))

    def _on_dets(self, msg: DetectionArray) -> None:
        """兼容 continuous 模式；on_demand 模式下用服务结果。"""
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        with self._lock:
            self._last_det = {
                "stamp": stamp,
                "age": 0.0,
                "items": [
                    {
                        "id": int(d.id),
                        "corners": [float(v) for v in d.corners],
                        "xyz_mm": [
                            round(float(d.pose_cam.pose.position.x) * 1000.0, 2),
                            round(float(d.pose_cam.pose.position.y) * 1000.0, 2),
                            round(float(d.pose_cam.pose.position.z) * 1000.0, 2),
                        ],
                        "T": make_T(
                            [
                                d.pose_cam.pose.position.x,
                                d.pose_cam.pose.position.y,
                                d.pose_cam.pose.position.z,
                            ],
                            [
                                d.pose_cam.pose.orientation.x,
                                d.pose_cam.pose.orientation.y,
                                d.pose_cam.pose.orientation.z,
                                d.pose_cam.pose.orientation.w,
                            ],
                        ).tolist(),
                    }
                    for d in msg.detections
                ],
            }

    def _on_image(self, msg: Image) -> None:
        now = time.time()
        if self._last_encode_t and (now - self._last_encode_t) < self._stream_period:
            return
        self._last_encode_t = now
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return

        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        with self._lock:
            det = self._last_det

        y = 24
        if det:
            ids_now = {i["id"] for i in det["items"]}
            for item in det["items"]:
                is_target = item["id"] == self.target_tag_id
                color = (0, 210, 0) if is_target else (0, 170, 235)
                corners = item.get("corners") or []
                if len(corners) == 8:
                    pts = np.array(corners, dtype=np.int32).reshape(4, 2)
                    cv2.polylines(frame, [pts], True, color, 2, cv2.LINE_AA)
                if self._K is not None:
                    T = np.array(item["T"])
                    rvec, _ = cv2.Rodrigues(T[:3, :3])
                    cv2.drawFrameAxes(
                        frame, self._K, np.zeros(5), rvec, T[:3, 3], self.axis_length_m, 2
                    )
                text = f"id={item['id']}  z={item['xyz_mm'][2] / 1000.0:.3f}m"
                cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA)
                y += 22

            missing = [i for i in self.require_ids if i not in ids_now]
            if missing:
                cv2.putText(frame, f"MISSING {missing}", (10, y + 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 230), 2, cv2.LINE_AA)
        else:
            cv2.putText(frame, "no detection yet (press Detect)", (10, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (140, 140, 140), 1, cv2.LINE_AA)

        if self._stream_scale < 0.999:
            frame = cv2.resize(frame, None, fx=self._stream_scale, fy=self._stream_scale,
                               interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
        if ok:
            data = buf.tobytes()
            with self._lock:
                self._jpeg = data
                self._frame_seq += 1
                self._frames.append((stamp, data))

    # ------------------------------ 检测 ------------------------------
    def detect_once(self, require_fresh: bool = False) -> tuple[bool, str]:
        if not self.client.service_is_ready():
            return False, "检测服务未就绪（detector 没起？）"
        req = Detect.Request()
        req.min_stamp_sec = (
            max(0.0, self.get_clock().now().nanoseconds * 1e-9 - 0.15)
            if require_fresh
            else 0.0
        )
        # 拉取全部检出的 tag，便于画面叠加、多 tag 校验与离线保存
        req.want_ids = []
        req.wait_timeout_s = self.detect_timeout_s

        future = self.client.call_async(req)
        deadline = time.monotonic() + self.detect_timeout_s + 1.0
        while not future.done():
            if time.monotonic() > deadline:
                return False, "检测超时"
            time.sleep(0.01)
        res = future.result()
        self._detect_calls += 1

        stamp = float(res.detections.header.stamp.sec) + float(
            res.detections.header.stamp.nanosec
        ) * 1e-9
        items = [
            {
                "id": int(d.id),
                "corners": [float(v) for v in d.corners],
                "xyz_mm": [
                    round(float(d.pose_cam.pose.position.x) * 1000.0, 2),
                    round(float(d.pose_cam.pose.position.y) * 1000.0, 2),
                    round(float(d.pose_cam.pose.position.z) * 1000.0, 2),
                ],
                "T": make_T(
                    [
                        d.pose_cam.pose.position.x,
                        d.pose_cam.pose.position.y,
                        d.pose_cam.pose.position.z,
                    ],
                    [
                        d.pose_cam.pose.orientation.x,
                        d.pose_cam.pose.orientation.y,
                        d.pose_cam.pose.orientation.z,
                        d.pose_cam.pose.orientation.w,
                    ],
                ).tolist(),
            }
            for d in res.detections.detections
        ]
        with self._lock:
            self._last_det = {"stamp": stamp, "age": 0.0, "items": items}

        if not items:
            return False, res.message or "没检测到任何 tag"
        ids = [i["id"] for i in items]
        if self.target_tag_id not in ids:
            return False, f"仅检出 tag {ids}，缺少靶标 tag {self.target_tag_id}"
        return True, f"检出 tag {ids}（靶标 {self.target_tag_id} 就绪）"

    # ------------------------------ 采样 ------------------------------
    def capture(self) -> tuple[bool, str]:
        ok, msg = self.detect_once(require_fresh=True)
        if not ok:
            return False, msg + "；把板子摆正、靠近到 15~20 cm 再试"

        with self._lock:
            det = dict(self._last_det)
            frames = list(self._frames)
            hist = list(self._hist)
            jpeg_latest = self._jpeg

        ids_now = {i["id"] for i in det["items"]}
        missing = [i for i in self.require_ids if i not in ids_now]
        if missing:
            return False, (
                f"缺少 tag {missing}（要求同一帧同时识别 {self.require_ids}）；"
                "调整板子角度/距离，或等检测稳定后再采"
            )

        stamp = det["stamp"]
        target = next((i for i in det["items"] if i["id"] == self.target_tag_id), None)
        if target is None:
            return False, f"未检出靶标 tag {self.target_tag_id}"

        # 按检测时间戳取图像
        jpeg = jpeg_latest
        img_stamp = stamp
        if frames:
            cand = min(frames, key=lambda f: abs(f[0] - stamp))
            if abs(cand[0] - stamp) <= 0.25:
                img_stamp, jpeg = cand
        if jpeg is None:
            return False, "没有可用图像"

        # 按检测时间戳取法兰位姿（相机有几十毫秒延迟，不能用"当前"值）
        if not hist:
            return False, "机械臂位姿历史为空（arm_node 没起？）"
        nearest = min(hist, key=lambda h: abs(h[0] - stamp))
        if abs(nearest[0] - stamp) > 0.5:
            return False, f"找不到与图像时刻匹配的机械臂位姿（差 {abs(nearest[0]-stamp)*1000:.0f} ms）"

        # 停稳判定：图像时刻位姿 vs 最新位姿
        latest_T = hist[-1][1]
        d_pos = float(np.linalg.norm(latest_T[:3, 3] - nearest[1][:3, 3]) * 1000.0)
        d_rot = rot_angle_deg(latest_T[:3, :3] @ nearest[1][:3, :3].T)
        if d_pos > 2.0 or d_rot > 1.0:
            return False, f"机械臂还在动（{d_pos:.1f} mm / {d_rot:.2f}°），停稳后再采"

        flange = {
            "xyz_mm": [round(float(v) * 1000.0, 2) for v in nearest[1][:3, 3]],
            "rpy_deg": [round(v, 2) for v in mat_to_rpy_deg(nearest[1][:3, :3])],
            "T": nearest[1].tolist(),
            "stamp": nearest[0],
        }
        joints = list(nearest[2])

        idx = len(self.samples)
        self.session_dir.mkdir(parents=True, exist_ok=True)
        img_path = self.session_dir / f"{idx:03d}.jpg"
        img_path.write_bytes(jpeg)

        sample = {
            "index": idx,
            "time": datetime.now().isoformat(timespec="seconds"),
            "joints_rad": joints,
            "flange": flange,
            "target_tag_id": self.target_tag_id,
            "target": {"xyz_mm": target["xyz_mm"], "T": target["T"], "stamp": stamp},
            "all_detections": [
                {"id": i["id"], "xyz_mm": i["xyz_mm"], "T": i["T"]} for i in det["items"]
            ],
            "image": img_path.name,
            "img_stamp": img_stamp,
        }
        (self.session_dir / f"{idx:03d}.json").write_text(
            json.dumps(sample, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        self.samples.append(sample)
        self.calibration = None
        return True, f"已采样 #{idx}（共 {len(self.samples)}），图像差 {abs(img_stamp-stamp)*1000:.0f} ms"

    # ------------------------------ 解算/保存 ------------------------------
    def solve(self, method_name: str) -> tuple[bool, str]:
        if len(self.samples) < self.min_samples:
            return False, f"样本不足：{len(self.samples)}/{self.min_samples}"
        if method_name not in METHODS:
            return False, f"未知算法 {method_name}"

        T, stats = solve_from_samples(self.samples, method_name)
        self.calibration = {
            "method": method_name,
            "samples": len(self.samples),
            "T_flange_cam": T.tolist(),
            "xyz_mm": [round(float(v) * 1000.0, 2) for v in T[:3, 3]],
            "rpy_deg": [round(v, 2) for v in mat_to_rpy_deg(T[:3, :3])],
            "quat_xyzw": [round(v, 6) for v in rot_to_quat(T[:3, :3])],
            "target_spread_mm": round(stats["target_spread_mm"], 2),
            "target_spread_deg": round(stats["target_spread_deg"], 2),
        }
        return True, (
            f"解算完成：平移离散 {stats['target_spread_mm']:.2f} mm，"
            f"旋转离散 {stats['target_spread_deg']:.2f}°"
        )

    def save(self) -> tuple[bool, str]:
        if not self.calibration:
            return False, "还没有解算结果"
        c = self.calibration
        self.output_yaml.parent.mkdir(parents=True, exist_ok=True)
        text = (
            "# 由 hotpotter_calib_web 生成，请勿手改\n"
            "parent_frame: flange\n"
            "child_frame: camera_color_optical_frame\n"
            f"translation_mm: {c['xyz_mm']}\n"
            f"rotation_quat_xyzw: {c['quat_xyzw']}\n"
            "meta:\n"
            f"  method: {c['method']}\n"
            f"  samples: {c['samples']}\n"
            f"  target_tag_id: {self.target_tag_id}\n"
            f"  target_spread_mm: {c['target_spread_mm']}\n"
            f"  target_spread_deg: {c['target_spread_deg']}\n"
            f"  session: {self.session_dir.name}\n"
            f"  date: \"{datetime.now().isoformat(timespec='seconds')}\"\n"
        )
        self.output_yaml.write_text(text, encoding="utf-8")
        return True, f"已写入 {self.output_yaml}"

    # ------------------------------ 状态 ------------------------------
    def state(self) -> dict:
        with self._lock:
            det = self._last_det
            joints = list(self._joints)
            flange = dict(self._flange) if self._flange else None
            arm_status = dict(self._arm_status) if self._arm_status else None
            has_img = self._jpeg is not None
            n_frames = len(self._frames)
            n_hist = len(self._hist)
        return {
            "ok": True,
            "target_tag_id": self.target_tag_id,
            "min_samples": self.min_samples,
            "require_ids": self.require_ids,
            "samples": len(self.samples),
            "image_ok": has_img,
            "frames_buffered": n_frames,
            "pose_history": n_hist,
            "detect_ready": self.client.service_is_ready(),
            "detect_calls": self._detect_calls,
            "last_det": None
            if det is None
            else {
                "stamp": round(det["stamp"], 3),
                "ids": [i["id"] for i in det["items"]],
                "xyz_mm": det["items"][0]["xyz_mm"] if det["items"] else None,
            },
            "joints_deg": [round(math.degrees(v), 2) for v in joints] if joints else [],
            "flange": None
            if flange is None
            else {"xyz_mm": flange["xyz_mm"], "rpy_deg": flange["rpy_deg"]},
            "arm_status": arm_status,
            "calibration": self.calibration,
        }


# ----------------------------------------------------------------------
class Handler(BaseHTTPRequestHandler):
    node: CalibWeb
    web_dir: Path

    def _json(self, payload: dict, code: int = 200) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _file(self, path: Path, ctype: str) -> None:
        data = path.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):  # noqa: N802
        url = urlparse(self.path)
        if url.path == "/":
            return self._file(self.web_dir / "index.html", "text/html; charset=utf-8")
        if url.path == "/api/state":
            return self._json(self.node.state())
        if url.path == "/api/samples":
            return self._json({"samples": self.node.samples})
        if url.path == "/stream.mjpg":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last_seq = -1
            self.node._stream_clients += 1
            try:
                while True:
                    with self.node._lock:
                        seq = self.node._frame_seq
                        buf = self.node._jpeg
                    if buf is None or seq == last_seq:
                        # 没有新帧就等着，不要用固定 sleep 配速：
                        # 固定 sleep 会和产生端形成拍频，导致重复帧/卡顿
                        time.sleep(0.004)
                        continue
                    last_seq = seq
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                        % len(buf)
                    )
                    self.wfile.write(buf)
                    self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                return
            finally:
                self.node._stream_clients -= 1
        self.send_error(404)

    def do_POST(self):  # noqa: N802
        url = urlparse(self.path)
        qs = parse_qs(url.query)
        if url.path == "/api/detect":
            ok, msg = self.node.detect_once()
            return self._json({"ok": ok, "message": msg}, 200 if ok else 400)
        if url.path == "/api/capture":
            ok, msg = self.node.capture()
            return self._json({"ok": ok, "message": msg}, 200 if ok else 400)
        if url.path == "/api/solve":
            method = (qs.get("method") or [self.node.default_method])[0]
            ok, msg = self.node.solve(method)
            return self._json(
                {"ok": ok, "message": msg, "calibration": self.node.calibration},
                200 if ok else 400,
            )
        if url.path == "/api/save":
            ok, msg = self.node.save()
            return self._json({"ok": ok, "message": msg}, 200 if ok else 400)
        if url.path == "/api/delete":
            try:
                i = int((qs.get("i") or ["-1"])[0])
                if 0 <= i < len(self.node.samples):
                    self.node.samples.pop(i)
                    self.node.calibration = None
                    return self._json({"ok": True, "message": f"已删除 #{i}"})
            except ValueError:
                pass
            return self._json({"ok": False, "message": "下标无效"}, 400)
        if url.path == "/api/reset":
            self.node.samples.clear()
            self.node.calibration = None
            return self._json({"ok": True, "message": "会话已清空"})
        if url.path == "/api/arm/recover":
            ok, msg = self.node.arm_recover()
            return self._json({"ok": ok, "message": msg}, 200 if ok else 400)
        if url.path == "/api/arm/enable":
            ok, msg = self.node.arm_enable(True)
            return self._json({"ok": ok, "message": msg}, 200 if ok else 400)
        if url.path == "/api/arm/stop":
            ok, msg = self.node.arm_stop()
            return self._json({"ok": ok, "message": msg}, 200 if ok else 400)
        self.send_error(404)

    def log_message(self, fmt, *args):
        return


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CalibWeb()
    Handler.node = node
    Handler.web_dir = Path(__file__).with_name("web")

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    server = ThreadingHTTPServer((node.host, node.port), Handler)
    try:
        server.serve_forever()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.server_close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
