#!/usr/bin/env python3
"""hotpotOS-backend: 一体化机械臂状态控制、视觉任务执行、静态点位管理与 Web 调试后端。

设计原则：
  1. 单一 CAN 入口（直接通过 piper_sdk 控制，不依赖 MoveIt 2，零复杂启动参数）。
  2. 退出绝不发送 EmergencyStop(0x01)，彻底避免“停止代码就进 ERROR”。
  3. 回命名点位、夹爪开合、视觉抓取全部直达 PiPER 固件（JointCtrl / EndPoseCtrl / GripperCtrl）。
  4. 完整移除标定（calib）相关功能，保留干净的视频流 + 检测框 + 3D 坐标轴监视。
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import subprocess
import threading
import time
import uuid
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

try:
    from orbbec_camera_msgs.srv import GetInt32 as ObGetInt32
    from orbbec_camera_msgs.srv import SetInt32 as ObSetInt32
except Exception:
    ObGetInt32 = None
    ObSetInt32 = None

from hotpotter_msgs.action import ExecuteWaypoints, GoHome, Gripper, MoveJoints
from hotpotter_msgs.msg import DetectionArray
from hotpotter_msgs.srv import Detect, GripperCmd, Transform
from piper_sdk import C_PiperInterface_V2

DEG1000_TO_RAD = math.pi / 180000.0
RAD_TO_DEG1000 = 180000.0 / math.pi
UM_TO_M = 1e-6
M_TO_UM = 1e6

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
TCP_Z_OFFSET_M = 0.1425  # URDF 中 link6(flange) -> tcp_link(指尖) 的固定偏移

CTRL_MODE_NAMES = {
    0x00: "待机 (STANDBY)",
    0x01: "CAN 控制 (CAN_CTRL)",
    0x02: "拖动示教 (TEACHING)",
    0x03: "以太网 (ETHERNET)",
    0x04: "Wi-Fi",
    0x07: "离线轨迹",
}
ARM_STATUS_NAMES = {
    0x00: "正常 (NORMAL)",
    0x01: "急停锁定 (EMERGENCY_STOP)",
    0x02: "无逆解 (NO_SOLUTION)",
    0x03: "奇异点 (SINGULARITY)",
    0x04: "目标超限 (TARGET_EXCEED_LIMIT)",
    0x05: "关节通信异常",
    0x06: "抱闸未开",
    0x07: "碰撞保护 (COLLISION)",
    0x08: "示教超速",
    0x09: "关节状态异常",
}


# ----------------------------------------------------------------------
# 几何变换工具
# ----------------------------------------------------------------------
def rpy_rad_to_rot(r: float, p: float, y: float) -> np.ndarray:
    """外旋 XYZ：R = Rz(y) · Ry(p) · Rx(r)，与 piper_sdk RX/RY/RZ 一致。"""
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def rot_to_rpy_rad(R: np.ndarray) -> tuple[float, float, float]:
    sy = math.hypot(float(R[0, 0]), float(R[1, 0]))
    if sy > 1e-6:
        rx = math.atan2(float(R[2, 1]), float(R[2, 2]))
        ry = math.atan2(float(-R[2, 0]), sy)
        rz = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        rx = math.atan2(float(-R[1, 2]), float(R[1, 1]))
        ry = math.atan2(float(-R[2, 0]), sy)
        rz = 0.0
    return rx, ry, rz


def quat_to_rot(q) -> np.ndarray:
    x, y, z, w = [float(v) for v in q]
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def rpy_to_quat(r: float, p: float, y: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(r / 2.0), math.sin(r / 2.0)
    cp, sp = math.cos(p / 2.0), math.sin(p / 2.0)
    cy, sy = math.cos(y / 2.0), math.sin(y / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def make_T(pos, quat_xyzw) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = quat_to_rot(quat_xyzw)
    T[:3, 3] = [float(v) for v in pos]
    return T


def make_T_rpy_deg(pos_m, rpy_deg) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = rpy_rad_to_rot(*(math.radians(v) for v in rpy_deg))
    T[:3, 3] = [float(v) for v in pos_m]
    return T


def rot_err_deg(R1: np.ndarray, R2: np.ndarray) -> float:
    c = (float(np.trace(R1.T @ R2)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def detect_usb_can(default: str = "can0") -> str:
    for p in sorted(Path("/sys/class/net").glob("can*")):
        try:
            out = subprocess.check_output(["ethtool", "-i", p.name], text=True, stderr=subprocess.DEVNULL)
            if "driver: gs_usb" in out:
                return p.name
        except Exception:
            pass
    return default


# ----------------------------------------------------------------------
# 静态点位存储
# ----------------------------------------------------------------------
class PoseStore:
    def __init__(self, path: Path) -> None:
        self.path = path
        self._lock = threading.Lock()
        self.poses: dict[str, dict] = {}
        self._load()

    def _load(self) -> None:
        if self.path.is_file():
            try:
                data = json.loads(self.path.read_text(encoding="utf-8"))
                if isinstance(data, dict):
                    self.poses = data
            except Exception:
                self.poses = {}
        if "home" not in self.poses:
            self.poses["home"] = {
                "joints_deg": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                "note": "默认零位",
                "updated": datetime.now().isoformat(timespec="seconds"),
            }
            self._save_unlocked()

    def _save_unlocked(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(self.poses, ensure_ascii=False, indent=2), encoding="utf-8")

    def list_all(self) -> list[dict]:
        with self._lock:
            return [{"name": k, **v} for k, v in self.poses.items()]

    def get(self, name: str) -> dict | None:
        with self._lock:
            item = self.poses.get(name)
            return dict(item) if item else None

    def save(self, name: str, joints_deg: list[float], flange_mm=None, note: str = "") -> None:
        name = name.strip()
        if not name:
            raise ValueError("位置名称不能为空")
        if len(joints_deg) != 6:
            raise ValueError("需要 6 个关节角度")
        with self._lock:
            self.poses[name] = {
                "joints_deg": [round(float(v), 2) for v in joints_deg],
                "flange_mm": flange_mm,
                "note": note,
                "updated": datetime.now().isoformat(timespec="seconds"),
            }
            self._save_unlocked()

    def rename_or_edit(self, name: str, new_name: str | None = None, joints_deg=None, note: str | None = None) -> str:
        with self._lock:
            if name not in self.poses:
                raise KeyError(f"未找到位置：{name}")
            item = dict(self.poses[name])
            target_name = (new_name or name).strip()
            if not target_name:
                raise ValueError("新名称不能为空")
            if target_name != name and target_name in self.poses:
                raise ValueError(f"名称已存在：{target_name}")
            if joints_deg is not None:
                if len(joints_deg) != 6:
                    raise ValueError("需要 6 个关节角度")
                item["joints_deg"] = [round(float(v), 2) for v in joints_deg]
            if note is not None:
                item["note"] = str(note)
            item["updated"] = datetime.now().isoformat(timespec="seconds")
            if target_name != name:
                del self.poses[name]
            self.poses[target_name] = item
            self._save_unlocked()
            return target_name

    def delete(self, name: str) -> None:
        with self._lock:
            if name not in self.poses:
                raise KeyError(f"未找到位置：{name}")
            del self.poses[name]
            self._save_unlocked()


# ----------------------------------------------------------------------
# 后端运行配置 & 锅目标测绘存储
# ----------------------------------------------------------------------
class BackendConfigStore:
    DEFAULTS = {
        "speed_pct": 15,
        "transit_speed_pct": 45,
        "grasp_z_m": 0.03,
        "pre_z_m": 0.02,
        "lift_z_m": 0.04,
        "pot_above_z_m": 0.09,
        "place_z_m": 0.0,
        "open_mm": 75.0,
        "close_mm": 10.0,
        "pot_tag_id": 2,
        "active_pot_target_id": "",
        "ros_topdown_rpy_deg": [180.0, 0.0, 0.0],
        "ros_force_topdown": True,
        "ros_auto_yaw": False,
        "ros_follow_tag_yaw": True,
        "cam_guard_enabled": True,
        "cam_auto_exposure": False,
        "cam_exposure": 60,
        "cam_gain": 24,
    }

    def __init__(self, path: Path) -> None:
        self.path = path
        self._lock = threading.Lock()
        self.data = dict(self.DEFAULTS)
        self._load()

    def _load(self) -> None:
        if self.path.is_file():
            try:
                raw = json.loads(self.path.read_text(encoding="utf-8"))
                if isinstance(raw, dict):
                    self.data.update(raw)
            except Exception:
                pass
        else:
            self._save_unlocked()

    def _save_unlocked(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(self.data, ensure_ascii=False, indent=2), encoding="utf-8")

    def get_all(self) -> dict:
        with self._lock:
            return dict(self.data)

    def update(self, patch: dict) -> dict:
        with self._lock:
            if "speed_pct" in patch and patch["speed_pct"] != "":
                self.data["speed_pct"] = max(1, min(50, int(patch["speed_pct"])))
            if "transit_speed_pct" in patch and patch["transit_speed_pct"] != "":
                self.data["transit_speed_pct"] = max(10, min(80, int(patch["transit_speed_pct"])))
            if "grasp_z_m" in patch and patch["grasp_z_m"] != "":
                self.data["grasp_z_m"] = round(float(patch["grasp_z_m"]), 4)
            if "pre_z_m" in patch and patch["pre_z_m"] != "":
                self.data["pre_z_m"] = round(float(patch["pre_z_m"]), 4)
            if "lift_z_m" in patch and patch["lift_z_m"] != "":
                val = float(patch["lift_z_m"])
                if not (0.0 <= val <= 0.25):
                    raise ValueError("lift_z_m 需在 0.0 ~ 0.25 米之间")
                self.data["lift_z_m"] = round(val, 4)
            if "pot_above_z_m" in patch and patch["pot_above_z_m"] != "":
                val = float(patch["pot_above_z_m"])
                if not (0.0 <= val <= 0.25):
                    raise ValueError("pot_above_z_m 需在 0.0 ~ 0.25 米之间")
                self.data["pot_above_z_m"] = round(val, 4)
            if "place_z_m" in patch and patch["place_z_m"] != "":
                self.data["place_z_m"] = round(float(patch["place_z_m"]), 4)
            if "open_mm" in patch and patch["open_mm"] != "":
                self.data["open_mm"] = round(max(0.0, min(80.0, float(patch["open_mm"]))), 1)
            if "close_mm" in patch and patch["close_mm"] != "":
                self.data["close_mm"] = round(max(0.0, min(80.0, float(patch["close_mm"]))), 1)
            if "ros_force_topdown" in patch:
                self.data["ros_force_topdown"] = bool(patch["ros_force_topdown"])
            if "ros_auto_yaw" in patch:
                self.data["ros_auto_yaw"] = bool(patch["ros_auto_yaw"])
            if "ros_follow_tag_yaw" in patch:
                self.data["ros_follow_tag_yaw"] = bool(patch["ros_follow_tag_yaw"])
            if "ros_topdown_rpy_deg" in patch and isinstance(patch["ros_topdown_rpy_deg"], list) and len(patch["ros_topdown_rpy_deg"]) == 3:
                self.data["ros_topdown_rpy_deg"] = [round(float(v), 2) for v in patch["ros_topdown_rpy_deg"]]
            if "cam_guard_enabled" in patch:
                self.data["cam_guard_enabled"] = bool(patch["cam_guard_enabled"])
            if "cam_auto_exposure" in patch:
                self.data["cam_auto_exposure"] = bool(patch["cam_auto_exposure"])
            if "cam_exposure" in patch and patch["cam_exposure"] != "":
                val = int(patch["cam_exposure"])
                if not (1 <= val <= 500):
                    raise ValueError("cam_exposure 需在 1 ~ 500 之间")
                self.data["cam_exposure"] = val
            if "cam_gain" in patch and patch["cam_gain"] != "":
                val = int(patch["cam_gain"])
                if not (0 <= val <= 128):
                    raise ValueError("cam_gain 需在 0 ~ 128 之间")
                self.data["cam_gain"] = val
            if "pot_tag_id" in patch and patch["pot_tag_id"] != "":
                val = int(patch["pot_tag_id"])
                if val < 0:
                    raise ValueError("pot_tag_id 需为非负整数")
                self.data["pot_tag_id"] = val
            if "active_pot_target_id" in patch:
                self.data["active_pot_target_id"] = str(patch["active_pot_target_id"] or "").strip()
            self._save_unlocked()
            return dict(self.data)


class PotTargetStore:
    """持久化保存「锅 tag -> 放置目标 tag」的相对刚体变换 T_pot_target。"""

    def __init__(self, path: Path) -> None:
        self.path = path
        self._lock = threading.Lock()
        self.targets: dict[str, dict] = {}
        self._load()

    def _load(self) -> None:
        if self.path.is_file():
            try:
                raw = json.loads(self.path.read_text(encoding="utf-8"))
                if isinstance(raw, dict):
                    self.targets = raw
            except Exception:
                self.targets = {}

    def _save_unlocked(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(self.targets, ensure_ascii=False, indent=2), encoding="utf-8")

    @staticmethod
    def _normalize_entry(tid: str, item: dict) -> dict:
        out = {"id": tid, **item}
        off_m = out.get("tag_offset_m")
        if not (isinstance(off_m, list) and len(off_m) == 3):
            off_m = [0.0, 0.0, 0.0]
        out["tag_offset_m"] = [round(float(v), 5) for v in off_m]
        out["tag_offset_mm"] = [round(float(v) * 1000.0, 1) for v in out["tag_offset_m"]]
        return out

    def list_all(self) -> list[dict]:
        with self._lock:
            return [self._normalize_entry(k, v) for k, v in self.targets.items()]

    def get(self, target_id: str) -> dict | None:
        tid = str(target_id).strip()
        with self._lock:
            item = self.targets.get(tid)
            return self._normalize_entry(tid, item) if item else None

    def save(
        self,
        target_id: str,
        *,
        pot_tag_id: int,
        target_tag_id: int,
        position_m: list[float],
        orientation_xyzw: list[float],
        z_offset_m: float = 0.0,
        tag_offset_m: list[float] | None = None,
        samples: int = 1,
        note: str = "",
    ) -> dict:
        tid = str(target_id).strip()
        if not tid:
            raise ValueError("放置目标 ID 不能为空")
        with self._lock:
            # 若重测绘同名锅位且未传 tag_offset_m，保留原有手动偏置（否则默认 [0,0,0]）
            prev_off = (self.targets.get(tid) or {}).get("tag_offset_m")
            off = tag_offset_m if (isinstance(tag_offset_m, list) and len(tag_offset_m) == 3) else (
                prev_off if (isinstance(prev_off, list) and len(prev_off) == 3) else [0.0, 0.0, 0.0]
            )
            off_m = [round(float(v), 5) for v in off]
            entry = {
                "pot_tag_id": int(pot_tag_id),
                "target_tag_id": int(target_tag_id),
                "position_m": [round(float(v), 5) for v in position_m[:3]],
                "position_mm": [round(float(v) * 1000.0, 1) for v in position_m[:3]],
                "orientation_xyzw": [round(float(v), 6) for v in orientation_xyzw[:4]],
                "tag_offset_m": off_m,
                "tag_offset_mm": [round(float(v) * 1000.0, 1) for v in off_m],
                "z_offset_m": round(float(z_offset_m), 4),
                "samples": int(samples),
                "note": str(note),
                "updated": datetime.now().isoformat(timespec="seconds"),
            }
            self.targets[tid] = entry
            self._save_unlocked()
        return {"id": tid, **entry}

    def rename_or_edit(
        self,
        target_id: str,
        *,
        new_id: str | None = None,
        z_offset_m=None,
        tag_offset_mm=None,
        tag_offset_m=None,
        note: str | None = None,
    ) -> str:
        tid = str(target_id).strip()
        with self._lock:
            if tid not in self.targets:
                raise KeyError(f"未找到锅放置目标：{tid}")
            item = dict(self.targets[tid])
            dst = (new_id or tid).strip()
            if not dst:
                raise ValueError("新 ID 不能为空")
            if dst != tid and dst in self.targets:
                raise ValueError(f"目标 ID 已存在：{dst}")
            if z_offset_m is not None and z_offset_m != "":
                item["z_offset_m"] = round(float(z_offset_m), 4)
            if tag_offset_mm is not None:
                if not (isinstance(tag_offset_mm, list) and len(tag_offset_mm) == 3):
                    raise ValueError("tag_offset_mm 需要 3 个数值 [dx, dy, dz] (毫米)")
                vals_mm = [float(v) for v in tag_offset_mm]
                if any(not (-200.0 <= v <= 200.0) for v in vals_mm):
                    raise ValueError("AprilTag 坐标系手动偏置需在 -200 ~ +200 mm 之间")
                item["tag_offset_m"] = [round(v * 1e-3, 5) for v in vals_mm]
                item["tag_offset_mm"] = [round(v, 1) for v in vals_mm]
            elif tag_offset_m is not None:
                if not (isinstance(tag_offset_m, list) and len(tag_offset_m) == 3):
                    raise ValueError("tag_offset_m 需要 3 个数值 [dx, dy, dz] (米)")
                vals_m = [float(v) for v in tag_offset_m]
                if any(not (-0.2 <= v <= 0.2) for v in vals_m):
                    raise ValueError("AprilTag 坐标系手动偏置需在 -0.2 ~ +0.2 m 之间")
                item["tag_offset_m"] = [round(v, 5) for v in vals_m]
                item["tag_offset_mm"] = [round(v * 1000.0, 1) for v in vals_m]
            if note is not None:
                item["note"] = str(note)
            item["updated"] = datetime.now().isoformat(timespec="seconds")
            if dst != tid:
                del self.targets[tid]
            self.targets[dst] = item
            self._save_unlocked()
            return dst

    def delete(self, target_id: str) -> None:
        tid = str(target_id).strip()
        with self._lock:
            if tid not in self.targets:
                raise KeyError(f"未找到锅放置目标：{tid}")
            del self.targets[tid]
            self._save_unlocked()


# ----------------------------------------------------------------------
# hotpotOS-backend 主节点
# ----------------------------------------------------------------------
class HotpotOSBackend(Node):
    def __init__(
        self,
        *,
        can_iface: str,
        handeye_yaml: Path,
        poses_json: Path,
        hotpotos_yaml: Path,
        pot_targets_json: Path | None = None,
        backend_cfg_json: Path | None = None,
        http_host: str = "0.0.0.0",
        http_port: int = 8770,
        stream_fps: float = 15.0,
        stream_scale: float = 0.75,
        default_speed_pct: int = 15,
    ) -> None:
        super().__init__("hotpotos_backend")
        self.host = http_host
        self.port = int(http_port)
        self.can_iface = detect_usb_can() if can_iface in ("", "auto") else can_iface
        self.handeye_path = handeye_yaml
        self.hotpotos_yaml = hotpotos_yaml
        self.pose_store = PoseStore(poses_json)
        self.pot_target_store = PotTargetStore(pot_targets_json or (poses_json.parent / "pot_targets.json"))
        self.pot_slots_state_path = (pot_targets_json or (poses_json.parent / "pot_targets.json")).parent / "pot_slots_state.json"
        self.cfg_store = BackendConfigStore(backend_cfg_json or (poses_json.parent / "backend_config.json"))
        self._stream_period = 1.0 / max(stream_fps, 1.0)
        self._stream_scale = min(max(stream_scale, 0.3), 1.0)
        self._last_encode_t = 0.0

        self.speed_pct = max(1, min(50, int(self.cfg_store.get_all().get("speed_pct", default_speed_pct))))
        self.min_z_m = 0.02
        self.max_radius_m = 0.62
        self.gripper_max_mm = 80.0

        self.T_flange_cam = self._load_handeye(self.handeye_path)
        self.T_flange_tcp = make_T((0.0, 0.0, TCP_Z_OFFSET_M), (0.0, 0.0, 0.0, 1.0))
        self.T_tcp_flange = np.linalg.inv(self.T_flange_tcp)

        self._lock = threading.Lock()
        self._can_lock = threading.Lock()
        self._task_lock = threading.Lock()
        self._cancel_event = threading.Event()

        self._jpeg: bytes | None = None
        self._frame_seq = 0
        self._K = None
        self._last_det: dict | None = None

        self._arm_connected = False
        self._arm_error = ""
        self._joints_deg: list[float] = []
        self._flange_xyz_mm: list[float] = []
        self._flange_rpy_deg: list[float] = []
        self._flange_T: np.ndarray | None = None
        self._flange_buf: deque[tuple[float, np.ndarray]] = deque(maxlen=1500)
        self._gripper_mm: float = 0.0
        self._ctrl_mode: int = 0xFF
        self._arm_status: int = 0xFF
        self._motors_enabled: list[bool] = []
        self._last_joints_deg1000: list[int] | None = None

        self._task_state = {
            "running": False,
            "name": "",
            "stage": "空闲",
            "ok": True,
            "message": "就绪",
            "logs": [],
        }
        self._hotpotos_current: dict | None = None
        self._hotpotos_history: list[str] = []
        self._hotpotos_view_names = {
            "pot_view_name": "",
            "food_view_name": "",
            "serve_pose_name": "",
            "retrieve_view_1_name": "",
            "retrieve_view_2_name": "",
        }

        self.piper: C_PiperInterface_V2 | None = None
        self._connect_can()

        self.bridge = CvBridge()
        cb = ReentrantCallbackGroup()
        img_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        task_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Image, "/camera/color/image_raw", self._on_image, img_qos, callback_group=cb)
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self._on_info, 10, callback_group=cb)
        self.create_subscription(DetectionArray, "/detector/result", self._on_dets, 10, callback_group=cb)
        self.det_cli = self.create_client(Detect, "/detector/detect", callback_group=cb)

        # 相机曝光守护 ROS 2 Service 客户端（防止 USB 闪断重连后自动曝光复原）
        self._cam_stop_evt = threading.Event()
        self._cam_live = {
            "supported": ObGetInt32 is not None and ObSetInt32 is not None,
            "exposure": None,
            "gain": None,
            "guard_recoveries": 0,
            "last_check": "",
        }
        self._cam_get_exp_cli = self.create_client(ObGetInt32, "/camera/get_color_exposure", callback_group=cb) if ObGetInt32 else None
        self._cam_get_gain_cli = self.create_client(ObGetInt32, "/camera/get_color_gain", callback_group=cb) if ObGetInt32 else None
        self._cam_set_ae_cli = self.create_client(SetBool, "/camera/set_color_auto_exposure", callback_group=cb)
        self._cam_set_awb_cli = self.create_client(SetBool, "/camera/set_color_auto_white_balance", callback_group=cb)
        self._cam_set_exp_cli = self.create_client(ObSetInt32, "/camera/set_color_exposure", callback_group=cb) if ObSetInt32 else None
        self._cam_set_gain_cli = self.create_client(ObSetInt32, "/camera/set_color_gain", callback_group=cb) if ObSetInt32 else None
        threading.Thread(target=self._camera_guard_loop, daemon=True).start()

        # HotpotOS 上层任务协议对接（监视 + 下发）
        self.create_subscription(String, "/hotpotos/task/feedback", self._on_hotpotos_feedback, task_qos, callback_group=cb)
        self.hotpotos_submit_pub = self.create_publisher(String, "/hotpotos/task/submit", task_qos)

        # 标准 /control/* Service 与 Action（无缝对接 HotpotOS RosControlAdapter）
        self.create_service(Transform, "/control/transform", self._srv_transform, callback_group=cb)
        self.create_service(GripperCmd, "/control/gripper", self._srv_gripper, callback_group=cb)
        self.create_service(Trigger, "/control/stop", self._srv_stop, callback_group=cb)
        for cls, name, fn in (
            (MoveJoints, "/control/move_joints", self._ac_move_joints),
            (GoHome, "/control/go_home", self._ac_go_home),
            (ExecuteWaypoints, "/control/execute_waypoints", self._ac_execute_waypoints),
            (Gripper, "/control/gripper_action", self._ac_gripper),
        ):
            ActionServer(
                self,
                cls,
                name,
                execute_callback=fn,
                goal_callback=lambda _: GoalResponse.REJECT if self._task_lock.locked() else GoalResponse.ACCEPT,
                cancel_callback=self._ac_cancel,
                callback_group=cb,
            )

        self.joint_pub = self.create_publisher(JointState, "/arm/joint_states", 10)
        self.flange_pub = self.create_publisher(PoseStamped, "/arm/flange_pose", 10)
        self.status_pub = self.create_publisher(String, "/arm/status", 10)

        self.create_timer(1.0 / 30.0, self._arm_tick, callback_group=cb)
        self.get_logger().info(f"hotpotOS-backend 就绪：http://{self.host}:{self.port} | CAN={self.can_iface}")

    # ------------------------------------------------------------------
    def _load_handeye(self, path: Path) -> np.ndarray | None:
        if not path.is_file():
            self.get_logger().warn(f"handeye.yaml 不存在：{path}")
            return None
        cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
        t = cfg["translation_mm"]
        q = cfg["rotation_quat_xyzw"]
        T = make_T((t[0] * 1e-3, t[1] * 1e-3, t[2] * 1e-3), q)
        self.get_logger().info(f"已加载手眼外参：{path} xyz_mm={t}")
        return T

    def _connect_can(self) -> None:
        try:
            self.piper = C_PiperInterface_V2(self.can_iface)
            self.piper.ConnectPort()
            time.sleep(0.3)
            self._arm_connected = True
            self._arm_error = ""
            self.get_logger().info(f"已连接机械臂 CAN {self.can_iface}")
        except Exception as exc:
            self._arm_connected = False
            self._arm_error = str(exc)
            self.get_logger().error(f"连接 CAN {self.can_iface} 失败：{exc}")

    def _log_task(self, text: str, stage: str | None = None) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        with self._lock:
            if stage is not None:
                self._task_state["stage"] = stage
            self._task_state["message"] = text
            self._task_state["logs"].append(f"[{ts}] {text}")
            self._task_state["logs"] = self._task_state["logs"][-40:]

    # ------------------------------------------------------------------
    # 机械臂 30Hz 反馈循环
    # ------------------------------------------------------------------
    def _arm_tick(self) -> None:
        if not self._arm_connected or self.piper is None:
            return
        try:
            with self._can_lock:
                js = self.piper.GetArmJointMsgs().joint_state
                ep = self.piper.GetArmEndPoseMsgs().end_pose
                gs = self.piper.GetArmGripperMsgs().gripper_state
                st = self.piper.GetArmStatus().arm_status
                en = [bool(x) for x in self.piper.GetArmEnableStatus()]
        except Exception as exc:
            self._arm_error = str(exc)
            return

        now_msg = self.get_clock().now().to_msg()
        now_s = float(now_msg.sec) + float(now_msg.nanosec) * 1e-9

        j1000 = [int(js.joint_1), int(js.joint_2), int(js.joint_3), int(js.joint_4), int(js.joint_5), int(js.joint_6)]
        jdeg = [round(v / 1000.0, 2) for v in j1000]
        jrad = [v * DEG1000_TO_RAD for v in j1000]

        xyz_m = (ep.X_axis * UM_TO_M, ep.Y_axis * UM_TO_M, ep.Z_axis * UM_TO_M)
        rpy_rad = (ep.RX_axis * DEG1000_TO_RAD, ep.RY_axis * DEG1000_TO_RAD, ep.RZ_axis * DEG1000_TO_RAD)
        rpy_deg = [round(math.degrees(v), 2) for v in rpy_rad]
        xyz_mm = [round(v * 1000.0, 1) for v in xyz_m]
        T_flange = make_T_rpy_deg(xyz_m, rpy_deg)

        g_mm = round(max(0.0, min(100.0, float(getattr(gs, "grippers_angle", 0)) * 1e-3)), 1)
        cm = int(getattr(st, "ctrl_mode", 0xFF))
        ast = int(getattr(st, "arm_status", 0xFF))

        with self._lock:
            self._last_joints_deg1000 = j1000
            self._joints_deg = jdeg
            self._flange_xyz_mm = xyz_mm
            self._flange_rpy_deg = rpy_deg
            self._flange_T = T_flange
            self._flange_buf.append((now_s, T_flange))
            while len(self._flange_buf) > 2 and self._flange_buf[0][0] < now_s - 35.0:
                self._flange_buf.popleft()
            self._gripper_mm = g_mm
            self._ctrl_mode = cm
            self._arm_status = ast
            self._motors_enabled = en
            self._arm_error = ""

        # 兼容发布标准 ROS 2 状态话题
        jmsg = JointState(name=ARM_JOINTS, position=jrad)
        jmsg.header.stamp = now_msg
        self.joint_pub.publish(jmsg)

        qx, qy, qz, qw = rpy_to_quat(*rpy_rad)
        pmsg = PoseStamped()
        pmsg.header.stamp = now_msg
        pmsg.header.frame_id = "base_link"
        pmsg.pose.position.x, pmsg.pose.position.y, pmsg.pose.position.z = xyz_m
        pmsg.pose.orientation.x, pmsg.pose.orientation.y, pmsg.pose.orientation.z, pmsg.pose.orientation.w = qx, qy, qz, qw
        self.flange_pub.publish(pmsg)

        self.status_pub.publish(
            String(
                data=json.dumps(
                    {
                        "can": self.can_iface,
                        "ctrl_mode": cm,
                        "arm_status": ast,
                        "enabled": en,
                        "joints_deg": jdeg,
                        "gripper_mm": g_mm,
                    },
                    ensure_ascii=False,
                )
            )
        )

    # ------------------------------------------------------------------
    # 视觉与视频流
    # ------------------------------------------------------------------
    def _on_info(self, msg: CameraInfo) -> None:
        self._K = np.array(msg.k, dtype=np.float64).reshape(3, 3)

    def _on_dets(self, msg: DetectionArray) -> None:
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        items = []
        for d in msg.detections:
            p, q = d.pose_cam.pose.position, d.pose_cam.pose.orientation
            T_cam = make_T((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
            base_mm = None
            T_base = self._cam_to_base_T(T_cam, stamp)
            if T_base is not None:
                base_mm = [round(float(v) * 1000.0, 1) for v in T_base[:3, 3]]
            items.append(
                {
                    "id": int(d.id),
                    "corners": [float(v) for v in d.corners],
                    "cam_mm": [round(float(p.x) * 1000.0, 1), round(float(p.y) * 1000.0, 1), round(float(p.z) * 1000.0, 1)],
                    "base_mm": base_mm,
                    "T_cam": T_cam,
                }
            )
        with self._lock:
            self._last_det = {"stamp": stamp, "items": items}

    def _cam_to_base_T(self, T_cam: np.ndarray, stamp: float) -> np.ndarray | None:
        if self.T_flange_cam is None:
            return None
        with self._lock:
            buf = list(self._flange_buf)
            latest = self._flange_T
        if buf:
            nearest = min(buf, key=lambda it: abs(it[0] - stamp))
            if abs(nearest[0] - stamp) <= 0.6:
                return nearest[1] @ self.T_flange_cam @ T_cam
        if latest is not None:
            return latest @ self.T_flange_cam @ T_cam
        return None

    def _on_image(self, msg: Image) -> None:
        now = time.time()
        if self._last_encode_t and (now - self._last_encode_t) < self._stream_period:
            return
        self._last_encode_t = now
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return

        with self._lock:
            det = self._last_det
            K = self._K

        y = 24
        if det and det["items"]:
            for item in det["items"]:
                color = (0, 220, 120)
                corners = item.get("corners") or []
                if len(corners) == 8:
                    pts = np.array(corners, dtype=np.int32).reshape(4, 2)
                    cv2.polylines(frame, [pts], True, color, 2, cv2.LINE_AA)
                if K is not None:
                    T = item["T_cam"]
                    rvec, _ = cv2.Rodrigues(T[:3, :3])
                    cv2.drawFrameAxes(frame, K, np.zeros(5), rvec, T[:3, 3], 0.025, 2)
                btxt = f"  base={item['base_mm']}mm" if item["base_mm"] else ""
                text = f"tag {item['id']}  z={item['cam_mm'][2]:.0f}mm{btxt}"
                cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.52, color, 2, cv2.LINE_AA)
                y += 22

        if self._stream_scale < 0.999:
            frame = cv2.resize(frame, None, fx=self._stream_scale, fy=self._stream_scale, interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
        if ok:
            with self._lock:
                self._jpeg = buf.tobytes()
                self._frame_seq += 1

    # ------------------------------------------------------------------
    # 机械臂控制原语（直接 CAN，确定性高，不误进 ERROR）
    # ------------------------------------------------------------------
    def _ensure_can(self) -> None:
        if not self._arm_connected or self.piper is None:
            raise RuntimeError(f"机械臂未连接（{self.can_iface}: {self._arm_error}）")

    def _sync_shared_to_hotpotos_yaml(self, cfg: dict | None = None) -> None:
        """将共用参数（速度、夹爪开合）同步落盘到 HotpotOS planner_real.yaml，供 real_task_manager 热重载。"""
        if not self.hotpotos_yaml.is_file():
            return
        try:
            c = cfg or self.cfg_store.get_all()
            raw = yaml.safe_load(self.hotpotos_yaml.read_text(encoding="utf-8")) or {}
            raw["speed_ratio"] = round(max(0.05, min(0.5, float(c.get("speed_pct", self.speed_pct)) / 100.0)), 3)
            raw["gripper_open_m"] = round(float(c.get("open_mm", 75.0)) * 1e-3, 4)
            raw["gripper_closed_m"] = round(float(c.get("close_mm", 10.0)) * 1e-3, 4)
            self.hotpotos_yaml.write_text(yaml.safe_dump(raw, sort_keys=False, allow_unicode=True), encoding="utf-8")
        except Exception:
            pass

    def update_shared_config(self, patch: dict) -> tuple[bool, str]:
        c = self.cfg_store.update(patch)
        if "speed_pct" in patch and patch["speed_pct"] != "":
            self.speed_pct = int(c["speed_pct"])
            if self._arm_connected and self.piper is not None and self._ctrl_mode == 0x01:
                with self._can_lock:
                    self.piper.MotionCtrl_2(0x01, 0x01, self.speed_pct, 0x00)
        self._sync_shared_to_hotpotos_yaml(c)
        return True, (
            f"共用参数已落盘并同步 HotpotOS（grasp_z={c['grasp_z_m']}m, pre_z={c['pre_z_m']}m, "
            f"lift_z={c['lift_z_m']}m, 锅上方={c['pot_above_z_m']}m, 夹爪={c['open_mm']}/{c['close_mm']}mm, 速度={c['speed_pct']}%）"
        )

    def set_speed(self, speed_pct: int) -> tuple[bool, str]:
        spd = max(1, min(50, int(speed_pct)))
        self.speed_pct = spd
        self.cfg_store.update({"speed_pct": spd})
        self._sync_shared_to_hotpotos_yaml()
        if self._arm_connected and self.piper is not None and self._ctrl_mode == 0x01:
            with self._can_lock:
                self.piper.MotionCtrl_2(0x01, 0x01, spd, 0x00)
        return True, f"速度已设为 {spd}% 并落盘同步 HotpotOS（安全上限 50%）"

    def _soft_clear_ik_error(self) -> bool:
        """不失能软清错：针对 0x02(无解)/0x03(奇异)/0x04(目标超限)，原地重发当前关节角清状态。"""
        with self._lock:
            cur = list(self._last_joints_deg1000) if self._last_joints_deg1000 else None
            cm = self._ctrl_mode
        if cur is None:
            return False
        with self._can_lock:
            # 清除当前规划轨迹（Byte0=0x00 不急停、不失能；Byte1=0x03 清除当前轨迹）
            self.piper.MotionCtrl_1(0x00, 0x03, 0x00)
        time.sleep(0.05)
        if cm == 0x02:
            # 拖动示教模式下：先平稳切到 CAN 模式并原地锁位（保持使能，不发 MotionCtrl_1(0x02)）
            with self._can_lock:
                self.piper.MotionCtrl_2(0x00, 0x01, self.speed_pct, 0x00)
            time.sleep(0.15)
            with self._can_lock:
                self.piper.EnablePiper()
                self.piper.MotionCtrl_2(0x01, 0x01, self.speed_pct, 0x00)
                self.piper.JointCtrl(*cur)
        else:
            with self._can_lock:
                self.piper.MotionCtrl_2(0x01, 0x01, self.speed_pct, 0x00)
                self.piper.JointCtrl(*cur)
        time.sleep(0.25)
        with self._lock:
            return self._arm_status == 0x00

    def clear_error(self) -> tuple[bool, str]:
        """智能清错：规划/逆解限位(0x02/0x03/0x04)走不失能软清错；仅急停/硬件故障才发硬恢复。"""
        self._ensure_can()
        self._cancel_event.set()
        with self._lock:
            ast = self._arm_status
            cm = self._ctrl_mode

        if ast == 0x00:
            return True, "机械臂状态正常，无需清错"

        # 软状态码：无解 / 奇异点 / 目标超限 —— 电机仍在使能，绝不发 MotionCtrl_1(0x02) 掉臂
        if ast in (0x02, 0x03, 0x04):
            ok = self._soft_clear_ik_error()
            if ok:
                return True, f"已原地软清除「{ARM_STATUS_NAMES.get(ast, hex(ast))}」（全程保持使能、未掉臂）"
            with self._lock:
                now_ast = self._arm_status
            return False, f"软清错未完全恢复（当前：{ARM_STATUS_NAMES.get(now_ast, hex(now_ast))}），请检查是否处于物理限位边缘"

        # 真正的急停 (0x01) 或硬件/通信/碰撞故障 (>= 0x05) 才走硬恢复
        with self._can_lock:
            self.piper.MotionCtrl_1(0x02, 0, 0)
        time.sleep(0.4)
        if cm == 0x02:
            with self._can_lock:
                self.piper.MotionCtrl_2(0x00, 0x01, self.speed_pct, 0x00)
            time.sleep(0.3)
        return True, f"已对「{ARM_STATUS_NAMES.get(ast, hex(ast))}」执行硬恢复（如已失能请重新点击使能）"

    def arm_enable(self, speed_pct: int | None = None) -> tuple[bool, str]:
        self._ensure_can()
        if speed_pct is not None:
            self.speed_pct = max(1, min(50, int(speed_pct)))
        with self._lock:
            ast = self._arm_status
            cm = self._ctrl_mode
        if ast == 0x01:
            with self._can_lock:
                self.piper.MotionCtrl_1(0x02, 0, 0)
            time.sleep(0.4)
        if cm == 0x02:
            with self._can_lock:
                self.piper.MotionCtrl_2(0x00, 0x01, self.speed_pct, 0x00)
            time.sleep(0.4)
        deadline = time.monotonic() + 3.0
        ok = False
        while time.monotonic() < deadline:
            with self._can_lock:
                if self.piper.EnablePiper():
                    ok = True
                    break
            time.sleep(0.1)
        with self._can_lock:
            self.piper.MotionCtrl_2(0x01, 0x01, self.speed_pct, 0x00)
        time.sleep(0.25)
        with self._lock:
            cm_now = self._ctrl_mode
            ast_now = self._arm_status
            en_now = sum(1 for x in self._motors_enabled if x)
        if cm_now == 0x02:
            return False, "自动切入 CAN 失败：机械臂仍处于「拖动示教 (TEACHING)」，请先按一下末端物理示教按键退出，再点「使能 (CAN)」"
        if not ok or cm_now != 0x01 or en_now < 6:
            return False, f"使能未完全就绪（当前：{CTRL_MODE_NAMES.get(cm_now, hex(cm_now))}，使能 {en_now}/6，状态：{ARM_STATUS_NAMES.get(ast_now, hex(ast_now))}），请检查物理急停或示教按键"
        return True, f"已使能并切入 CAN 控制（速度 {self.speed_pct}%）"

    def enter_teaching(self) -> tuple[bool, str]:
        """切入拖动示教模式，方便手拖摆位后保存静态位置。"""
        self._ensure_can()
        self._cancel_event.set()
        with self._can_lock:
            self.piper.MotionCtrl_1(0x00, 0x00, 0x01)
        time.sleep(0.3)
        return True, "已请求进入拖动示教（TEACHING），现在可手拖机械臂摆位"

    def safe_stop(self) -> tuple[bool, str]:
        """安全停机：中断当前任务并原地锁定关节角（保持使能不掉臂、不进 ERROR）。"""
        self._cancel_event.set()
        if not self._arm_connected or self.piper is None:
            return True, "已中断任务（CAN 未连接）"
        with self._lock:
            cur = list(self._last_joints_deg1000) if self._last_joints_deg1000 else None
            cm = self._ctrl_mode
        if cur is not None and cm == 0x01:
            with self._can_lock:
                self.piper.MotionCtrl_2(0x01, 0x01, 10, 0x00)
                self.piper.JointCtrl(*cur)
        self._log_task("已触发安全停机：原地锁死（保持使能，无 ERROR）", "已安全停机")
        return True, "已安全停机并原地锁定（保持使能不掉臂）"

    def arm_disable(self) -> tuple[bool, str]:
        self._ensure_can()
        self._cancel_event.set()
        with self._can_lock:
            self.piper.DisableArm(7)
        return True, "已发送失能指令（电机已断抱闸）"

    # ------------------------------------------------------------------
    # 底层动作执行（直达固件，不走 MoveIt）
    # ------------------------------------------------------------------
    def _ensure_can_ready(self) -> None:
        """任务启动前自动尝试使能 CAN；若仍停留在拖动示教或未使能，给出明确提示让用户取消示教。"""
        self._ensure_can()
        with self._lock:
            cm = self._ctrl_mode
            ast = self._arm_status
            en_cnt = sum(1 for x in self._motors_enabled if x)
        if cm == 0x01 and en_cnt == 6 and ast == 0x00:
            return
        if ast in (0x02, 0x03, 0x04):
            self._soft_clear_ik_error()
        self._log_task(f"检测到机械臂当前为「{CTRL_MODE_NAMES.get(cm, hex(cm))}」(使能 {en_cnt}/6)，尝试自动使能 CAN...")
        self.arm_enable()
        time.sleep(0.35)
        with self._lock:
            cm2 = self._ctrl_mode
            ast2 = self._arm_status
            en_cnt2 = sum(1 for x in self._motors_enabled if x)
        if cm2 == 0x02:
            raise RuntimeError("自动使能 CAN 失败：机械臂仍处于「拖动示教 (TEACHING)」模式，请先取消示教（按一下末端物理示教按键）再开始任务！")
        if cm2 != 0x01 or en_cnt2 < 6:
            raise RuntimeError(
                f"自动使能 CAN 失败（当前模式：{CTRL_MODE_NAMES.get(cm2, hex(cm2))}，使能 {en_cnt2}/6，状态：{ARM_STATUS_NAMES.get(ast2, hex(ast2))}），请先取消示教或检查物理急停！"
            )

    # PiPER-X 物理关节限位（度），防止示教误差（如 J2=-1.6°）导致到位卡死或后续 EndPoseCtrl 超限
    JOINT_LIMITS_DEG = (
        (-149.0, 149.0),
        (0.5, 179.0),
        (-169.0, -0.5),
        (-88.0, 88.0),
        (-88.0, 88.0),
        (-169.0, 169.0),
    )

    def _move_joints_direct(self, target_deg: list[float], speed_pct: int, timeout_s: float = 20.0) -> None:
        self._ensure_can_ready()
        spd = max(1, min(80, int(speed_pct)))
        clamped = [
            max(lo, min(hi, float(v)))
            for v, (lo, hi) in zip(target_deg[:6], self.JOINT_LIMITS_DEG)
        ]
        target_deg = clamped
        cmd = [int(round(v * 1000.0)) for v in target_deg]
        with self._can_lock:
            self.piper.MotionCtrl_2(0x01, 0x01, spd, 0x00)
            self.piper.JointCtrl(*cmd)

        t0 = time.monotonic()
        prev_cur: list[float] | None = None
        stable_ticks = 0
        settled_loose_ticks = 0
        while time.monotonic() - t0 < timeout_s:
            if self._cancel_event.is_set():
                raise RuntimeError("任务已被安全中断")
            with self._lock:
                cur = list(self._joints_deg)
                ast = self._arm_status
            if ast != 0x00:
                if ast in (0x02, 0x03, 0x04):
                    self._soft_clear_ik_error()
                raise RuntimeError(f"机械臂状态异常：{ARM_STATUS_NAMES.get(ast, hex(ast))}（已自动原地软清错、保持使能）")
            if len(cur) == 6:
                err = max(abs(cur[i] - target_deg[i]) for i in range(6))
                delta = max(abs(cur[i] - prev_cur[i]) for i in range(6)) if prev_cur else 999.0
                prev_cur = cur
                if err <= 0.8 and delta <= 0.12:
                    stable_ticks += 1
                    if stable_ticks >= 4:
                        return
                else:
                    stable_ticks = 0
                if err <= 2.0 and delta <= 0.08:
                    settled_loose_ticks += 1
                    if settled_loose_ticks >= 10:
                        return
                else:
                    settled_loose_ticks = 0
            # 周期补发防丢包
            with self._can_lock:
                self.piper.MotionCtrl_2(0x01, 0x01, spd, 0x00)
                self.piper.JointCtrl(*cmd)
            time.sleep(0.08)
        raise TimeoutError(f"关节直达超时（>{timeout_s:.0f}s）")

    @staticmethod
    def _tilt_tcp_T_outward(T_base_tcp: np.ndarray, tilt_deg: float) -> np.ndarray:
        """保持指尖位置 (x,y,z) 不变，绕水平切向轴向外微倾 tilt_deg°，释放 PiPER-X 的 J4 (±89°) 限位。"""
        if abs(tilt_deg) < 1e-6:
            return T_base_tcp
        x, y = float(T_base_tcp[0, 3]), float(T_base_tcp[1, 3])
        theta = math.atan2(y, x) if (x * x + y * y) > 1e-6 else 0.0
        u_t = np.array([-math.sin(theta), math.cos(theta), 0.0], dtype=float)
        R_tilt, _ = cv2.Rodrigues(u_t * (-math.radians(tilt_deg)))
        out = T_base_tcp.copy()
        out[:3, :3] = R_tilt @ T_base_tcp[:3, :3]
        return out

    def _move_tcp_direct(
        self,
        tcp_xyz_m: tuple[float, float, float],
        tcp_rpy_deg: tuple[float, float, float],
        speed_pct: int,
        timeout_s: float = 15.0,
        auto_tilt: bool = True,
    ) -> None:
        """把目标指尖（tcp_link）位姿换算为法兰位姿，直接发给 PiPER EndPoseCtrl；遇 J4/逆解超限时自动向外微倾重试。"""
        self._ensure_can_ready()
        x, y, z = tcp_xyz_m
        if z < self.min_z_m:
            raise ValueError(f"目标 Z={z*1000:.1f}mm 低于安全下限 {self.min_z_m*1000:.0f}mm")
        if math.sqrt(x * x + y * y + z * z) > self.max_radius_m:
            raise ValueError(f"目标超出工作空间半径 {self.max_radius_m*1000:.0f}mm")

        base_T_tcp = make_T_rpy_deg(tcp_xyz_m, tcp_rpy_deg)
        spd = max(1, min(50, int(speed_pct)))
        # 更细步进的微倾序列：始终找到避开 J4 限位的最小倾角，尽量保持滤网竖直
        tilts = [0.0, 5.0, 10.0, 14.0, 18.0, 22.0, 28.0, 35.0, -10.0, -18.0] if auto_tilt else [0.0]

        for ti, tilt_deg in enumerate(tilts):
            T_base_tcp = self._tilt_tcp_T_outward(base_T_tcp, tilt_deg)
            T_base_flange = T_base_tcp @ self.T_tcp_flange
            fx, fy, fz = [float(v) for v in T_base_flange[:3, 3]]
            fr, fp, fyaw = rot_to_rpy_rad(T_base_flange[:3, :3])

            X = int(round(fx * M_TO_UM))
            Y = int(round(fy * M_TO_UM))
            Z = int(round(fz * M_TO_UM))
            RX = int(round(fr * RAD_TO_DEG1000))
            RY = int(round(fp * RAD_TO_DEG1000))
            RZ = int(round(fyaw * RAD_TO_DEG1000))

            with self._can_lock:
                self.piper.MotionCtrl_2(0x01, 0x00, spd, 0x00)
                self.piper.EndPoseCtrl(X, Y, Z, RX, RY, RZ)

            t0 = time.monotonic()
            ik_rejected = False
            last_ast = 0x00
            while time.monotonic() - t0 < timeout_s:
                if self._cancel_event.is_set():
                    raise RuntimeError("任务已被安全中断")
                with self._lock:
                    cur_T = self._flange_T
                    ast = self._arm_status
                if ast != 0x00:
                    last_ast = ast
                    if ast in (0x02, 0x03, 0x04):
                        self._soft_clear_ik_error()
                        ik_rejected = True
                        break
                    raise RuntimeError(f"机械臂状态异常：{ARM_STATUS_NAMES.get(ast, hex(ast))}")
                if cur_T is not None:
                    dist_mm = float(np.linalg.norm(cur_T[:3, 3] - T_base_flange[:3, 3]) * 1000.0)
                    r_err = rot_err_deg(cur_T[:3, :3], T_base_flange[:3, :3])
                    if dist_mm <= 4.0 and r_err <= 3.0:
                        if abs(tilt_deg) > 1e-3:
                            self._log_task(f"[自动微倾] 已以向外微倾 {tilt_deg:+.0f}° 顺利到达目标（避开 J4 限位）")
                        time.sleep(0.25)
                        return
                with self._can_lock:
                    self.piper.MotionCtrl_2(0x01, 0x00, spd, 0x00)
                    self.piper.EndPoseCtrl(X, Y, Z, RX, RY, RZ)
                time.sleep(0.08)

            if ik_rejected:
                if ti + 1 < len(tilts):
                    self._log_task(
                        f"[自动微倾] 倾角 {tilt_deg:+.0f}° 触发 {ARM_STATUS_NAMES.get(last_ast, hex(last_ast))}，"
                        f"已原地软清错，自动尝试 {tilts[ti + 1]:+.0f}°..."
                    )
                    continue
                raise RuntimeError(
                    f"机械臂状态异常：{ARM_STATUS_NAMES.get(last_ast, hex(last_ast))}（已尝试全部微倾角仍超限，已原地软清错保持使能）"
                )
            raise TimeoutError(f"末端位姿直达超时（>{timeout_s:.0f}s，请确认目标在可达范围内）")

    def _set_gripper_direct(self, width_mm: float, effort: float = 0.6) -> None:
        self._ensure_can_ready()
        w_mm = max(0.0, min(self.gripper_max_mm, float(width_mm)))
        eff = int(round(max(0.1, min(1.0, float(effort))) * 2000.0))
        with self._can_lock:
            self.piper.MotionCtrl_2(0x01, 0x01, self.speed_pct, 0x00)
            self.piper.GripperCtrl(int(round(w_mm * 1000.0)), eff, 0x01, 0x00)
        time.sleep(0.6)

    def _detect_tag_base_T(self, tag_id: int, timeout_s: float = 8.0) -> np.ndarray:
        if not self.det_cli.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("/detector/detect 服务未就绪（detector_node 未运行？）")
        now = self.get_clock().now().nanoseconds * 1e-9
        req = Detect.Request()
        req.min_stamp_sec = max(0.0, now - 0.6)
        req.want_ids = [int(tag_id)]
        req.wait_timeout_s = max(1.0, timeout_s - 0.5)
        fut = self.det_cli.call_async(req)
        dl = time.monotonic() + timeout_s
        while not fut.done():
            if self._cancel_event.is_set():
                raise RuntimeError("任务已被安全中断")
            if time.monotonic() > dl:
                raise TimeoutError("检测 tag 超时")
            time.sleep(0.02)
        res = fut.result()
        if not res.success or not res.detections.detections:
            raise RuntimeError(f"未检测到 tag {tag_id}：{res.message}")
        d = res.detections.detections[0]
        p, q = d.pose_cam.pose.position, d.pose_cam.pose.orientation
        stamp = float(d.pose_cam.header.stamp.sec) + float(d.pose_cam.header.stamp.nanosec) * 1e-9
        if stamp <= 0.0:
            stamp = float(res.detections.header.stamp.sec) + float(res.detections.header.stamp.nanosec) * 1e-9
        T_cam = make_T((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        T_base = self._cam_to_base_T(T_cam, stamp)
        if T_base is None:
            raise RuntimeError("手眼变换失败：未加载 handeye.yaml 或无机械臂位姿")
        return T_base

    def _detect_tag_base(self, tag_id: int, timeout_s: float = 8.0) -> tuple[float, float, float]:
        T_base = self._detect_tag_base_T(tag_id, timeout_s=timeout_s)
        return float(T_base[0, 3]), float(T_base[1, 3]), float(T_base[2, 3])

    def survey_pot_target(
        self,
        *,
        target_id: str,
        pot_tag_id: int = 2,
        target_tag_id: int = 3,
        z_offset_m: float = 0.0,
        samples: int = 5,
        note: str = "",
    ) -> tuple[bool, str, dict | None]:
        """相机同时看锅 tag 与目标 tag，计算 T_pot_target = inv(T_cam_pot) @ T_cam_target 并保存。"""
        tid = str(target_id).strip()
        if not tid:
            return False, "请填写该放置位置的 ID / 名称（如：清汤锅 / slot_1）", None
        if int(pot_tag_id) == int(target_tag_id):
            return False, "锅 tag ID 与目标 tag ID 不能相同", None
        if not (-0.15 <= float(z_offset_m) <= 0.25):
            return False, f"释放额外高度偏置 Z={z_offset_m}m 超出合理范围 (-0.15 ~ 0.25 米)，请检查是否把 Tag ID 填错到了 Z 偏置框！", None

        n_need = max(1, min(15, int(samples)))
        ts_list: list[np.ndarray] = []
        qs_list: list[np.ndarray] = []
        deadline = time.monotonic() + 8.0
        last_stamp = -1.0

        while len(ts_list) < n_need and time.monotonic() < deadline:
            with self._lock:
                det = self._last_det
            if det and det["stamp"] > last_stamp:
                last_stamp = det["stamp"]
                by_id = {int(it["id"]): it["T_cam"] for it in det["items"]}
                if int(pot_tag_id) in by_id and int(target_tag_id) in by_id:
                    T_cam_pot = by_id[int(pot_tag_id)]
                    T_cam_tgt = by_id[int(target_tag_id)]
                    T_pot_tgt = np.linalg.inv(T_cam_pot) @ T_cam_tgt
                    t_vec = T_pot_tgt[:3, 3].copy()
                    r, pi, y = rot_to_rpy_rad(T_pot_tgt[:3, :3])
                    q_vec = np.array(rpy_to_quat(r, pi, y), dtype=float)
                    if qs_list and float(np.dot(q_vec, qs_list[0])) < 0.0:
                        q_vec = -q_vec
                    ts_list.append(t_vec)
                    qs_list.append(q_vec)
            time.sleep(0.08)

        if not ts_list:
            return (
                False,
                f"未同时检测到锅 tag {pot_tag_id} 与目标 tag {target_tag_id}，请确认两个标签均清晰在画面中",
                None,
            )

        mean_t = np.mean(np.stack(ts_list, axis=0), axis=0)
        mean_q = np.mean(np.stack(qs_list, axis=0), axis=0)
        q_norm = float(np.linalg.norm(mean_q))
        if q_norm < 1e-9:
            mean_q = np.array([0.0, 0.0, 0.0, 1.0])
        else:
            mean_q = mean_q / q_norm

        entry = self.pot_target_store.save(
            tid,
            pot_tag_id=int(pot_tag_id),
            target_tag_id=int(target_tag_id),
            position_m=[float(v) for v in mean_t],
            orientation_xyzw=[float(v) for v in mean_q],
            z_offset_m=float(z_offset_m),
            samples=len(ts_list),
            note=note,
        )
        self.cfg_store.update({"pot_tag_id": int(pot_tag_id), "active_pot_target_id": tid})
        msg = (
            f"已测绘并保存锅目标「{tid}」（采集 {len(ts_list)} 帧 | "
            f"tag {pot_tag_id}→{target_tag_id} | Δxyz={entry['position_mm']} mm）"
        )
        self._log_task(msg)
        return True, msg, entry

    def apply_pot_target_to_hotpotos(self, target_id: str) -> tuple[bool, str]:
        item = self.pot_target_store.get(target_id)
        if item is None:
            return False, f"未找到已测绘的锅目标 ID：{target_id}"
        if not self.hotpotos_yaml.is_file():
            return False, f"未找到 HotpotOS 配置文件：{self.hotpotos_yaml}"
        raw = yaml.safe_load(self.hotpotos_yaml.read_text(encoding="utf-8")) or {}
        off = item.get("tag_offset_m") or [0.0, 0.0, 0.0]
        T_rel = make_T(item["position_m"], item["orientation_xyzw"]) @ make_T(off, (0.0, 0.0, 0.0, 1.0))
        pos = [float(v) for v in T_rel[:3, 3]]
        pos[2] = round(float(pos[2]) + float(item.get("z_offset_m", 0.0)), 5)
        raw["pot_tag_id"] = int(item["pot_tag_id"])
        raw["tag_to_release"] = {
            "position_m": [round(float(v), 5) for v in pos],
            "orientation_xyzw": [round(float(v), 6) for v in item["orientation_xyzw"]],
        }
        self.hotpotos_yaml.write_text(yaml.safe_dump(raw, sort_keys=False, allow_unicode=True), encoding="utf-8")
        self.cfg_store.update({"pot_tag_id": int(item["pot_tag_id"]), "active_pot_target_id": item["id"]})
        return True, f"已将锅目标「{item['id']}」（pot_tag={item['pot_tag_id']}，Δxyz={[round(v*1000,1) for v in pos]}mm）同步到 HotpotOS planner_real.yaml"

    # ------------------------------------------------------------------
    # 任务调度（单任务互斥）
    # ------------------------------------------------------------------
    def _start_task(self, name: str, fn) -> tuple[bool, str]:
        if not self._task_lock.acquire(blocking=False):
            return False, "已有任务正在运行，请等待完成或先点击安全停机"
        self._cancel_event.clear()
        with self._lock:
            self._task_state["running"] = True
            self._task_state["name"] = name
            self._task_state["ok"] = True
            self._task_state["stage"] = "启动中"
            self._task_state["message"] = f"开始任务：{name}"
            self._task_state["logs"] = []

        def worker():
            try:
                fn()
                self._log_task(f"✓ 任务完成：{name}", "已完成")
                with self._lock:
                    self._task_state["ok"] = True
            except Exception as exc:
                self._log_task(f"✗ 任务失败：{exc}", "失败")
                with self._lock:
                    self._task_state["ok"] = False
            finally:
                with self._lock:
                    self._task_state["running"] = False
                self._task_lock.release()

        threading.Thread(target=worker, daemon=True).start()
        return True, f"已启动任务：{name}"

    def start_gripper_task(self, width_mm: float, effort: float = 0.6) -> tuple[bool, str]:
        def run():
            self._log_task(f"调整夹爪到 {width_mm:.1f} mm（力矩 {effort:.2f}）...", "执行夹爪")
            self._set_gripper_direct(width_mm, effort)
            self._log_task(f"夹爪已调整到 {width_mm:.1f} mm")

        return self._start_task(f"调整夹爪 ({width_mm:.0f}mm)", run)

    def start_goto_pose_task(self, pose_name: str, speed_pct: int | None = None) -> tuple[bool, str]:
        item = self.pose_store.get(pose_name)
        if item is None:
            return False, f"未找到已保存位置：{pose_name}"
        transit_spd = int(self.cfg_store.get_all().get("transit_speed_pct", 45))
        spd = transit_spd if speed_pct is None else max(transit_spd, min(80, int(speed_pct)))
        jdeg = list(item["joints_deg"])

        def run():
            self._log_task(f"关节直达「{pose_name}」{jdeg}°（速度 {spd}%，不走 MoveIt）...", "直达位置")
            self._move_joints_direct(jdeg, spd)

        return self._start_task(f"回到位置「{pose_name}」", run)

    def start_pick_task(self, params: dict) -> tuple[bool, str]:
        # 每次启动夹持任务时同步落盘右侧共用参数，确保与 HotpotOS 完整任务完全一致
        patch = {}
        for k in ("grasp_z_m", "pre_z_m", "lift_z_m", "pot_above_z_m", "place_z_m", "open_mm", "close_mm", "speed_pct"):
            if k in params and params[k] not in ("", None):
                patch[k] = params[k]
        if all(k in params for k in ("roll_deg", "pitch_deg", "yaw_deg")):
            patch["ros_topdown_rpy_deg"] = [float(params["roll_deg"]), float(params["pitch_deg"]), float(params["yaw_deg"])]
        if patch:
            self.cfg_store.update(patch)
            self._sync_shared_to_hotpotos_yaml()
        cfg = self.cfg_store.get_all()
        tag_id = int(params.get("tag_id", 3))
        grasp_z = float(cfg["grasp_z_m"])
        pre_z = float(cfg["pre_z_m"])
        lift_z = float(cfg["lift_z_m"])
        pot_above_z = float(cfg["pot_above_z_m"])
        place_z = float(cfg["place_z_m"])
        place_pose = str(params.get("place_pose", "")).strip()
        place_pot_target_id = str(params.get("place_pot_target_id", "")).strip()
        rpy = list(cfg.get("ros_topdown_rpy_deg", [180.0, 0.0, -90.0]))
        open_mm = float(cfg["open_mm"])
        close_mm = float(cfg["close_mm"])
        spd = max(1, min(50, int(cfg.get("speed_pct", self.speed_pct))))

        def run():
            self._log_task(f"1/5 检测目标 tag {tag_id} 并手眼变换...", "视觉检测")
            x, y, z = self._detect_tag_base(tag_id)
            grasp_h = max(z + grasp_z, self.min_z_m)
            pre_h = max(grasp_h + pre_z, grasp_h + 0.01)
            self._log_task(
                f"tag {tag_id} 基座坐标=({x*1000:.1f}, {y*1000:.1f}, {z*1000:.1f})mm | "
                f"预抓取Z={pre_h*1000:.1f}mm 抓取Z={grasp_h*1000:.1f}mm 抬升偏置={lift_z*1000:.0f}mm 姿态RPY={rpy}°"
            )

            self._log_task(f"2/5 张开夹爪到 {open_mm:.0f} mm...", "张开夹爪")
            self._set_gripper_direct(open_mm)

            self._log_task(f"3/5 移动到目标上方预抓取点（Z={pre_h*1000:.1f}mm）...", "到达预抓取点")
            self._move_tcp_direct((x, y, pre_h), tuple(rpy), spd)

            self._log_task(f"4/5 下探到抓取点（Z={grasp_h*1000:.1f}mm）并闭合夹爪到 {close_mm:.0f}mm...", "下探夹持")
            self._move_tcp_direct((x, y, grasp_h), tuple(rpy), max(10, spd))
            self._set_gripper_direct(close_mm)

            if lift_z > 1e-4:
                lift_h = grasp_h + lift_z
                self._log_task(f"5/5 抬升到安全高度（Z={lift_h*1000:.1f}mm，抬升量 {lift_z*1000:.0f}mm）...", "抬升")
                self._move_tcp_direct((x, y, lift_h), tuple(rpy), spd)
            else:
                self._log_task("5/5 抬升偏置为 0，跳过额外抬升", "抬升")

            if place_pot_target_id:
                pt = self.pot_target_store.get(place_pot_target_id)
                if pt is None:
                    raise RuntimeError(f"未找到已测绘的锅目标 ID：「{place_pot_target_id}」")
                pot_tag = int(pt["pot_tag_id"])
                hp_cfg = self.read_hotpotos_config()
                if hp_cfg.get("exists") and hp_cfg.get("pot_view_joints_deg"):
                    # 如配置了看锅位且非全零，先到看锅位再识别锅 tag
                    pv = hp_cfg["pot_view_joints_deg"]
                    if any(abs(v) > 0.1 for v in pv):
                        self._log_task(f"移动到看锅视角以检测锅 tag {pot_tag}...", "看锅检测")
                        self._move_joints_direct(pv, spd)
                        time.sleep(0.4)
                self._log_task(f"检测锅基准 tag {pot_tag} 并换算目标「{place_pot_target_id}」...", "锅目标换算")
                T_base_pot = self._detect_tag_base_T(pot_tag)
                off = pt.get("tag_offset_m") or [0.0, 0.0, 0.0]
                T_pot_tgt = make_T(pt["position_m"], pt["orientation_xyzw"]) @ make_T(off, (0.0, 0.0, 0.0, 1.0))
                T_base_tgt = T_base_pot @ T_pot_tgt
                tx, ty, tz = [float(v) for v in T_base_tgt[:3, 3]]
                drop_z = max(tz + float(pt.get("z_offset_m", 0.0)) + place_z, self.min_z_m)
                above_z = drop_z + max(pot_above_z, 0.01)
                self._log_task(
                    f"锅目标「{place_pot_target_id}」基座坐标=({tx*1000:.1f}, {ty*1000:.1f}, {drop_z*1000:.1f})mm，"
                    f"先到锅上方 +{pot_above_z*1000:.0f}mm（Z={above_z*1000:.1f}mm）再下放",
                    "移至锅上方",
                )
                self._move_tcp_direct((tx, ty, above_z), tuple(rpy), spd)
                self._log_task(f"下探到锅放置点（Z={drop_z*1000:.1f}mm）并松爪...", "锅内放下")
                self._move_tcp_direct((tx, ty, drop_z), tuple(rpy), max(10, spd))
                self._set_gripper_direct(open_mm)
                if lift_z > 1e-4:
                    retreat_z = drop_z + lift_z
                    self._move_tcp_direct((tx, ty, retreat_z), tuple(rpy), spd)
                self._log_task(f"已在锅目标「{place_pot_target_id}」完成放下")
            elif place_pose:
                item = self.pose_store.get(place_pose)
                if item is None:
                    raise RuntimeError(f"放置位置「{place_pose}」不存在")
                self._log_task(f"移动到放置位置「{place_pose}」...", "移至放置位")
                self._move_joints_direct(item["joints_deg"], spd)
                if abs(place_z) > 1e-4 and self._flange_T is not None:
                    cur_tcp = self._flange_T @ self.T_flange_tcp
                    px, py, pz = [float(v) for v in cur_tcp[:3, 3]]
                    cur_rpy = [math.degrees(v) for v in rot_to_rpy_rad(cur_tcp[:3, :3])]
                    target_pz = max(pz - abs(place_z), self.min_z_m)
                    self._log_task(f"下探放下偏置（Z={target_pz*1000:.1f}mm）...", "放下")
                    self._move_tcp_direct((px, py, target_pz), tuple(cur_rpy), spd)
                self._set_gripper_direct(open_mm)
                self._log_task(f"已在「{place_pose}」松爪放下")

        title = f"夹持一次 (tag {tag_id}" + (f" → 锅目标 {place_pot_target_id})" if place_pot_target_id else ")")
        return self._start_task(title, run)

    # ------------------------------------------------------------------
    # HotpotOS 联调配置与任务监视
    # ------------------------------------------------------------------
    def _on_hotpotos_feedback(self, msg: String) -> None:
        try:
            fb = json.loads(msg.data)
        except Exception:
            return
        ts = datetime.now().strftime("%H:%M:%S")
        st = fb.get("status", "")
        stage = fb.get("stage", "")
        sub = fb.get("sub_stage", "")
        err = fb.get("error_code", "")
        text = fb.get("message", "")
        tag = fb.get("food_tag_id", "")
        tid = str(fb.get("task_id", ""))[:8]
        line = f"[{ts}] #{tid} tag={tag} {st}"
        if stage:
            line += f" | {stage}" + (f"/{sub}" if sub else "")
        if err:
            line += f" [{err}]"
        if text:
            line += f" - {text}"
        with self._lock:
            prev = self._hotpotos_current
            self._hotpotos_current = fb
            if not self._hotpotos_history or self._hotpotos_history[-1].split("] ", 1)[-1] != line.split("] ", 1)[-1]:
                self._hotpotos_history.append(line)
                self._hotpotos_history = self._hotpotos_history[-30:]
            if prev is None or prev.get("stage") != stage or prev.get("status") != st:
                self._task_state["logs"].append(f"[HotpotOS] {line}")
                self._task_state["logs"] = self._task_state["logs"][-40:]

    def _read_pot_slots_state(self) -> dict:
        if not self.pot_slots_state_path.is_file():
            return {"occupied": {}, "priority": [], "forced_slot_id": ""}
        try:
            raw = json.loads(self.pot_slots_state_path.read_text(encoding="utf-8"))
            if not isinstance(raw, dict):
                return {"occupied": {}, "priority": [], "forced_slot_id": ""}
            occ = raw.get("occupied", {})
            prio = raw.get("priority", [])
            return {
                "occupied": {str(k): int(v) for k, v in occ.items()} if isinstance(occ, dict) else {},
                "priority": [str(x) for x in prio] if isinstance(prio, list) else [],
                "forced_slot_id": str(raw.get("forced_slot_id", "") or "").strip(),
            }
        except Exception:
            return {"occupied": {}, "priority": [], "forced_slot_id": ""}

    def _write_pot_slots_state(self, st: dict) -> None:
        self.pot_slots_state_path.parent.mkdir(parents=True, exist_ok=True)
        self.pot_slots_state_path.write_text(json.dumps(st, ensure_ascii=False, indent=2), encoding="utf-8")

    def read_pot_slots_occupied(self) -> dict[str, int]:
        return self._read_pot_slots_state()["occupied"]

    def get_ordered_pot_targets(self) -> tuple[list[dict], list[str], dict[str, int]]:
        all_items = self.pot_target_store.list_all()
        by_id = {it["id"]: it for it in all_items}
        st = self._read_pot_slots_state()
        prio = [sid for sid in st["priority"] if sid in by_id]
        for it in all_items:
            if it["id"] not in prio:
                prio.append(it["id"])
        ordered = [by_id[sid] for sid in prio]
        occ = {k: v for k, v in st["occupied"].items() if k in by_id}
        return ordered, prio, occ

    def set_pot_slot_priority(self, priority: list[str]) -> tuple[bool, str]:
        all_ids = [it["id"] for it in self.pot_target_store.list_all()]
        cleaned = [str(x).strip() for x in priority if str(x).strip() in all_ids]
        for sid in all_ids:
            if sid not in cleaned:
                cleaned.append(sid)
        st = self._read_pot_slots_state()
        st["priority"] = cleaned
        self._write_pot_slots_state(st)
        return True, f"已保存锅位优先级表：{' → '.join(cleaned)}"

    def reset_pot_slots(self, slot_id: str = "") -> tuple[bool, str]:
        st = self._read_pot_slots_state()
        occ = st["occupied"]
        sid = str(slot_id or "").strip()
        if sid:
            occ.pop(sid, None)
            msg = f"已将锅位「{sid}」重置为空闲"
        else:
            st["occupied"] = {}
            st["forced_slot_id"] = ""
            msg = "已将全部锅位重置为空闲"
        self._write_pot_slots_state(st)
        return True, msg

    def read_hotpotos_config(self) -> dict:
        if not self.hotpotos_yaml.is_file():
            return {"exists": False, "path": str(self.hotpotos_yaml)}
        raw = yaml.safe_load(self.hotpotos_yaml.read_text(encoding="utf-8")) or {}
        pot_rad = [float(v) for v in raw.get("pot_view_joints_rad", [0.0] * 6)]
        food_rad = [float(v) for v in raw.get("food_view_joints_rad", [0.0] * 6)]
        serve_rad = [float(v) for v in raw.get("serve_pose_joints_rad", [])] if isinstance(raw.get("serve_pose_joints_rad"), list) else []
        serve_wps_rad = raw.get("serve_waypoints_joints_rad") if isinstance(raw.get("serve_waypoints_joints_rad"), list) else []
        serve_wp_names = [str(x) for x in raw.get("serve_waypoint_names", [])] if isinstance(raw.get("serve_waypoint_names"), list) else []
        ret1_rad = [float(v) for v in raw.get("retrieve_view_1_joints_rad", [])] if isinstance(raw.get("retrieve_view_1_joints_rad"), list) else []
        ret2_rad = [float(v) for v in raw.get("retrieve_view_2_joints_rad", [])] if isinstance(raw.get("retrieve_view_2_joints_rad"), list) else []
        rel = raw.get("tag_to_release") or {}
        rel_pos = [round(float(v) * 1000.0, 1) for v in rel.get("position_m", [0.0, 0.0, 0.15])[:3]]
        return {
            "exists": True,
            "path": str(self.hotpotos_yaml),
            "pot_tag_id": int(raw.get("pot_tag_id", 2)),
            "food_tag_ids": [int(v) for v in raw.get("food_tag_ids", [])],
            "pot_view_joints_deg": [round(math.degrees(v), 2) for v in pot_rad],
            "food_view_joints_deg": [round(math.degrees(v), 2) for v in food_rad],
            "serve_pose_joints_deg": [round(math.degrees(v), 2) for v in serve_rad],
            "serve_waypoint_names": serve_wp_names,
            "serve_waypoints_count": len(serve_wps_rad) if serve_wps_rad else (1 if len(serve_rad) == 6 else 0),
            "retrieve_view_1_joints_deg": [round(math.degrees(v), 2) for v in ret1_rad],
            "retrieve_view_2_joints_deg": [round(math.degrees(v), 2) for v in ret2_rad],
            "pot_view_name": self._hotpotos_view_names["pot_view_name"],
            "food_view_name": self._hotpotos_view_names["food_view_name"],
            "serve_pose_name": self._hotpotos_view_names["serve_pose_name"],
            "retrieve_view_1_name": self._hotpotos_view_names["retrieve_view_1_name"],
            "retrieve_view_2_name": self._hotpotos_view_names["retrieve_view_2_name"],
            "active_pot_target_id": self.cfg_store.get_all().get("active_pot_target_id", ""),
            "tag_to_release_mm": rel_pos,
            "clearance_m": float(raw.get("clearance_m", 0.12)),
            "speed_ratio": float(raw.get("speed_ratio", 0.3)),
        }

    def save_hotpotos_config(self, body: dict) -> tuple[bool, str]:
        if not self.hotpotos_yaml.is_file():
            return False, f"未找到 HotpotOS 配置文件：{self.hotpotos_yaml}"
        raw = yaml.safe_load(self.hotpotos_yaml.read_text(encoding="utf-8")) or {}

        if "pot_tag_id" in body and body["pot_tag_id"] != "":
            raw["pot_tag_id"] = int(body["pot_tag_id"])
        if "food_tag_ids" in body:
            raw["food_tag_ids"] = [int(v) for v in body["food_tag_ids"]]
        if "clearance_m" in body and body["clearance_m"] != "":
            raw["clearance_m"] = float(body["clearance_m"])
        if "speed_ratio" in body and body["speed_ratio"] != "":
            sr = min(max(float(body["speed_ratio"]), 0.05), 0.5)
            raw["speed_ratio"] = sr
            self.speed_pct = max(1, min(50, int(round(sr * 100.0))))
            self.cfg_store.update({"speed_pct": self.speed_pct})

        pot_name = str(body.get("pot_view_name", "")).strip()
        if pot_name:
            item = self.pose_store.get(pot_name)
            if item is None:
                return False, f"视角 1 位置「{pot_name}」不存在"
            raw["pot_view_joints_rad"] = [round(math.radians(v), 5) for v in item["joints_deg"]]
            self._hotpotos_view_names["pot_view_name"] = pot_name

        food_name = str(body.get("food_view_name", "")).strip()
        if food_name:
            item = self.pose_store.get(food_name)
            if item is None:
                return False, f"视角 2 位置「{food_name}」不存在"
            raw["food_view_joints_rad"] = [round(math.radians(v), 5) for v in item["joints_deg"]]
            self._hotpotos_view_names["food_view_name"] = food_name

        if "serve_waypoint_names" in body and isinstance(body["serve_waypoint_names"], list):
            wp_names = [str(x).strip() for x in body["serve_waypoint_names"] if str(x).strip()]
            wp_rads: list[list[float]] = []
            for wn in wp_names:
                item = self.pose_store.get(wn)
                if item is None:
                    return False, f"取出路径点「{wn}」不存在"
                wp_rads.append([round(math.radians(v), 5) for v in item["joints_deg"]])
            raw["serve_waypoint_names"] = wp_names
            raw["serve_waypoints_joints_rad"] = wp_rads
            if wp_rads:
                raw["serve_pose_joints_rad"] = wp_rads[-1]
                self._hotpotos_view_names["serve_pose_name"] = wp_names[-1]
            else:
                raw.pop("serve_pose_joints_rad", None)
                self._hotpotos_view_names["serve_pose_name"] = ""
        else:
            serve_name = str(body.get("serve_pose_name", "")).strip()
            if serve_name:
                item = self.pose_store.get(serve_name)
                if item is None:
                    return False, f"出菜固定位「{serve_name}」不存在"
                rad = [round(math.radians(v), 5) for v in item["joints_deg"]]
                raw["serve_pose_joints_rad"] = rad
                raw["serve_waypoint_names"] = [serve_name]
                raw["serve_waypoints_joints_rad"] = [rad]
                self._hotpotos_view_names["serve_pose_name"] = serve_name

        for key_name, yaml_key, label in (
            ("retrieve_view_1_name", "retrieve_view_1_joints_rad", "取出观测位 1"),
            ("retrieve_view_2_name", "retrieve_view_2_joints_rad", "取出观测位 2"),
        ):
            vname = str(body.get(key_name, "")).strip()
            if vname:
                item = self.pose_store.get(vname)
                if item is None:
                    return False, f"{label}「{vname}」不存在"
                raw[yaml_key] = [round(math.radians(v), 5) for v in item["joints_deg"]]
                self._hotpotos_view_names[key_name] = vname

        pot_target_id = str(body.get("pot_target_id", "")).strip()
        if pot_target_id:
            pt = self.pot_target_store.get(pot_target_id)
            if pt is None:
                return False, f"锅目标位置 ID「{pot_target_id}」不存在"
            off = pt.get("tag_offset_m") or [0.0, 0.0, 0.0]
            T_rel = make_T(pt["position_m"], pt["orientation_xyzw"]) @ make_T(off, (0.0, 0.0, 0.0, 1.0))
            pos = [float(v) for v in T_rel[:3, 3]]
            pos[2] = round(float(pos[2]) + float(pt.get("z_offset_m", 0.0)), 5)
            raw["pot_tag_id"] = int(pt["pot_tag_id"])
            raw["tag_to_release"] = {
                "position_m": [round(float(v), 5) for v in pos],
                "orientation_xyzw": [round(float(v), 6) for v in pt["orientation_xyzw"]],
            }
            self.cfg_store.update({"pot_tag_id": int(pt["pot_tag_id"]), "active_pot_target_id": pt["id"]})

        self.hotpotos_yaml.write_text(yaml.safe_dump(raw, sort_keys=False, allow_unicode=True), encoding="utf-8")
        return True, "已落盘 HotpotOS planner_real.yaml（Task Manager 每次接单自动热重载，无需重启）"

    def submit_hotpotos_task(self, food_tag_id: int, pot_target_id: str = "", action: str = "place") -> tuple[bool, str]:
        try:
            self._ensure_can_ready()
        except Exception as exc:
            return False, str(exc)
        pt_id = str(pot_target_id or "").strip()
        if action == "place":
            st = self._read_pot_slots_state()
            if pt_id:
                ok, msg = self.apply_pot_target_to_hotpotos(pt_id)
                if not ok:
                    return False, msg
                st["forced_slot_id"] = pt_id
            else:
                st["forced_slot_id"] = ""
            self._write_pot_slots_state(st)
        if self.hotpotos_submit_pub.get_subscription_count() <= 0:
            return False, "HotpotOS Task Manager 未在线（请先启动 python3 -m hotpotos.real_task_manager）"
        tid = str(uuid.uuid4())
        payload: dict = {"task_id": tid, "food_tag_id": int(food_tag_id)}
        if action == "retrieve":
            payload["action"] = "retrieve"
        self.hotpotos_submit_pub.publish(String(data=json.dumps(payload)))
        act_lbl = "取出" if action == "retrieve" else "下锅"
        extra = f", pot_target={pt_id}" if (pt_id and action == "place") else ""
        self._log_task(f"已向 HotpotOS 下发{act_lbl}任务 #{tid[:8]}（food_tag_id={food_tag_id}{extra}）")
        return True, f"已向 HotpotOS 下发{act_lbl}任务 #{tid[:8]}（tag {food_tag_id}{extra}）"

    # ------------------------------------------------------------------
    # 相机曝光守护（防 USB 闪断重连恢复出厂自动曝光）
    # ------------------------------------------------------------------
    def _call_srv_sync(self, cli, req, timeout_s: float = 1.5):
        if cli is None or not cli.wait_for_service(timeout_sec=min(timeout_s, 0.5)):
            return None
        fut = cli.call_async(req)
        dl = time.monotonic() + timeout_s
        while not fut.done():
            if self._cam_stop_evt.is_set() or time.monotonic() > dl:
                return None
            time.sleep(0.02)
        try:
            return fut.result()
        except Exception:
            return None

    def _apply_camera_hw(self, *, auto_exposure: bool, exposure: int, gain: int) -> bool:
        ok = False
        r_ae = self._call_srv_sync(self._cam_set_ae_cli, SetBool.Request(data=bool(auto_exposure)), 1.5)
        if r_ae is not None and r_ae.success:
            ok = True
        if not auto_exposure and ObSetInt32 is not None:
            r_exp = self._call_srv_sync(self._cam_set_exp_cli, ObSetInt32.Request(data=int(exposure)), 1.5)
            r_gain = self._call_srv_sync(self._cam_set_gain_cli, ObSetInt32.Request(data=int(gain)), 1.5)
            self._call_srv_sync(self._cam_set_awb_cli, SetBool.Request(data=True), 1.0)
            ok = bool((r_exp and r_exp.success) or (r_gain and r_gain.success))
        return ok

    def apply_camera_settings(self, body: dict) -> tuple[bool, str]:
        cfg = self.cfg_store.update(body)
        ae = bool(cfg["cam_auto_exposure"])
        exp = int(cfg["cam_exposure"])
        gain = int(cfg["cam_gain"])
        guard = bool(cfg["cam_guard_enabled"])
        ok = self._apply_camera_hw(auto_exposure=ae, exposure=exp, gain=gain)
        with self._lock:
            if ok and not ae:
                self._cam_live["exposure"] = exp
                self._cam_live["gain"] = gain
        mode_txt = "自动曝光" if ae else f"手动曝光={exp}, 增益={gain}"
        guard_txt = "守护开" if guard else "守护关"
        if not ok:
            return False, f"配置已保存（{mode_txt} / {guard_txt}），但相机曝光服务暂未响应（待相机在线后守护将自动下发）"
        return True, f"已应用并保存相机参数：{mode_txt}（{guard_txt}）"

    def _camera_guard_loop(self) -> None:
        time.sleep(2.5)
        while not self._cam_stop_evt.is_set():
            try:
                cfg = self.cfg_store.get_all()
                if ObGetInt32 is not None:
                    r_exp = self._call_srv_sync(self._cam_get_exp_cli, ObGetInt32.Request(), 1.2)
                    r_gain = self._call_srv_sync(self._cam_get_gain_cli, ObGetInt32.Request(), 1.2)
                    cur_exp = int(r_exp.data) if (r_exp and r_exp.success) else None
                    cur_gain = int(r_gain.data) if (r_gain and r_gain.success) else None
                    with self._lock:
                        if cur_exp is not None:
                            self._cam_live["exposure"] = cur_exp
                        if cur_gain is not None:
                            self._cam_live["gain"] = cur_gain
                        self._cam_live["last_check"] = datetime.now().strftime("%H:%M:%S")

                    if bool(cfg.get("cam_guard_enabled", True)) and not bool(cfg.get("cam_auto_exposure", False)):
                        tgt_exp = int(cfg.get("cam_exposure", 60))
                        tgt_gain = int(cfg.get("cam_gain", 24))
                        if (cur_exp is not None and cur_exp != tgt_exp) or (cur_gain is not None and cur_gain != tgt_gain):
                            if self._apply_camera_hw(auto_exposure=False, exposure=tgt_exp, gain=tgt_gain):
                                with self._lock:
                                    self._cam_live["exposure"] = tgt_exp
                                    self._cam_live["gain"] = tgt_gain
                                    self._cam_live["guard_recoveries"] += 1
                                msg = f"[相机守护] 检测到曝光重置 (exp={cur_exp}→{tgt_exp}, gain={cur_gain}→{tgt_gain})，已自动恢复"
                                self.get_logger().warn(msg)
                                self._log_task(msg)
            except Exception:
                pass
            self._cam_stop_evt.wait(5.0)

    # ------------------------------------------------------------------
    # 标准 /control/* ROS 2 Services & Actions（直连 HotpotOS）
    # ------------------------------------------------------------------
    def _srv_transform(self, req: Transform.Request, res: Transform.Response):
        p, q = req.pose_in.pose.position, req.pose_in.pose.orientation
        stamp = float(req.pose_in.header.stamp.sec) + float(req.pose_in.header.stamp.nanosec) * 1e-9
        if stamp <= 0.0:
            res.success, res.message = False, "R3 拒绝：pose_in.header.stamp 缺失"
            return res
        T_base = self._cam_to_base_T(make_T((p.x, p.y, p.z), (q.x, q.y, q.z, q.w)), stamp)
        if T_base is None:
            res.success, res.message = False, "手眼变换失败（缺少 handeye.yaml 或法兰缓冲）"
            return res
        out = PoseStamped()
        out.header.stamp = req.pose_in.header.stamp
        out.header.frame_id = "base_link"
        out.pose.position.x, out.pose.position.y, out.pose.position.z = [float(v) for v in T_base[:3, 3]]
        r, pi, y = rot_to_rpy_rad(T_base[:3, :3])
        qx, qy, qz, qw = rpy_to_quat(r, pi, y)
        out.pose.orientation.x, out.pose.orientation.y, out.pose.orientation.z, out.pose.orientation.w = qx, qy, qz, qw
        res.success, res.pose_out, res.message = True, out, "ok"
        return res

    def _srv_gripper(self, req: GripperCmd.Request, res: GripperCmd.Response):
        try:
            self._set_gripper_direct(float(req.width_m) * 1000.0, float(req.effort or 0.6))
            res.success, res.message = True, f"夹爪已到 {req.width_m*1000:.1f}mm"
        except Exception as exc:
            res.success, res.message = False, str(exc)
        return res

    def _srv_stop(self, _req: Trigger.Request, res: Trigger.Response):
        ok, msg = self.safe_stop()
        res.success, res.message = ok, msg
        return res

    def _ac_cancel(self, _gh):
        self.safe_stop()
        return CancelResponse.ACCEPT

    def _ac_move_joints(self, gh):
        res = MoveJoints.Result()
        with self._task_lock:
            self._cancel_event.clear()
            target_deg = [math.degrees(float(v)) for v in gh.request.joints_rad[:6]]
            req_spd = int(round(float(gh.request.speed_ratio or 0.15) * 100.0))
            transit_spd = int(self.cfg_store.get_all().get("transit_speed_pct", 45))
            spd = max(10, min(80, max(req_spd, transit_spd)))
            settle = float(gh.request.settle_sec) if gh.request.settle_sec > 0 else 0.6
            settle = max(min(settle, 1.0), 0.6)
            try:
                self._log_task(f"[ROS Action] move_joints -> {[round(v, 1) for v in target_deg]}° ({spd}%, 停稳 {settle:.1f}s)", "ROS 关节运动")
                self._move_joints_direct(target_deg, spd)
                time.sleep(settle)
                res.success, res.message = True, "ok"
                gh.succeed()
            except Exception as exc:
                res.success, res.message = False, str(exc)
                (gh.canceled if self._cancel_event.is_set() else gh.abort)()
        return res

    def _ac_go_home(self, gh):
        res = GoHome.Result()
        with self._task_lock:
            self._cancel_event.clear()
            home = self.pose_store.get("home") or {"joints_deg": [0.0] * 6}
            req_spd = int(round(float(gh.request.speed_ratio or 0.15) * 100.0))
            transit_spd = int(self.cfg_store.get_all().get("transit_speed_pct", 45))
            spd = max(10, min(80, max(req_spd, transit_spd)))
            try:
                self._log_task(f"[ROS Action] go_home ({spd}%)", "ROS 回零")
                self._move_joints_direct(home["joints_deg"], spd)
                res.success, res.message = True, "ok"
                gh.succeed()
            except Exception as exc:
                res.success, res.message = False, str(exc)
                (gh.canceled if self._cancel_event.is_set() else gh.abort)()
        return res

    def _ac_execute_waypoints(self, gh):
        res = ExecuteWaypoints.Result()
        with self._task_lock:
            self._cancel_event.clear()
            req = gh.request
            spd = max(1, min(50, int(round(float(req.speed_ratio or 0.15) * 100.0))))
            try:
                cfg = self.cfg_store.get_all()
                force_td = bool(cfg.get("ros_force_topdown", True))
                follow_tag_yaw = bool(cfg.get("ros_follow_tag_yaw", True))
                td_rpy = tuple(float(v) for v in cfg.get("ros_topdown_rpy_deg", [180.0, 0.0, 0.0]))
                grasp_z = float(cfg.get("grasp_z_m", 0.03))
                pre_z = float(cfg.get("pre_z_m", 0.02))
                lift_z = float(cfg.get("lift_z_m", 0.04))
                pot_above_z = float(cfg.get("pot_above_z_m", 0.09))
                place_z = float(cfg.get("place_z_m", 0.0))
                open_mm = float(cfg.get("open_mm", 75.0))

                # 先解析全部途径点到 base_link
                parsed: list[tuple[list[float], np.ndarray]] = []
                for idx, wp in enumerate(req.waypoints):
                    if (req.frame or "base").lower() == "camera":
                        p, q = wp.pose.position, wp.pose.orientation
                        st = float(wp.header.stamp.sec) + float(wp.header.stamp.nanosec) * 1e-9
                        if st <= 0.0:
                            st = float(req.header.stamp.sec) + float(req.header.stamp.nanosec) * 1e-9
                        Tb = self._cam_to_base_T(make_T((p.x, p.y, p.z), (q.x, q.y, q.z, q.w)), st)
                        if Tb is None:
                            raise RuntimeError(f"wp#{idx} 相机系转换失败")
                        xyz = [float(v) for v in Tb[:3, 3]]
                        R_wp = Tb[:3, :3]
                    else:
                        p, q = wp.pose.position, wp.pose.orientation
                        xyz = [float(p.x), float(p.y), float(p.z)]
                        R_wp = quat_to_rot((q.x, q.y, q.z, q.w))
                    parsed.append((xyz, R_wp))

                # 语义增强：
                # 1) MOVE_TO_FOOD (2点: above_food, grasp)：
                #    - 下探前自动确认夹爪已张开（避免上次任务失败后夹爪仍闭合）
                #    - 使用世界坐标系竖直 Z 偏置（grasp_z / pre_z），避免标签倾斜导致 XY 漂移
                if len(parsed) == 2:
                    with self._lock:
                        cur_grip = self._gripper_mm
                    if cur_grip < max(open_mm - 12.0, 40.0):
                        self._log_task(f"[ROS Action] 抓取前自动张开夹爪（当前 {cur_grip:.1f}mm → {open_mm:.0f}mm）", "张开夹爪")
                        self._set_gripper_direct(open_mm, 0.6)
                    gx, gy, gz = parsed[1][0]
                    grasp_h = max(gz + grasp_z, self.min_z_m)
                    req_above_delta = parsed[0][0][2] - parsed[1][0][2]
                    # 取出锅内滤网时（HotpotOS 传入 +90mm 悬停），保留 pot_above_z (+90mm) 高位先提起越过锅沿，再垂直下探；
                    # 普通桌面取菜则沿用 pre_z (+20mm)
                    if req_above_delta >= 0.05:
                        pre_h = grasp_h + max(pot_above_z, req_above_delta)
                    else:
                        pre_h = grasp_h + max(pre_z, 0.01)
                    parsed[0][0][2] = pre_h
                    parsed[1][0][2] = grasp_h

                # 2) MOVE_TO_POT (3点: lift_food, above_pot, release)：
                #    - wp#1: 从当前抓取高度仅抬升 lift_z（默认 40mm；若 lift_z<=0 则跳过，防近距拉太高超限）
                #    - wp#2: 直接点到点去锅目标正上方 +pot_above_z（默认 90mm）
                #    - wp#3: 垂直下放到锅目标 release + place_z
                elif len(parsed) == 3:
                    fx, fy, fz = parsed[0][0]
                    rx, ry, rz = parsed[2][0]
                    release_z = max(rz + place_z, self.min_z_m)
                    above_pot_z = release_z + max(pot_above_z, 0.01)
                    # 用当前实际指尖高度 + lift_z 作为抓后抬升（避免用 release_z 叠加拉太高超限）
                    cur_tcp_z = None
                    with self._lock:
                        if self._flange_T is not None:
                            cur_tcp_z = float((self._flange_T @ self.T_flange_tcp)[2, 3])
                    base_food_z = cur_tcp_z if cur_tcp_z is not None else min(fz, release_z)
                    parsed[1][0][:] = [rx, ry, above_pot_z]
                    parsed[2][0][:] = [rx, ry, release_z]
                    if lift_z > 1e-4:
                        parsed[0][0][2] = max(base_food_z + lift_z, self.min_z_m)
                    else:
                        # 跳过多余的 wp#1，直接去锅目标正上方
                        parsed = [parsed[1], parsed[2]]
                    self._log_task(
                        f"[ROS Action] MOVE_TO_POT：先到锅上方 +{pot_above_z*1000:.0f}mm (Z={above_pot_z*1000:.1f}mm)，再下放至 Z={release_z*1000:.1f}mm"
                    )

                # 3) RETURN/retreat (1点)：松爪后先原路垂直上升 pot_above_z（默认 90mm）完全脱离滤网/锅沿，再 go_home
                elif len(parsed) == 1:
                    cur_tcp = None
                    with self._lock:
                        if self._flange_T is not None:
                            cur_tcp = self._flange_T @ self.T_flange_tcp
                    if cur_tcp is not None:
                        cx, cy, cz = [float(v) for v in cur_tcp[:3, 3]]
                        retreat_z = max(cz + max(pot_above_z, 0.05), parsed[0][0][2])
                        parsed[0][0][:] = [cx, cy, retreat_z]
                    else:
                        parsed[0][0][2] = parsed[0][0][2] + max(pot_above_z, 0.05)
                    self._log_task(
                        f"[ROS Action] RETURN 撤离：先原路垂直上升至 Z={parsed[0][0][2]*1000:.1f}mm（完全脱离夹持机构后再回 home）"
                    )

                resolved: list[PoseStamped] = []
                for idx, (xyz, R_wp) in enumerate(parsed):
                    # 保持指尖竖直向下 (Roll=180°, Pitch=0°)，同时严格跟随目标位姿的水平朝向 Yaw（保证滤网挂边与锅沿对齐！）
                    if force_td or float(R_wp[2, 2]) > 0.0:
                        if follow_tag_yaw and math.hypot(float(R_wp[0, 0]), float(R_wp[1, 0])) > 0.15:
                            wp_yaw_deg = math.degrees(math.atan2(float(R_wp[1, 0]), float(R_wp[0, 0])))
                            yaw_deg = ((wp_yaw_deg + td_rpy[2] + 180.0) % 360.0) - 180.0
                            rpy = (td_rpy[0], td_rpy[1], yaw_deg)
                        else:
                            rpy = td_rpy
                    else:
                        rpy = tuple(math.degrees(v) for v in rot_to_rpy_rad(R_wp))

                    self._log_task(
                        f"[ROS Action] wp#{idx+1}/{len(parsed)} -> {[round(v*1000,1) for v in xyz]}mm rpy={[round(v,1) for v in rpy]}°",
                        "ROS 途径点",
                    )
                    gh.publish_feedback(ExecuteWaypoints.Feedback(current_index=idx, total=len(parsed), dist_mm=0.0))
                    self._move_tcp_direct(tuple(xyz), rpy, spd)
                    resolved.append(req.waypoints[idx])
                res.resolved_base = resolved
                res.success, res.message = True, f"全部 {len(resolved)} 点执行完成"
                gh.succeed()
            except Exception as exc:
                res.success, res.message = False, str(exc)
                (gh.canceled if self._cancel_event.is_set() else gh.abort)()
        return res

    def _ac_gripper(self, gh):
        res = Gripper.Result()
        with self._task_lock:
            self._cancel_event.clear()
            try:
                w_mm = float(gh.request.width_m) * 1000.0
                self._log_task(f"[ROS Action] gripper -> {w_mm:.1f}mm", "ROS 夹爪")
                self._set_gripper_direct(w_mm, float(gh.request.effort or 0.6))
                with self._lock:
                    res.actual_width_m = float(self._gripper_mm) * 1e-3
                res.success, res.message = True, f"夹爪已到 {w_mm:.1f}mm"
                gh.succeed()
            except Exception as exc:
                res.success, res.message = False, str(exc)
                (gh.canceled if self._cancel_event.is_set() else gh.abort)()
        return res

    # ------------------------------------------------------------------
    # 状态聚合
    # ------------------------------------------------------------------
    def get_state(self) -> dict:
        with self._lock:
            det = self._last_det
            hp_cur = dict(self._hotpotos_current) if self._hotpotos_current else None
            hp_hist = list(self._hotpotos_history)
            return {
                "ok": True,
                "image_ok": self._jpeg is not None,
                "detect_ready": self.det_cli.service_is_ready(),
                "handeye_loaded": self.T_flange_cam is not None,
                "arm": {
                    "connected": self._arm_connected,
                    "can": self.can_iface,
                    "error": self._arm_error,
                    "speed_pct": self.speed_pct,
                    "ctrl_mode": self._ctrl_mode,
                    "ctrl_mode_name": CTRL_MODE_NAMES.get(self._ctrl_mode, f"未知(0x{self._ctrl_mode:02x})"),
                    "arm_status": self._arm_status,
                    "arm_status_name": ARM_STATUS_NAMES.get(self._arm_status, f"未知(0x{self._arm_status:02x})"),
                    "motors_enabled": self._motors_enabled,
                    "enabled_count": sum(1 for x in self._motors_enabled if x),
                    "joints_deg": list(self._joints_deg),
                    "flange_xyz_mm": list(self._flange_xyz_mm),
                    "flange_rpy_deg": list(self._flange_rpy_deg),
                    "gripper_mm": self._gripper_mm,
                },
                "detections": []
                if not det
                else [{"id": i["id"], "cam_mm": i["cam_mm"], "base_mm": i["base_mm"]} for i in det["items"]],
                "task": dict(self._task_state),
                "config": self.cfg_store.get_all(),
                "camera": dict(self._cam_live),
                "poses": self.pose_store.list_all(),
                "pot_targets": self.get_ordered_pot_targets()[0],
                "pot_slot_priority": self.get_ordered_pot_targets()[1],
                "pot_slots_occupied": self.get_ordered_pot_targets()[2],
                "hotpotos": {
                    "task_manager_online": self.hotpotos_submit_pub.get_subscription_count() > 0,
                    "config": self.read_hotpotos_config(),
                    "current": hp_cur,
                    "history": hp_hist,
                },
            }


# ----------------------------------------------------------------------
# HTTP Server
# ----------------------------------------------------------------------
class Handler(BaseHTTPRequestHandler):
    node: HotpotOSBackend
    web_dir: Path

    def _json(self, payload: dict, code: int = 200) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_body(self) -> dict:
        n = int(self.headers.get("Content-Length", "0") or 0)
        if n <= 0:
            return {}
        return json.loads(self.rfile.read(n).decode("utf-8"))

    def do_GET(self):  # noqa: N802
        path = urlparse(self.path).path
        if path == "/":
            data = (self.web_dir / "index.html").read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if path == "/api/state":
            return self._json(self.node.get_state())
        if path == "/api/poses":
            return self._json({"ok": True, "poses": self.node.pose_store.list_all()})
        if path == "/stream.mjpg":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last_seq = -1
            try:
                while True:
                    with self.node._lock:
                        seq = self.node._frame_seq
                        buf = self.node._jpeg
                    if buf is None or seq == last_seq:
                        time.sleep(0.01)
                        continue
                    last_seq = seq
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(buf)
                    )
                    self.wfile.write(buf)
                    self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                return
        self.send_error(404)

    def do_POST(self):  # noqa: N802
        path = urlparse(self.path).path
        try:
            body = self._read_body()
            if path == "/api/arm/enable":
                ok, msg = self.node.arm_enable(body.get("speed_pct"))
            elif path == "/api/arm/speed":
                ok, msg = self.node.set_speed(int(body.get("speed_pct", 15)))
            elif path == "/api/arm/clear_error":
                ok, msg = self.node.clear_error()
            elif path == "/api/arm/teaching":
                ok, msg = self.node.enter_teaching()
            elif path == "/api/arm/safe_stop":
                ok, msg = self.node.safe_stop()
            elif path == "/api/arm/disable":
                ok, msg = self.node.arm_disable()
            elif path == "/api/task/pick":
                ok, msg = self.node.start_pick_task(body)
            elif path == "/api/task/gripper":
                ok, msg = self.node.start_gripper_task(float(body.get("width_mm", 75.0)), float(body.get("effort", 0.6)))
            elif path == "/api/task/goto_pose":
                ok, msg = self.node.start_goto_pose_task(str(body.get("name", "")), body.get("speed_pct"))
            elif path == "/api/task/cancel":
                ok, msg = self.node.safe_stop()
            elif path == "/api/poses/save_current":
                with self.node._lock:
                    jdeg = list(self.node._joints_deg)
                    fmm = list(self.node._flange_xyz_mm)
                if len(jdeg) != 6:
                    ok, msg = False, "尚未收到机械臂关节反馈"
                else:
                    name = str(body.get("name", "")).strip()
                    self.node.pose_store.save(name, jdeg, flange_mm=fmm, note=str(body.get("note", "")))
                    ok, msg = True, f"已保存当前位置「{name}」"
            elif path == "/api/poses/update":
                new_name = self.node.pose_store.rename_or_edit(
                    str(body.get("name", "")),
                    new_name=body.get("new_name"),
                    joints_deg=body.get("joints_deg"),
                    note=body.get("note"),
                )
                ok, msg = True, f"已更新位置「{new_name}」"
            elif path == "/api/poses/delete":
                name = str(body.get("name", ""))
                self.node.pose_store.delete(name)
                ok, msg = True, f"已删除位置「{name}」"
            elif path == "/api/config":
                ok, msg = self.node.update_shared_config(body)
            elif path == "/api/camera/settings":
                ok, msg = self.node.apply_camera_settings(body)
            elif path == "/api/pot_targets/survey":
                ok, msg, _entry = self.node.survey_pot_target(
                    target_id=str(body.get("id", "")),
                    pot_tag_id=int(body.get("pot_tag_id", 2)),
                    target_tag_id=int(body.get("target_tag_id", 3)),
                    z_offset_m=float(body.get("z_offset_m", 0.0)),
                    samples=int(body.get("samples", 5)),
                    note=str(body.get("note", "")),
                )
            elif path == "/api/pot_targets/update":
                new_id = self.node.pot_target_store.rename_or_edit(
                    str(body.get("id", "")),
                    new_id=body.get("new_id"),
                    z_offset_m=body.get("z_offset_m"),
                    tag_offset_mm=body.get("tag_offset_mm"),
                    tag_offset_m=body.get("tag_offset_m"),
                    note=body.get("note"),
                )
                if self.node.cfg_store.get_all().get("active_pot_target_id") == new_id:
                    self.node.apply_pot_target_to_hotpotos(new_id)
                pt = self.node.pot_target_store.get(new_id)
                off_txt = f"（tag系偏置 {pt['tag_offset_mm']} mm）" if pt else ""
                ok, msg = True, f"已更新锅目标「{new_id}」{off_txt}，已落盘并热生效"
            elif path == "/api/pot_targets/delete":
                tid = str(body.get("id", ""))
                self.node.pot_target_store.delete(tid)
                ok, msg = True, f"已删除锅目标「{tid}」"
            elif path == "/api/pot_targets/apply":
                ok, msg = self.node.apply_pot_target_to_hotpotos(str(body.get("id", "")))
            elif path == "/api/pot_slots/reset":
                ok, msg = self.node.reset_pot_slots(str(body.get("id", "")))
            elif path == "/api/pot_slots/priority":
                ok, msg = self.node.set_pot_slot_priority(list(body.get("priority", [])))
            elif path == "/api/hotpotos/config":
                ok, msg = self.node.save_hotpotos_config(body)
            elif path == "/api/hotpotos/submit":
                ok, msg = self.node.submit_hotpotos_task(
                    int(body.get("food_tag_id", 3)),
                    pot_target_id=str(body.get("pot_target_id", "")),
                    action=str(body.get("action", "place")),
                )
            elif path == "/api/hotpotos/retrieve":
                ok, msg = self.node.submit_hotpotos_task(int(body.get("food_tag_id", 3)), action="retrieve")
            elif path == "/api/hotpotos/abort":
                ok, msg = self.node.safe_stop()
            else:
                self.send_error(404)
                return
            self._json({"ok": ok, "message": msg}, 200 if ok else 400)
        except Exception as exc:
            self._json({"ok": False, "message": str(exc)}, 400)

    def log_message(self, fmt, *args):
        return


def main() -> int:
    root = Path(__file__).resolve().parent.parent
    ap = argparse.ArgumentParser(description="hotpotOS-backend")
    ap.add_argument("--can", default="auto")
    ap.add_argument("--port", type=int, default=8770)
    ap.add_argument("--speed", type=int, default=15)
    ap.add_argument("--handeye", type=Path, default=root / "calib" / "config" / "handeye.yaml")
    ap.add_argument("--poses", type=Path, default=root / "config" / "saved_poses.json")
    ap.add_argument("--hotpotos-yaml", type=Path, default=Path.home() / "hotpotos" / "config" / "planner_real.yaml")
    args = ap.parse_args()

    rclpy.init()
    node = HotpotOSBackend(
        can_iface=args.can,
        handeye_yaml=args.handeye,
        poses_json=args.poses,
        hotpotos_yaml=args.hotpotos_yaml,
        http_port=args.port,
        default_speed_pct=args.speed,
    )
    Handler.node = node
    Handler.web_dir = Path(__file__).with_name("web")

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    server = ThreadingHTTPServer((node.host, node.port), Handler)
    server.daemon_threads = True

    def _graceful_exit(_signum, _frame):
        # 优雅退出：只停止后台任务，绝不发 EmergencyStop(0x01)，防止机械臂进 ERROR
        node._cancel_event.set()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _graceful_exit)
    signal.signal(signal.SIGINT, _graceful_exit)

    try:
        server.serve_forever()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._cancel_event.set()
        node._cam_stop_evt.set()
        server.server_close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
