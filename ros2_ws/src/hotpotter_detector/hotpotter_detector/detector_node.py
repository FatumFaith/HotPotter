#!/usr/bin/env python3
"""AprilTag 检测节点（tag25h9 为主，支持 36h11 / 16h5）。

核心能力（M1 完整版）：
  1. 工作模式（mode 参数）：
     - on_demand（默认）：空闲只缓存最新图像消息引用（CPU ≈ 0），由 /detector/detect 触发检测。
     - continuous：每 detect_every_n 帧检测并发布 /detector/result。
  2. 防误检过滤（针对 tag25h9）：
     - max_hamming=0 映射为 ArUco errorCorrectionRate=0.0（零纠错）
     - min_decision_margin：计算 tag 区域灰度对比度（p90 - p10）过滤低置信度误检
     - max_reproj_err_px：过滤 PnP 重投影误差超限的解
     - ids_whitelist / ids_blacklist：白名单与黑名单（如任务时屏蔽标定板）
     - confirm_frames：连续 N 帧同 ID 确认 + 多帧位置/SO(3) 姿态融合（压低抖动）
  3. 深度辅助（可选，use_depth_check=true）：
     - 订阅 /camera/depth/image_raw（depth=1，按需懒解码，空闲零开销）
     - IPPE_SQUARE 出现平面翻转歧义时，用四角实测深度斜率消歧
     - 校验 PnP 深度与中心实测深度偏差
  4. 按 ID 自定义尺寸（tags_config YAML）：
     - 支持为不同 ID（例如大号锅 tag 与小号食材 tag）配置不同黑框边长

坐标系与时间戳约定（R3 铁律）：
  - 位姿一律输出在相机光学系（z 向前、x 向右、y 向下），frame_id 取自 camera_info
  - header.stamp 为图像采集时刻（多帧融合时取最后确认帧的采集时刻）
  - 不参与手眼变换，不输出基座系位姿（转换在 control 节点完成）
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster

from hotpotter_msgs.msg import Detection, DetectionArray
from hotpotter_msgs.srv import Detect

DICT_BY_NAME = {
    "tag25h9": cv2.aruco.DICT_APRILTAG_25H9,
    "tag36h11": cv2.aruco.DICT_APRILTAG_36h11,
    "tag16h5": cv2.aruco.DICT_APRILTAG_16H5,
}


def _rot_to_quat(R: np.ndarray) -> tuple[float, float, float, float]:
    m00, m01, m02 = float(R[0, 0]), float(R[0, 1]), float(R[0, 2])
    m10, m11, m12 = float(R[1, 0]), float(R[1, 1]), float(R[1, 2])
    m20, m21, m22 = float(R[2, 0]), float(R[2, 1]), float(R[2, 2])
    trace = m00 + m11 + m22
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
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


def _quat_to_rot(q) -> np.ndarray:
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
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


def _mean_rot(rot_list: list[np.ndarray]) -> np.ndarray:
    U, _, Vt = np.linalg.svd(np.sum(rot_list, axis=0))
    Rm = U @ Vt
    if np.linalg.det(Rm) < 0:
        U[:, -1] *= -1.0
        Rm = U @ Vt
    return Rm


def _stamp_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _tag_contrast_margin(gray: np.ndarray, corners: np.ndarray) -> float:
    """估算 tag 内部黑白对比度（p90 - p10），作为 OpenCV 下的 decision_margin 代理值。"""
    h, w = gray.shape[:2]
    xs = corners[:, 0]
    ys = corners[:, 1]
    x0 = max(0, int(math.floor(float(xs.min()))))
    x1 = min(w, int(math.ceil(float(xs.max()))) + 1)
    y0 = max(0, int(math.floor(float(ys.min()))))
    y1 = min(h, int(math.ceil(float(ys.max()))) + 1)
    if x1 - x0 < 6 or y1 - y0 < 6:
        return 0.0
    patch = gray[y0:y1, x0:x1]
    p10, p90 = np.percentile(patch, [10, 90])
    return float(max(0.0, p90 - p10))


def _sample_depth_m(depth_img: np.ndarray, u: float, v: float, radius: int = 2) -> float | None:
    """在 (u, v) 周围 (2r+1)^2 窗口内取有效深度中位数（米）。"""
    h, w = depth_img.shape[:2]
    ui, vi = int(round(u)), int(round(v))
    x0, x1 = max(0, ui - radius), min(w, ui + radius + 1)
    y0, y1 = max(0, vi - radius), min(h, vi + radius + 1)
    if x1 <= x0 or y1 <= y0:
        return None
    roi = depth_img[y0:y1, x0:x1]
    if depth_img.dtype == np.uint16:
        valid = roi[(roi > 50) & (roi < 5000)]  # 5 cm ~ 5 m
        if valid.size == 0:
            return None
        return float(np.median(valid)) * 1e-3
    valid = roi[np.isfinite(roi) & (roi > 0.05) & (roi < 5.0)]
    if valid.size == 0:
        return None
    return float(np.median(valid))


class DetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("detector_node")

        self.declare_parameter("image_topic", "/camera/color/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("tags_config", "")
        self.declare_parameter("tag_family", "tag25h9")
        self.declare_parameter("tag_size_m", 0.0234)
        self.declare_parameter("ids_whitelist", [-1])
        self.declare_parameter("ids_blacklist", [-1])
        self.declare_parameter("max_hamming", 0)
        self.declare_parameter("min_decision_margin", 20.0)
        self.declare_parameter("max_reproj_err_px", 2.0)
        self.declare_parameter("confirm_frames", 3)
        self.declare_parameter("max_frame_jump_m", 0.02)
        self.declare_parameter("use_depth_check", True)
        self.declare_parameter("max_depth_diff_m", 0.08)
        self.declare_parameter("reject_depth_mismatch", False)
        self.declare_parameter("tf_prefix", "tag_")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("mode", "on_demand")
        self.declare_parameter("publish_result", False)
        self.declare_parameter("detect_every_n", 1)
        self.declare_parameter("corner_refine", True)

        self.image_topic = str(self.get_parameter("image_topic").value)
        self.info_topic = str(self.get_parameter("camera_info_topic").value)
        self.depth_topic = str(self.get_parameter("depth_topic").value)
        family = str(self.get_parameter("tag_family").value)
        self.tag_size_m = float(self.get_parameter("tag_size_m").value)
        self.ids_whitelist = [int(x) for x in self.get_parameter("ids_whitelist").value if int(x) >= 0]
        self.ids_blacklist = [int(x) for x in self.get_parameter("ids_blacklist").value if int(x) >= 0]
        self.max_hamming = int(self.get_parameter("max_hamming").value)
        self.min_decision_margin = float(self.get_parameter("min_decision_margin").value)
        self.max_reproj_err_px = float(self.get_parameter("max_reproj_err_px").value)
        self.confirm_frames = max(1, int(self.get_parameter("confirm_frames").value))
        self.max_frame_jump_m = float(self.get_parameter("max_frame_jump_m").value)
        self.use_depth_check = bool(self.get_parameter("use_depth_check").value)
        self.max_depth_diff_m = float(self.get_parameter("max_depth_diff_m").value)
        self.reject_depth_mismatch = bool(self.get_parameter("reject_depth_mismatch").value)
        self.tf_prefix = str(self.get_parameter("tf_prefix").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.mode = str(self.get_parameter("mode").value)
        self.publish_result = bool(self.get_parameter("publish_result").value) or (
            self.mode == "continuous"
        )
        self.detect_every_n = max(1, int(self.get_parameter("detect_every_n").value))

        # 可选加载 tags.yaml（覆盖尺寸映射、族、默认尺寸）
        self.tag_sizes_by_id: dict[int, float] = {}
        tags_cfg_path = str(self.get_parameter("tags_config").value).strip()
        if tags_cfg_path:
            self._load_tags_config(Path(tags_cfg_path))

        if family not in DICT_BY_NAME:
            raise ValueError(f"不支持的 tag_family={family}，可选 {list(DICT_BY_NAME)}")
        if self.mode not in ("on_demand", "continuous"):
            raise ValueError(f"未知 mode={self.mode}")
        if self.tag_size_m <= 0:
            raise ValueError("tag_size_m 必须为正（黑框边长，单位米）")

        aruco_params = cv2.aruco.DetectorParameters()
        # max_hamming=0 时关闭纠错，最大限度避免 tag25h9 误检
        aruco_params.errorCorrectionRate = 0.0 if self.max_hamming <= 0 else min(0.6, 0.2 * self.max_hamming)
        if self.get_parameter("corner_refine").value:
            aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(DICT_BY_NAME[family]), aruco_params
        )

        self.bridge = CvBridge()
        self._lock = threading.Lock()
        self._frame: tuple | None = None  # (stamp_sec, img_msg, gray_or_None)
        self._depth_frame: tuple | None = None  # (stamp_sec, depth_msg)
        self._latest: DetectionArray | None = None
        self._camera_frame = ""
        self._K = None
        self._D = None
        self._frame_count = 0
        self._detect_count = 0
        self._cont_hist: deque[dict[int, Detection]] = deque(maxlen=self.confirm_frames)

        sub_group = ReentrantCallbackGroup()
        srv_group = MutuallyExclusiveCallbackGroup()
        img_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.create_subscription(CameraInfo, self.info_topic, self._on_info, 10, callback_group=sub_group)
        self.create_subscription(Image, self.image_topic, self._on_image, img_qos, callback_group=sub_group)
        if self.use_depth_check:
            self.create_subscription(Image, self.depth_topic, self._on_depth, img_qos, callback_group=sub_group)
        self.result_pub = self.create_publisher(DetectionArray, "/detector/result", 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.create_service(Detect, "/detector/detect", self._on_detect, callback_group=srv_group)

        self.get_logger().info(
            f"detector 就绪：{family}，默认黑框 {self.tag_size_m * 1000:.1f} mm，"
            f"mode={self.mode}，confirm_frames={self.confirm_frames}，"
            f"min_margin={self.min_decision_margin:.0f}，depth_check={self.use_depth_check}"
        )

    # ------------------------------------------------------------------
    def _load_tags_config(self, path: Path) -> None:
        if not path.is_file():
            self.get_logger().warn(f"tags_config 不存在，跳过：{path}")
            return
        try:
            cfg = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
            if "tag_size_m" in cfg:
                self.tag_size_m = float(cfg["tag_size_m"])
            if "tag_sizes_m" in cfg and isinstance(cfg["tag_sizes_m"], dict):
                for k, v in cfg["tag_sizes_m"].items():
                    self.tag_sizes_by_id[int(k)] = float(v)
            self.get_logger().info(
                f"已加载 tags_config：{path}（default={self.tag_size_m*1000:.1f}mm，overrides={self.tag_sizes_by_id}）"
            )
        except Exception as exc:
            self.get_logger().warn(f"解析 tags_config 失败：{exc}")

    def _size_for_id(self, tag_id: int) -> float:
        return self.tag_sizes_by_id.get(tag_id, self.tag_size_m)

    # ------------------------------------------------------------------
    def _on_info(self, msg: CameraInfo) -> None:
        if not msg.header.frame_id:
            return
        if not self._camera_frame:
            self.get_logger().info(f"相机系：{msg.header.frame_id}")
        self._camera_frame = msg.header.frame_id
        self._K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self._D = np.array(msg.d, dtype=np.float64)

    def _on_depth(self, msg: Image) -> None:
        with self._lock:
            self._depth_frame = (_stamp_sec(msg.header.stamp), msg)

    def _on_image(self, msg: Image) -> None:
        self._frame_count += 1
        if self.mode == "continuous" and self._frame_count % self.detect_every_n != 0:
            return

        if self.mode == "on_demand":
            # 只存消息引用，不做任何图像拷贝/解码，空闲 CPU ≈ 0
            with self._lock:
                self._frame = (_stamp_sec(msg.header.stamp), msg, None)
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warn(f"图像转换失败：{exc}", throttle_duration_sec=5.0)
            return
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        with self._lock:
            self._frame = (_stamp_sec(msg.header.stamp), msg, gray)
        depth_img = self._get_matched_depth(_stamp_sec(msg.header.stamp), gray.shape[:2])
        arr = self._detect_single(gray, msg.header, depth_img)

        if self.confirm_frames > 1:
            self._cont_hist.append({d.id: d for d in arr.detections})
            arr = self._fuse_confirmed(list(self._cont_hist), arr.header)

        self._publish_arr(arr)

    # ------------------------------------------------------------------
    def _get_matched_depth(self, img_stamp: float, color_shape: tuple[int, int]) -> np.ndarray | None:
        if not self.use_depth_check:
            return None
        with self._lock:
            df = self._depth_frame
        if df is None or abs(df[0] - img_stamp) > 0.15:
            return None
        try:
            dimg = self.bridge.imgmsg_to_cv2(df[1], desired_encoding="passthrough")
        except Exception:
            return None
        if dimg.shape[:2] != color_shape:
            return None
        return dimg

    def _detect_single(
        self, gray: np.ndarray, header, depth_img: np.ndarray | None = None
    ) -> DetectionArray:
        if self._K is None or not self._camera_frame:
            self.get_logger().warn(
                f"尚未收到 camera_info（{self.info_topic}），跳过检测",
                throttle_duration_sec=5.0,
            )
            arr = DetectionArray()
            arr.header = header
            return arr

        corners, ids, _ = self.detector.detectMarkers(gray)
        self._detect_count += 1

        arr = DetectionArray()
        arr.header = header
        arr.header.frame_id = self._camera_frame

        if ids is not None and len(ids):
            for i, tag_id in enumerate(ids.flatten()):
                tag_id = int(tag_id)
                if self.ids_whitelist and tag_id not in self.ids_whitelist:
                    continue
                if self.ids_blacklist and tag_id in self.ids_blacklist:
                    continue
                pts = corners[i].reshape(4, 2)
                margin = _tag_contrast_margin(gray, pts)
                if margin < self.min_decision_margin:
                    continue
                det = self._build_detection(pts, tag_id, header, margin, depth_img)
                if det is not None:
                    arr.detections.append(det)

        return arr

    def _publish_arr(self, arr: DetectionArray) -> None:
        if self.publish_result:
            self.result_pub.publish(arr)
        if self.tf_broadcaster is not None:
            for det in arr.detections:
                self._broadcast(det, arr.header)
        with self._lock:
            self._latest = arr

    def _build_detection(
        self,
        img_pts: np.ndarray,
        tag_id: int,
        header,
        margin: float,
        depth_img: np.ndarray | None,
    ) -> Detection | None:
        half = self._size_for_id(tag_id) / 2.0
        # 物点顺序：左上 -> 右上 -> 右下 -> 左下（tag 系 x 右、y 上、z 指向标签外）
        obj_pts = np.array(
            [
                [-half, half, 0.0],
                [half, half, 0.0],
                [half, -half, 0.0],
                [-half, -half, 0.0],
            ],
            dtype=np.float32,
        )
        img_pts = img_pts.astype(np.float32)

        try:
            ok, rvecs, tvecs, _errs = cv2.solvePnPGeneric(
                obj_pts, img_pts, self._K, self._D, flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
        except cv2.error:
            ok, rvec, tvec = cv2.solvePnP(
                obj_pts, img_pts, self._K, self._D, flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
            rvecs, tvecs = ([rvec], [tvec]) if ok else ([], [])
        if not ok or len(rvecs) == 0:
            return None

        errs = []
        for rvec, tvec in zip(rvecs, tvecs):
            proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, self._K, self._D)
            errs.append(float(np.mean(np.linalg.norm(proj.reshape(4, 2) - img_pts, axis=1))))

        best = int(np.argmin(errs))
        if errs[best] > self.max_reproj_err_px:
            return None

        ambiguous = (
            len(errs) > 1 and abs(errs[1] - errs[0]) < max(0.5, 0.15 * max(errs[0], 1e-6))
        )

        # 歧义消解：当存在两个接近的平面解且深度图可用时，用四角实测深度斜率择优
        if ambiguous and depth_img is not None and len(rvecs) >= 2:
            meas_z = [_sample_depth_m(depth_img, p[0], p[1], radius=2) for p in img_pts]
            if all(z is not None for z in meas_z):
                cand_scores = []
                for idx in (0, 1):
                    R_c, _ = cv2.Rodrigues(rvecs[idx])
                    t_c = tvecs[idx].reshape(3)
                    pts_cam = (R_c @ obj_pts.T).T + t_c
                    dz = [abs(float(pts_cam[k, 2]) - meas_z[k]) for k in range(4)]
                    cand_scores.append(sum(dz))
                if abs(cand_scores[0] - cand_scores[1]) > 0.002:
                    best = 0 if cand_scores[0] < cand_scores[1] else 1
                    ambiguous = False

        R, _ = cv2.Rodrigues(rvecs[best])
        t = tvecs[best].reshape(3)

        # 深度交叉校验（中心点）
        if depth_img is not None:
            cu, cv_ = float(img_pts[:, 0].mean()), float(img_pts[:, 1].mean())
            z_meas = _sample_depth_m(depth_img, cu, cv_, radius=3)
            if z_meas is not None:
                diff = abs(float(t[2]) - z_meas)
                if diff > self.max_depth_diff_m:
                    self.get_logger().warn(
                        f"tag {tag_id} PnP 深度 ({t[2]:.3f}m) 与实测深度 ({z_meas:.3f}m) 差 {diff*1000:.1f}mm",
                        throttle_duration_sec=2.0,
                    )
                    if self.reject_depth_mismatch:
                        return None

        qx, qy, qz, qw = _rot_to_quat(R)

        det = Detection()
        det.id = tag_id
        det.pose_cam.header = header
        det.pose_cam.header.frame_id = self._camera_frame
        det.pose_cam.pose.position.x = float(t[0])
        det.pose_cam.pose.position.y = float(t[1])
        det.pose_cam.pose.position.z = float(t[2])
        det.pose_cam.pose.orientation.x = qx
        det.pose_cam.pose.orientation.y = qy
        det.pose_cam.pose.orientation.z = qz
        det.pose_cam.pose.orientation.w = qw
        det.corners = [float(v) for v in img_pts.reshape(-1)]
        det.hamming = 0
        det.decision_margin = float(margin)
        det.ambiguous = bool(ambiguous)
        return det

    def _fuse_confirmed(
        self, frame_maps: list[dict[int, Detection]], latest_header
    ) -> DetectionArray:
        """仅保留在全部 frame_maps 中连续出现的 tag，并对位姿做稳健融合。"""
        out = DetectionArray()
        out.header = latest_header
        out.header.frame_id = self._camera_frame
        if not frame_maps:
            return out

        common_ids = set(frame_maps[0].keys())
        for fm in frame_maps[1:]:
            common_ids &= set(fm.keys())

        for tag_id in sorted(common_ids):
            dets = [fm[tag_id] for fm in frame_maps]
            positions = np.array(
                [
                    [
                        d.pose_cam.pose.position.x,
                        d.pose_cam.pose.position.y,
                        d.pose_cam.pose.position.z,
                    ]
                    for d in dets
                ],
                dtype=np.float64,
            )
            med_pos = np.median(positions, axis=0)
            max_dev = float(np.max(np.linalg.norm(positions - med_pos, axis=1)))
            if max_dev > self.max_frame_jump_m:
                self.get_logger().warn(
                    f"tag {tag_id} 连续帧位置跳变 {max_dev*1000:.1f}mm > {self.max_frame_jump_m*1000:.1f}mm，丢弃",
                    throttle_duration_sec=2.0,
                )
                continue

            mean_pos = np.mean(positions, axis=0)
            rot_mats = [_quat_to_rot(d.pose_cam.pose.orientation) for d in dets]
            qx, qy, qz, qw = _rot_to_quat(_mean_rot(rot_mats))

            last_det = dets[-1]
            fused = Detection()
            fused.id = tag_id
            fused.pose_cam.header = latest_header
            fused.pose_cam.header.frame_id = self._camera_frame
            fused.pose_cam.pose.position.x = float(mean_pos[0])
            fused.pose_cam.pose.position.y = float(mean_pos[1])
            fused.pose_cam.pose.position.z = float(mean_pos[2])
            fused.pose_cam.pose.orientation.x = qx
            fused.pose_cam.pose.orientation.y = qy
            fused.pose_cam.pose.orientation.z = qz
            fused.pose_cam.pose.orientation.w = qw
            fused.corners = list(last_det.corners)
            fused.hamming = int(max(d.hamming for d in dets))
            fused.decision_margin = float(np.mean([d.decision_margin for d in dets]))
            fused.ambiguous = all(d.ambiguous for d in dets)
            out.detections.append(fused)

        return out

    def _broadcast(self, det: Detection, header) -> None:
        tf = TransformStamped()
        tf.header.stamp = header.stamp
        tf.header.frame_id = self._camera_frame
        tf.child_frame_id = f"{self.tf_prefix}{det.id}"
        tf.transform.translation.x = det.pose_cam.pose.position.x
        tf.transform.translation.y = det.pose_cam.pose.position.y
        tf.transform.translation.z = det.pose_cam.pose.position.z
        tf.transform.rotation = det.pose_cam.pose.orientation
        self.tf_broadcaster.sendTransform(tf)

    # ------------------------------------------------------------------
    def _wait_frame(self, min_stamp: float, deadline: float):
        """等待一帧时间戳 >= min_stamp 的图像。"""
        while True:
            with self._lock:
                cand = self._frame
            if cand is not None and cand[0] >= min_stamp - 1e-6:
                return cand
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return None
            time.sleep(min(remaining, 0.015))

    def _decode_gray(self, frame) -> tuple[np.ndarray | None, str]:
        stamp_s, img_msg, gray = frame
        if gray is not None:
            return gray, ""
        try:
            bgr = self.bridge.imgmsg_to_cv2(img_msg, desired_encoding="bgr8")
        except Exception as exc:
            return None, f"图像转换失败：{exc}"
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        with self._lock:
            if self._frame is not None and self._frame[0] == stamp_s:
                self._frame = (stamp_s, img_msg, gray)
        return gray, ""

    def _on_detect(self, request: Detect.Request, response: Detect.Response):
        timeout_s = max(float(request.wait_timeout_s or 0.0), 0.5)
        deadline = time.monotonic() + timeout_s
        min_stamp = float(request.min_stamp_sec)
        want = set(int(x) for x in request.want_ids)
        n_frames = self.confirm_frames

        frame_maps: list[dict[int, Detection]] = []
        last_header = None
        next_min_stamp = min_stamp

        for k in range(n_frames):
            frame = self._wait_frame(next_min_stamp, deadline)
            if frame is None:
                if k == 0:
                    with self._lock:
                        cand = self._frame
                    if cand is None:
                        response.success = False
                        response.message = "还没有收到图像"
                        response.detections = DetectionArray()
                        return response
                    response.success = False
                    response.message = (
                        f"图像不够新：最新 {cand[0]:.3f} < 要求 {min_stamp:.3f}"
                    )
                    response.detections = DetectionArray()
                    return response
                break

            gray, err = self._decode_gray(frame)
            if gray is None:
                response.success = False
                response.message = err
                response.detections = DetectionArray()
                return response

            last_header = frame[1].header
            depth_img = self._get_matched_depth(frame[0], gray.shape[:2])
            arr_k = self._detect_single(gray, last_header, depth_img)
            frame_maps.append({d.id: d for d in arr_k.detections})
            next_min_stamp = frame[0] + 1e-4

        if len(frame_maps) == 1:
            arr = DetectionArray()
            arr.header = last_header
            arr.header.frame_id = self._camera_frame
            arr.detections = list(frame_maps[0].values())
        else:
            arr = self._fuse_confirmed(frame_maps, last_header)

        self._publish_arr(arr)

        out = DetectionArray()
        out.header = arr.header
        out.detections = [d for d in arr.detections if (not want or d.id in want)]

        response.detections = out
        response.success = bool(out.detections)
        if out.detections:
            response.message = f"{len(out.detections)} 个 tag（{len(frame_maps)} 帧确认）"
        elif want:
            response.message = f"连续 {len(frame_maps)} 帧中未稳定检出 id {sorted(want)}"
        else:
            response.message = f"连续 {len(frame_maps)} 帧中没有稳定 tag"
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DetectorNode()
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
