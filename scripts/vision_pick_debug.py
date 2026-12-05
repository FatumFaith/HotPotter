#!/usr/bin/env python3
"""Detector + Control 视觉抓取联调脚本（不依赖 HotpotOS，直接调 hotpotter_msgs）。

四档安全联调模式（由浅入深）：
  1. 默认（只读）：检测 tag -> 手眼变换到 base_link -> 打印坐标 & 发 RViz Marker，不动臂
  2. --watch    ：持续刷新打印 tag 的 base_link 坐标（拖臂换视角验手眼精度）
  3. --hover    ：移动到目标正上方（pre-z）悬停对准，不下探不闭合
  4. --pick     ：张开夹爪 -> 预抓取上方 -> 下探 -> 闭合夹爪 -> 垂直抬升

按 Ctrl+C 自动触发 /control/stop 原地急停（保持使能不掉臂）。
"""

from __future__ import annotations

import argparse
import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from hotpotter_msgs.action import ExecuteWaypoints, Gripper
from hotpotter_msgs.srv import Detect, GripperCmd, Transform


def _rpy_deg_to_quat(r_deg: float, p_deg: float, y_deg: float) -> tuple[float, float, float, float]:
    r, p, y = math.radians(r_deg) / 2.0, math.radians(p_deg) / 2.0, math.radians(y_deg) / 2.0
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _make_base_pose(x: float, y: float, z: float, quat_xyzw: tuple[float, float, float, float]) -> PoseStamped:
    ps = PoseStamped()
    ps.header.frame_id = "base_link"
    ps.pose.position.x = float(x)
    ps.pose.position.y = float(y)
    ps.pose.position.z = float(z)
    ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = quat_xyzw
    return ps


class VisionPickDebugger(Node):
    def __init__(self) -> None:
        super().__init__("vision_pick_debug")
        cb = ReentrantCallbackGroup()
        self.det_cli = self.create_client(Detect, "/detector/detect", callback_group=cb)
        self.tf_cli = self.create_client(Transform, "/control/transform", callback_group=cb)
        self.grip_cli = self.create_client(GripperCmd, "/control/gripper", callback_group=cb)
        self.grip_ac = ActionClient(self, Gripper, "/control/gripper_action", callback_group=cb)
        self.stop_cli = self.create_client(Trigger, "/control/stop", callback_group=cb)
        self.wp_ac = ActionClient(self, ExecuteWaypoints, "/control/execute_waypoints", callback_group=cb)

    def _wait(self, fut, timeout_s: float, label: str):
        dl = time.monotonic() + timeout_s
        while not fut.done():
            if time.monotonic() > dl:
                raise TimeoutError(f"{label} 超时（>{timeout_s:.1f}s）")
            time.sleep(0.01)
        return fut.result()

    def stop_now(self) -> None:
        try:
            if self.stop_cli.wait_for_service(timeout_sec=1.0):
                res = self._wait(self.stop_cli.call_async(Trigger.Request()), 2.0, "/control/stop")
                print(f"\n! 已触发急停：{res.message}", flush=True)
        except Exception as exc:
            print(f"\n! 触发 /control/stop 失败：{exc}", flush=True)

    def detect_and_transform(self, tag_id: int, timeout_s: float = 10.0):
        if not self.det_cli.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("/detector/detect 服务未就绪")
        if not self.tf_cli.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("/control/transform 服务未就绪")

        now = self.get_clock().now().nanoseconds * 1e-9
        req = Detect.Request()
        req.min_stamp_sec = max(0.0, now - 0.6)
        req.want_ids = [int(tag_id)]
        req.wait_timeout_s = max(1.0, timeout_s - 0.5)
        dres = self._wait(self.det_cli.call_async(req), timeout_s, "/detector/detect")
        if not dres.success or not dres.detections.detections:
            return None, None, dres.message

        det = dres.detections.detections[0]
        treq = Transform.Request()
        treq.pose_in = det.pose_cam
        if treq.pose_in.header.stamp.sec == 0 and treq.pose_in.header.stamp.nanosec == 0:
            treq.pose_in.header.stamp = dres.detections.header.stamp
        tres = self._wait(self.tf_cli.call_async(treq), 3.0, "/control/transform")
        if not tres.success:
            raise RuntimeError(f"/control/transform 失败：{tres.message}")
        return det, tres.pose_out, "ok"

    def gripper(self, width_m: float, effort: float = 0.6) -> None:
        if self.grip_ac.wait_for_server(timeout_sec=1.5):
            goal = Gripper.Goal(width_m=float(width_m), effort=float(effort))
            gh = self._wait(self.grip_ac.send_goal_async(goal), 5.0, "gripper send_goal")
            if not gh.accepted:
                raise RuntimeError("夹爪 Action 目标被拒绝")
            wrapped = self._wait(gh.get_result_async(), 12.0, "/control/gripper_action")
            if wrapped.status != GoalStatus.STATUS_SUCCEEDED or not wrapped.result.success:
                raise RuntimeError(f"夹爪 Action 失败：{wrapped.result.message}")
            print(f"  ✓ 夹爪 Action：{wrapped.result.message}（实际 {wrapped.result.actual_width_m*1000:.1f}mm）", flush=True)
            return
        if not self.grip_cli.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("/control/gripper_action 与 /control/gripper 均未就绪")
        res = self._wait(
            self.grip_cli.call_async(GripperCmd.Request(width_m=float(width_m), effort=float(effort))),
            10.0,
            "/control/gripper",
        )
        if not res.success:
            raise RuntimeError(f"夹爪失败：{res.message}")
        print(f"  ✓ 夹爪：{res.message}", flush=True)

    def execute_waypoints(self, waypoints: list[PoseStamped], speed: float) -> None:
        if not self.wp_ac.wait_for_server(timeout_sec=3.0):
            raise RuntimeError("/control/execute_waypoints Action 未就绪")
        goal = ExecuteWaypoints.Goal()
        goal.frame = "base"
        goal.waypoints = waypoints
        goal.speed_ratio = float(speed)
        gh = self._wait(self.wp_ac.send_goal_async(goal), 5.0, "send_goal")
        if not gh.accepted:
            raise RuntimeError("运动目标被拒绝（机械臂可能忙）")
        wrapped = self._wait(gh.get_result_async(), 35.0, "execute_waypoints")
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED or not wrapped.result.success:
            raise RuntimeError(f"运动失败：{wrapped.result.message}")
        print(f"  ✓ 运动：{wrapped.result.message}", flush=True)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tag", type=int, default=3, help="目标 AprilTag ID（默认 3）")
    ap.add_argument("--watch", action="store_true", help="连续监控 base_link 坐标（验证手眼稳定性）")
    ap.add_argument("--hover", action="store_true", help="仅移动到目标正上方悬停，不下探")
    ap.add_argument("--pick", action="store_true", help="执行完整抓取（开爪->上方->下探->闭爪->抬起）")
    ap.add_argument("--pre-z", type=float, default=0.12, help="正上方悬停偏移 Z (m，默认 0.12)")
    ap.add_argument("--grasp-z", type=float, default=0.03, help="抓取点相对 tag 中心偏移 Z (m，默认 0.03)")
    ap.add_argument("--rpy", type=float, nargs=3, default=[180.0, 0.0, 0.0], help="末端姿态 RPY 度（默认 180 0 0 竖直向下）")
    ap.add_argument("--speed", type=float, default=0.15, help="速度比例 (默认 0.15)")
    ap.add_argument("--open-m", type=float, default=0.075, help="张开宽度 (m)")
    ap.add_argument("--close-m", type=float, default=0.010, help="闭合宽度 (m)")
    ap.add_argument("--yes", action="store_true", help="跳过回车确认")
    args = ap.parse_args()

    rclpy.init()
    node = VisionPickDebugger()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    quat = _rpy_deg_to_quat(*args.rpy)
    try:
        if args.watch:
            print(f"连续监控 tag {args.tag} 的 base_link 坐标（Ctrl+C 退出）...")
            while rclpy.ok():
                det, p_base, msg = node.detect_and_transform(args.tag, timeout_s=3.0)
                if det is None:
                    print(f"  [-] 未检出 tag {args.tag}: {msg}")
                else:
                    cp = det.pose_cam.pose.position
                    bp = p_base.pose.position
                    print(
                        f"  [tag {args.tag}] cam=({cp.x*1000:6.1f}, {cp.y*1000:6.1f}, {cp.z*1000:6.1f}) mm  ->  "
                        f"base=({bp.x*1000:6.1f}, {bp.y*1000:6.1f}, {bp.z*1000:6.1f}) mm"
                    )
                time.sleep(0.5)
            return 0

        det, p_base, msg = node.detect_and_transform(args.tag)
        if det is None:
            print(f"✗ 未检测到 tag {args.tag}：{msg}")
            return 1

        cp = det.pose_cam.pose.position
        bp = p_base.pose.position
        x, y, z = float(bp.x), float(bp.y), float(bp.z)
        above_z = max(z + args.pre_z, 0.08)
        grasp_z = max(z + args.grasp_z, 0.03)

        print(f"✓ 检出 tag {args.tag}:")
        print(f"  camera系 : x={cp.x*1000:6.1f} mm, y={cp.y*1000:6.1f} mm, z={cp.z*1000:6.1f} mm")
        print(f"  base_link: x={x*1000:6.1f} mm, y={y*1000:6.1f} mm, z={z*1000:6.1f} mm")
        print(f"  悬停点 above: ({x*1000:.1f}, {y*1000:.1f}, {above_z*1000:.1f}) mm")
        print(f"  抓取点 grasp: ({x*1000:.1f}, {y*1000:.1f}, {grasp_z*1000:.1f}) mm")

        if not args.hover and not args.pick:
            print("\n[只读模式] 未移动机械臂。加 --watch 验手眼、--hover 悬停对准、--pick 执行夹起。")
            return 0

        above = _make_base_pose(x, y, above_z, quat)
        grasp = _make_base_pose(x, y, grasp_z, quat)

        action_desc = "仅悬停到 above" if (args.hover and not args.pick) else "完整抓取（开爪->above->grasp->闭爪->抬起）"
        if not args.yes:
            ans = input(f"\n确认以 {args.speed*100:.0f}% 速度执行【{action_desc}】？输入 y 回车继续: ").strip().lower()
            if ans != "y":
                print("已取消。")
                return 0

        if args.hover and not args.pick:
            print("-> 移动到悬停点 above ...")
            node.execute_waypoints([above], args.speed)
            print("✓ 已悬停在目标正上方，请目视核对是否对准 tag 中心。")
        else:
            print("1/4 张开夹爪 ...")
            node.gripper(args.open_m)
            print("2/4 移动到悬停点 -> 下探抓取点 ...")
            node.execute_waypoints([above, grasp], args.speed)
            print("3/4 闭合夹爪 ...")
            node.gripper(args.close_m)
            print("4/4 垂直抬升到悬停点 ...")
            node.execute_waypoints([above], args.speed)
            print("✓ 夹起完成！")
        return 0
    except KeyboardInterrupt:
        if args.hover or args.pick:
            node.stop_now()
        return 130
    except Exception as exc:
        print(f"✗ 失败：{exc}")
        return 1
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
