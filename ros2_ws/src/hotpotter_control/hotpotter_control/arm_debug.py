#!/usr/bin/env python3
"""HotPotter RViz 目标点可视化与手动 MoveIt 调试工具（show / goto / repl）。"""
from __future__ import annotations

import argparse
import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import BoundingVolume, Constraints, MoveItErrorCodes, OrientationConstraint, PositionConstraint
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

from hotpotter_control.control_node import ARM_JOINTS, LATCHED_QOS, TARGET_MARKERS_TOPIC, build_target_markers
from hotpotter_msgs.action import ExecuteWaypoints, GoHome, MoveJoints
from hotpotter_msgs.srv import GripperCmd


def _make_pose(xyz, rpy_deg) -> PoseStamped:
    r, p, y = [math.radians(v) / 2.0 for v in rpy_deg]
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    ps = PoseStamped()
    ps.header.frame_id = "base_link"
    ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = [float(v) for v in xyz]
    ps.pose.orientation.x = sr * cp * cy - cr * sp * sy
    ps.pose.orientation.y = cr * sp * cy + sr * cp * sy
    ps.pose.orientation.z = cr * cp * sy - sr * sp * cy
    ps.pose.orientation.w = cr * cp * cy + sr * sp * sy
    return ps


class ArmDebug(Node):
    def __init__(self) -> None:
        super().__init__("hotpotter_arm_debug")
        self.joints: list[float] | None = None
        self.clicked: list[float] | None = None
        self.create_subscription(JointState, "/joint_states", self._on_js, 10)
        self.create_subscription(PointStamped, "/clicked_point", self._on_click, 10)
        self.marker_pub = self.create_publisher(MarkerArray, TARGET_MARKERS_TOPIC, LATCHED_QOS)
        self.wp_ac = ActionClient(self, ExecuteWaypoints, "/control/execute_waypoints")
        self.mj_ac = ActionClient(self, MoveJoints, "/control/move_joints")
        self.home_ac = ActionClient(self, GoHome, "/control/go_home")
        self.move_ac = ActionClient(self, MoveGroup, "/move_action")
        self.grip_cli = self.create_client(GripperCmd, "/control/gripper")
        self.stop_cli = self.create_client(Trigger, "/control/stop")

    def _on_js(self, msg: JointState) -> None:
        if len(msg.position) >= 6:
            self.joints = [float(msg.position[msg.name.index(j)]) for j in ARM_JOINTS] if all(j in msg.name for j in ARM_JOINTS) else [float(v) for v in msg.position[:6]]

    def _on_click(self, msg: PointStamped) -> None:
        self.clicked = [float(msg.point.x), float(msg.point.y), float(msg.point.z)]
        self.show(self.clicked, [180.0, 0.0, 0.0], "rviz_clicked")
        print(f"\n[RViz 点击] xyz={[round(v, 4) for v in self.clicked]}（输入 plan 或 go 执行）", flush=True)

    def _wait(self, fut, timeout_s: float):
        dl = time.monotonic() + timeout_s
        while not fut.done():
            if time.monotonic() > dl:
                raise TimeoutError("调用超时")
            time.sleep(0.02)
        return fut.result()

    def show(self, xyz, rpy, label="target") -> PoseStamped:
        ps = _make_pose(xyz, rpy)
        self.marker_pub.publish(build_target_markers([(label, ps)], "base_link", self.get_clock().now().to_msg()))
        return ps

    def plan_only(self, ps: PoseStamped, speed=0.25) -> None:
        if not self.move_ac.wait_for_server(timeout_sec=3.0):
            raise RuntimeError("/move_action 未就绪")
        c = Constraints()
        pc = PositionConstraint(link_name="tcp_link", weight=1.0)
        pc.header.frame_id = "base_link"
        pc.constraint_region = BoundingVolume(primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.005])], primitive_poses=[ps.pose])
        oc = OrientationConstraint(link_name="tcp_link", orientation=ps.pose.orientation, absolute_x_axis_tolerance=0.03, absolute_y_axis_tolerance=0.03, absolute_z_axis_tolerance=0.03, weight=1.0)
        oc.header.frame_id = "base_link"
        c.position_constraints.append(pc)
        c.orientation_constraints.append(oc)
        g = MoveGroup.Goal()
        g.request.group_name, g.request.num_planning_attempts, g.request.allowed_planning_time = "arm", 5, 5.0
        g.request.max_velocity_scaling_factor = g.request.max_acceleration_scaling_factor = speed
        g.request.goal_constraints, g.planning_options.plan_only = [c], True
        h = self._wait(self.move_ac.send_goal_async(g), 5.0)
        r = self._wait(h.get_result_async(), 15.0).result
        if int(r.error_code.val) != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"规划失败 code={r.error_code.val}")
        print(f"✓ 规划预览成功（{len(r.planned_trajectory.joint_trajectory.points)} 点）")

    def execute(self, ps: PoseStamped, speed=0.25) -> None:
        if not self.wp_ac.wait_for_server(timeout_sec=3.0):
            raise RuntimeError("/control/execute_waypoints 未就绪")
        h = self._wait(self.wp_ac.send_goal_async(ExecuteWaypoints.Goal(frame="base", waypoints=[ps], speed_ratio=float(speed))), 5.0)
        w = self._wait(h.get_result_async(), 30.0)
        if w.status != GoalStatus.STATUS_SUCCEEDED or not w.result.success:
            raise RuntimeError(w.result.message)
        print(f"✓ {w.result.message}")

    def call_action(self, ac, goal, label: str) -> None:
        if not ac.wait_for_server(timeout_sec=3.0):
            raise RuntimeError(f"{label} 未就绪")
        h = self._wait(ac.send_goal_async(goal), 5.0)
        w = self._wait(h.get_result_async(), 30.0)
        if w.status != GoalStatus.STATUS_SUCCEEDED or not w.result.success:
            raise RuntimeError(w.result.message)
        print(f"✓ {w.result.message}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for n in ("show", "goto"):
        s = sub.add_parser(n)
        s.add_argument("--x", type=float, required=True)
        s.add_argument("--y", type=float, required=True)
        s.add_argument("--z", type=float, required=True)
        s.add_argument("--rpy", type=float, nargs=3, default=[180.0, 0.0, 0.0])
        s.add_argument("--speed", type=float, default=0.25)
        if n == "goto":
            s.add_argument("--execute", action="store_true")
    sub.add_parser("repl")
    args = ap.parse_args(argv)

    rclpy.init()
    node = ArmDebug()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        time.sleep(0.3)
        if args.cmd == "show":
            node.show([args.x, args.y, args.z], args.rpy)
            time.sleep(0.2)
        elif args.cmd == "goto":
            ps = node.show([args.x, args.y, args.z], args.rpy)
            node.execute(ps, args.speed) if args.execute else node.plan_only(ps, args.speed)
        else:
            print("命令：status | show/plan/go [X Y Z [R P Y]] | ready | home | open | close | stop | quit", flush=True)
            xyz, rpy = [0.28, 0.0, 0.20], [180.0, 0.0, 0.0]
            while True:
                try:
                    parts = input("arm_debug> ").strip().split()
                except (EOFError, KeyboardInterrupt):
                    break
                if not parts:
                    continue
                c = parts[0].lower()
                try:
                    if c in ("q", "quit", "exit"):
                        break
                    elif c == "status":
                        print("deg:", [round(math.degrees(v), 2) for v in node.joints] if node.joints else "无反馈")
                    elif c in ("show", "plan", "go"):
                        if len(parts) >= 4:
                            xyz = [float(parts[1]), float(parts[2]), float(parts[3])]
                            if len(parts) >= 7:
                                rpy = [float(parts[4]), float(parts[5]), float(parts[6])]
                        elif node.clicked is not None:
                            xyz = list(node.clicked)
                        ps = node.show(xyz, rpy, c)
                        if c == "plan":
                            node.plan_only(ps)
                        elif c == "go":
                            node.execute(ps)
                    elif c == "ready":
                        node.call_action(node.mj_ac, MoveJoints.Goal(joints_rad=[0.0, 0.7, -0.9, 0.0, 0.8, 0.0], speed_ratio=0.25, settle_sec=0.3), "move_joints")
                    elif c == "home":
                        node.call_action(node.home_ac, GoHome.Goal(speed_ratio=0.25), "go_home")
                    elif c in ("open", "close"):
                        r = node._wait(node.grip_cli.call_async(GripperCmd.Request(width_m=0.075 if c == "open" else 0.010, effort=0.6)), 10.0)
                        print(f"✓ {r.message}")
                    elif c == "stop":
                        r = node._wait(node.stop_cli.call_async(Trigger.Request()), 3.0)
                        print(f"! {r.message}")
                except Exception as exc:
                    print(f"✗ {exc}")
        return 0
    finally:
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
