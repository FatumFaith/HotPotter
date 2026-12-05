#!/usr/bin/env python3
"""PiPER-X MoveIt 2 实机桥接（默认只读 execute_real=false，兼容 /joint_states 与 /arm/*）。"""
from __future__ import annotations

import json
import math
import subprocess
import threading
import time
from pathlib import Path

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
GRIPPER_JOINTS = ["gripper_joint1", "gripper_joint2"]
DEG1000_TO_RAD = math.pi / 180000.0
RAD_TO_DEG1000 = 180000.0 / math.pi


def _rpy_to_quat(r: float, p: float, y: float):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def detect_usb_can(default: str = "can1") -> str:
    for p in sorted(Path("/sys/class/net").glob("can*")):
        try:
            if "driver: gs_usb" in subprocess.check_output(["ethtool", "-i", p.name], text=True, stderr=subprocess.DEVNULL):
                return p.name
        except Exception:
            pass
    return default


class PiperXBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("piper_x_bridge")
        self.declare_parameter("can_iface", "auto")
        self.declare_parameter("execute_real", False)
        self.declare_parameter("speed_pct", 15)
        self.declare_parameter("max_start_diff_deg", 20.0)

        raw_can = str(self.get_parameter("can_iface").value)
        self.can_iface = detect_usb_can() if raw_can in ("", "auto") else raw_can
        self.execute_real = bool(self.get_parameter("execute_real").value)
        self.speed_pct = max(1, min(100, int(self.get_parameter("speed_pct").value)))
        self.max_start_diff_rad = math.radians(float(self.get_parameter("max_start_diff_deg").value))

        from piper_sdk import C_PiperInterface_V2

        self._lock = threading.Lock()
        self._can_lock = threading.Lock()
        self._busy = False
        self._estop = False
        self._joints_rad = [0.0] * 6
        self._status: dict = {}

        self.piper = C_PiperInterface_V2(self.can_iface)
        self.piper.ConnectPort()
        time.sleep(0.5)

        cb = ReentrantCallbackGroup()
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.arm_joint_pub = self.create_publisher(JointState, "/arm/joint_states", 10)
        self.flange_pub = self.create_publisher(PoseStamped, "/arm/flange_pose", 10)
        self.status_pub = self.create_publisher(String, "/arm/status", 10)

        self.create_service(SetBool, "/arm/enable", self._on_enable, callback_group=cb)
        self.create_service(Trigger, "/arm/emergency_stop", self._on_estop, callback_group=cb)
        self.create_service(Trigger, "/arm/stop", self._on_estop, callback_group=cb)
        self.create_service(Trigger, "/arm/recover", self._on_recover, callback_group=cb)

        self._arm_as = ActionServer(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory",
            execute_callback=self._exec_arm, goal_callback=self._on_arm_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb,
        )
        self._grip_as = ActionServer(
            self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory",
            execute_callback=self._exec_grip,
            goal_callback=lambda _: GoalResponse.ACCEPT if (self.execute_real and not self._estop) else GoalResponse.REJECT,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb,
        )
        self.create_timer(0.02, self._tick, callback_group=cb)
        self.get_logger().info(f"piper_x_bridge ({self.can_iface}) 就绪，execute_real={self.execute_real}, speed={self.speed_pct}%")

    def _tick(self) -> None:
        try:
            with self._can_lock:
                js = self.piper.GetArmJointMsgs().joint_state
                ep = self.piper.GetArmEndPoseMsgs().end_pose
                gs = self.piper.GetArmGripperMsgs().gripper_state
                st = self.piper.GetArmStatus().arm_status
                enabled = [bool(x) for x in self.piper.GetArmEnableStatus()]
        except Exception as exc:
            self.get_logger().warn(f"读取 CAN 状态失败：{exc}", throttle_duration_sec=2.0)
            return

        stamp = self.get_clock().now().to_msg()
        q = [v * DEG1000_TO_RAD for v in (js.joint_1, js.joint_2, js.joint_3, js.joint_4, js.joint_5, js.joint_6)]
        w = max(0.0, min(0.10, float(getattr(gs, "grippers_angle", 0)) * 1e-6))
        status = {
            "can": self.can_iface, "execute_real": self.execute_real, "busy": self._busy,
            "estop": self._estop, "ctrl_mode": int(getattr(st, "ctrl_mode", 0xFF)),
            "arm_status": int(getattr(st, "arm_status", 0xFF)), "enabled": enabled,
            "joints_deg": [round(math.degrees(v), 2) for v in q], "gripper_mm": round(w * 1000.0, 2),
        }
        with self._lock:
            self._joints_rad, self._status = q, status

        msg = JointState(name=ARM_JOINTS + GRIPPER_JOINTS, position=q + [w / 2.0, -w / 2.0])
        msg.header.stamp = stamp
        self.joint_pub.publish(msg)

        arm_js = JointState(name=ARM_JOINTS, position=q)
        arm_js.header.stamp = stamp
        self.arm_joint_pub.publish(arm_js)

        qx, qy, qz, qw = _rpy_to_quat(ep.RX_axis * DEG1000_TO_RAD, ep.RY_axis * DEG1000_TO_RAD, ep.RZ_axis * DEG1000_TO_RAD)
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = stamp, "base_link"
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = ep.X_axis * 1e-6, ep.Y_axis * 1e-6, ep.Z_axis * 1e-6
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = qx, qy, qz, qw
        self.flange_pub.publish(ps)
        self.status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))

    def _trigger_estop(self, reason: str) -> None:
        self._estop = True
        self.get_logger().error(f"触发急停：{reason}")
        try:
            with self._can_lock:
                self.piper.EmergencyStop(0x01)
        except Exception:
            pass

    def _on_enable(self, req: SetBool.Request, res: SetBool.Response):
        if req.data and not self.execute_real:
            res.success, res.message = False, "只读模式（execute_real=false）拒绝使能"
            return res
        try:
            if req.data:
                self._estop = False
                if self._status.get("ctrl_mode") == 0x02:
                    with self._can_lock:
                        self.piper.ModeCtrl(0x00, 0x01, self.speed_pct, 0x00)
                    time.sleep(0.3)
                deadline = time.monotonic() + 3.0
                while time.monotonic() < deadline:
                    with self._can_lock:
                        if self.piper.EnablePiper():
                            break
                    time.sleep(0.1)
                else:
                    res.success, res.message = False, "使能超时（3s），请检查供电或急停"
                    return res
                time.sleep(0.2)
                with self._can_lock:
                    self.piper.ModeCtrl(0x01, 0x01, self.speed_pct, 0x00)
                res.message = f"已使能（CAN 模式，speed={self.speed_pct}%）"
            else:
                with self._can_lock:
                    self.piper.DisableArm(7)
                res.message = "已全轴失能"
            res.success = True
        except Exception as exc:
            res.success, res.message = False, str(exc)
        return res

    def _on_estop(self, _req: Trigger.Request, res: Trigger.Response):
        self._trigger_estop("收到急停请求")
        res.success, res.message = True, "EmergencyStop(0x01) 已发送"
        return res

    def _on_recover(self, _req: Trigger.Request, res: Trigger.Response):
        try:
            with self._can_lock:
                self.piper.EmergencyStop(0x02)
            self._estop = False
            res.success, res.message = True, "已恢复急停，请重新 /arm/enable"
        except Exception as exc:
            res.success, res.message = False, str(exc)
        return res

    def _on_arm_goal(self, goal: FollowJointTrajectory.Goal):
        if not self.execute_real or self._estop or self._busy or set(goal.trajectory.joint_names) != set(ARM_JOINTS):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _exec_arm(self, gh):
        res = FollowJointTrajectory.Result()
        traj = gh.request.trajectory
        if not traj.points:
            res.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            gh.abort()
            return res

        idx = [traj.joint_names.index(n) for n in ARM_JOINTS]
        wps = [(pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9, [float(pt.positions[i]) for i in idx]) for pt in traj.points]
        with self._lock:
            cur, st = list(self._joints_rad), dict(self._status)

        if st.get("arm_status", 0xFF) != 0 or len(st.get("enabled", [])) != 6 or not all(st.get("enabled", [])):
            res.error_code, res.error_string = FollowJointTrajectory.Result.INVALID_GOAL, f"未就绪：{st.get('arm_status')}/{st.get('enabled')}"
            gh.abort()
            return res
        if max(abs(a - b) for a, b in zip(cur, wps[0][1])) > self.max_start_diff_rad:
            res.error_code, res.error_string = FollowJointTrajectory.Result.INVALID_GOAL, "轨迹起点与当前角偏差过大"
            gh.abort()
            return res

        self._busy = True
        try:
            with self._can_lock:
                self.piper.ModeCtrl(0x01, 0x01, self.speed_pct, 0x00)
            total_t, t0, seg = max(wps[-1][0], 0.05), time.monotonic(), 0
            while True:
                if gh.is_cancel_requested or self._estop or self._status.get("arm_status", 0) != 0:
                    self._trigger_estop("运动中断或状态异常")
                    gh.canceled() if gh.is_cancel_requested else gh.abort()
                    res.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
                    return res
                elapsed = time.monotonic() - t0
                while seg + 1 < len(wps) and wps[seg + 1][0] <= elapsed:
                    seg += 1
                if seg + 1 >= len(wps):
                    target = wps[-1][1]
                else:
                    ta, qa = wps[seg]
                    tb, qb = wps[seg + 1]
                    a = 1.0 if tb <= ta else max(0.0, min(1.0, (elapsed - ta) / (tb - ta)))
                    target = [u + a * (v - u) for u, v in zip(qa, qb)]
                with self._can_lock:
                    self.piper.JointCtrl(*(int(round(v * RAD_TO_DEG1000)) for v in target))
                if elapsed >= total_t:
                    break
                time.sleep(0.02)

            goal_q = wps[-1][1]
            goal_cmd = [int(round(v * RAD_TO_DEG1000)) for v in goal_q]
            deadline, max_err = time.monotonic() + 8.0, float("inf")
            while time.monotonic() < deadline:
                if gh.is_cancel_requested or self._estop or self._status.get("arm_status", 0) != 0:
                    self._trigger_estop("等待到位中断")
                    gh.abort()
                    res.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
                    return res
                with self._can_lock:
                    self.piper.JointCtrl(*goal_cmd)
                with self._lock:
                    max_err = max(abs(a - b) for a, b in zip(self._joints_rad, goal_q))
                if max_err < math.radians(1.5):
                    break
                time.sleep(0.05)

            if max_err > math.radians(3.5):
                res.error_code, res.error_string = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED, f"未收敛（{math.degrees(max_err):.1f}°）"
                gh.abort()
                return res
            res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            gh.succeed()
            return res
        finally:
            self._busy = False

    def _exec_grip(self, gh):
        res = FollowJointTrajectory.Result()
        pts = gh.request.trajectory.points
        if not pts:
            res.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            gh.abort()
            return res
        m = dict(zip(gh.request.trajectory.joint_names, pts[-1].positions))
        w = max(0.0, min(0.10, abs(float(m.get("gripper_joint1", 0.0))) + abs(float(m.get("gripper_joint2", 0.0)))))
        try:
            with self._can_lock:
                self.piper.ModeCtrl(0x01, 0x01, self.speed_pct, 0x00)
                self.piper.GripperCtrl(int(round(w * 1e6)), 1000, 0x01, 0)
            time.sleep(0.5)
            res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            gh.succeed()
        except Exception as exc:
            res.error_code, res.error_string = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED, str(exc)
            gh.abort()
        return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PiperXBridgeNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        if node.execute_real:
            node._trigger_estop("收到中断信号")
    finally:
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
