#!/usr/bin/env python3
"""PiPER-X 状态诊断、解除急停、切 CAN 模式与回安全准备位脚本。

用法：
  python3 scripts/arm_recover.py --status             # 只读查看状态与 MoveIt 起始限位检查
  python3 scripts/arm_recover.py                      # 解除急停 + 使能 + 切 CAN_CTRL（15% 速度）
  python3 scripts/arm_recover.py --ready --speed 15   # 解除急停并低速抬到安全准备位（脱离 J2/J3 越界）
"""

from __future__ import annotations

import argparse
import subprocess
import time
from pathlib import Path

from piper_sdk import C_PiperInterface_V2

CTRL_MODE_NAMES = {
    0x00: "STANDBY",
    0x01: "CAN_CTRL",
    0x02: "TEACHING_MODE",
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
# 安全准备姿态（度）：J2 > 0, J3 < 0，完全在 MoveIt URDF 限位内
READY_JOINTS_DEG = [0.0, 40.0, -50.0, 0.0, 45.0, 0.0]


def detect_usb_can(default: str = "can0") -> str:
    for p in sorted(Path("/sys/class/net").glob("can*")):
        try:
            out = subprocess.check_output(["ethtool", "-i", p.name], text=True, stderr=subprocess.DEVNULL)
            if "driver: gs_usb" in out:
                return p.name
        except Exception:
            pass
    return default


def print_status(p: C_PiperInterface_V2) -> tuple[int, int, list[float]]:
    st = p.GetArmStatus().arm_status
    js = p.GetArmJointMsgs().joint_state
    ep = p.GetArmEndPoseMsgs().end_pose
    en = [bool(x) for x in p.GetArmEnableStatus()]
    cm = int(getattr(st, "ctrl_mode", 0xFF))
    ast = int(getattr(st, "arm_status", 0xFF))
    jdeg = [round(v / 1000.0, 2) for v in (js.joint_1, js.joint_2, js.joint_3, js.joint_4, js.joint_5, js.joint_6)]
    xyz = [round(v / 1000.0, 1) for v in (ep.X_axis, ep.Y_axis, ep.Z_axis)]

    print(f"Control Mode : {CTRL_MODE_NAMES.get(cm, hex(cm))} (0x{cm:02x})")
    print(f"Arm Status   : {ARM_STATUS_NAMES.get(ast, hex(ast))} (0x{ast:02x})")
    print(f"Motors Enable: {sum(en)}/{len(en)} {en}")
    print(f"Joints (deg) : {jdeg}")
    print(f"EndPose (mm) : {xyz}")

    warns = []
    if jdeg[1] < 0.0:
        warns.append(f"J2={jdeg[1]}° < 0°（低于 MoveIt 下限）")
    if jdeg[2] > 0.0:
        warns.append(f"J3={jdeg[2]}° > 0°（高于 MoveIt 上限）")
    if warns:
        print("MoveIt 限位告警:", "；".join(warns))
    else:
        print("MoveIt 限位检查: 正常 ✓")
    return cm, ast, jdeg


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--can", default="auto", help="CAN 接口（默认自动检测 gs_usb）")
    ap.add_argument("--speed", type=int, default=15, help="CAN 模式速度百分比 1~50（默认 15）")
    ap.add_argument("--status", action="store_true", help="仅查看状态，不发送控制指令")
    ap.add_argument("--ready", action="store_true", help="解除急停后低速移动到安全准备位")
    args = ap.parse_args()

    can_iface = detect_usb_can() if args.can in ("", "auto") else args.can
    speed = max(1, min(50, int(args.speed)))
    print(f"连接 {can_iface} ...")
    p = C_PiperInterface_V2(can_iface)
    p.ConnectPort()
    time.sleep(0.4)

    print("=== 当前状态 ===")
    cm, ast, _ = print_status(p)
    if args.status:
        return 0

    print(f"\n执行恢复（speed={speed}%）...")
    # 1. 仅在确实处于 EMERGENCY_STOP (0x01) 时才发急停恢复，避免在示教模式下误触发失能
    if ast == 0x01:
        print("  -> 检测到 EMERGENCY_STOP，发送急停恢复 MotionCtrl_1(0x02) ...")
        p.MotionCtrl_1(0x02, 0, 0)
        time.sleep(0.4)

    # 2. 若处于拖动示教模式 (0x02)，先切 STANDBY (0x00) 退出示教
    if cm == 0x02:
        print("  -> 检测到 TEACHING_MODE，切 STANDBY 退出示教 ...")
        p.MotionCtrl_2(0x00, 0x01, speed, 0x00)
        time.sleep(0.4)

    # 3. 轮询 EnablePiper() 直到 6 轴全部上电使能
    print("  -> 轮询 EnablePiper() 使能 6 轴 ...")
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        if p.EnablePiper():
            break
        time.sleep(0.1)

    # 4. 切入 CAN_CTRL (0x01) + MOVE_J (0x01)
    p.MotionCtrl_2(0x01, 0x01, speed, 0x00)
    time.sleep(0.4)

    print("\n=== 恢复后状态 ===")
    cm, ast, _ = print_status(p)
    if ast != 0x00 or cm != 0x01:
        print("⚠ 仍未进入 NORMAL + CAN_CTRL，请检查物理急停按钮或示教模式按键。")
        return 1

    if args.ready:
        print(f"\n低速移动到安全准备位 {READY_JOINTS_DEG}° ...")
        cmd = [int(round(v * 1000.0)) for v in READY_JOINTS_DEG]
        for _ in range(40):
            p.MotionCtrl_2(0x01, 0x01, speed, 0x00)
            p.JointCtrl(*cmd)
            js = p.GetArmJointMsgs().joint_state
            cur = [v / 1000.0 for v in (js.joint_1, js.joint_2, js.joint_3, js.joint_4, js.joint_5, js.joint_6)]
            if max(abs(a - b) for a, b in zip(cur, READY_JOINTS_DEG)) < 2.0:
                print("✓ 已到达安全准备位")
                break
            time.sleep(0.1)
        print_status(p)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
