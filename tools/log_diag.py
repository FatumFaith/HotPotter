#!/usr/bin/env python3
"""HotPotter 相机链路诊断。

把三条独立来源对齐到同一时间轴，用来判定「相机掉线」到底发生在哪一层：

  1. dmesg      —— 内核 USB / uvcvideo 层（拔插、重枚举、reset）
  2. journalctl —— camera_capture / server.py 进程层（退出、重试、uvc_open 失败）
  3. /api/status—— 应用层实际出帧情况（frame_id 是否推进、帧龄）

关键设计：**按服务启动把日志切成若干 epoch**。
历史日志里往往混着调试期的抢占（多个实例抢同一个 UVC 设备），
如果不分段，旧故障会被算进当前结论里，导致误判。
结论一律只基于"最近一次服务启动以来"这一段。

用法：
    ./log_diag.py report              # 分段分析已有日志，输出时间线与根因
    ./log_diag.py report --minutes 60
    ./log_diag.py watch --seconds 60  # 实时采样，抓"进程活着但不出帧"的卡顿
    ./log_diag.py all

只用标准库，板端无外网也能跑。
"""
import argparse
import json
import re
import subprocess
import sys
import time
import urllib.request
from datetime import datetime

SERVICE = "hotpotter-camera"
STATUS_URL = "http://127.0.0.1:8765/api/status"

# dmesg 行首是内核单调秒，与 locale 无关，比 dmesg -T 可靠
DMESG_RE = re.compile(r"^\[\s*(\d+\.\d+)\]\s*(.*)$")
# journalctl -o short-unix 行首是 epoch 秒，同样与 locale 无关
JOURNAL_RE = re.compile(r"^(\d+\.\d+)\s+\S+\s+(.*)$")

EV_USB_DISCONNECT = "usb_disconnect"
EV_USB_ENUM = "usb_enum"
EV_USB_RESET = "usb_reset"
EV_CAP_STALL = "capture_stall"        # waitForFrameset 连续 6s 无帧 -> 退出 3
EV_CAP_NO_DEV = "capture_no_device"   # queryDeviceList 为空 -> 退出 2
EV_CAP_RETRY = "capture_retry"        # server.py 捕获 EOF 后重试
EV_UVC_OPEN_FAIL = "uvc_open_failed"  # 设备被占用 / 打不开
EV_PARTIAL = "partial_frameset"       # 只有单路出帧（深或彩缺一路）
EV_START = "service_start"

LABELS = {
    EV_USB_DISCONNECT: "USB掉线",
    EV_USB_ENUM: "USB枚举",
    EV_USB_RESET: "USBreset",
    EV_CAP_STALL: "采集超时",
    EV_CAP_NO_DEV: "无相机",
    EV_CAP_RETRY: "应用重试",
    EV_UVC_OPEN_FAIL: "打开失败",
    EV_PARTIAL: "单路缺帧",
    EV_START: "服务启动",
}
USB_KINDS = (EV_USB_DISCONNECT, EV_USB_RESET, EV_USB_ENUM)
FAIL_KINDS = (EV_CAP_STALL, EV_CAP_NO_DEV)

# 采集程序里实际配置的帧聚合模式，决定结论怎么措辞
MODE_RE = re.compile(r"OB_FRAME_AGGREGATE_OUTPUT_([A-Z_]+)")
SOURCE = "Workspace/HotPotter/native/camera_capture.cpp"


def run(cmd, timeout=15, need_root=False):
    """执行命令；需要 root 时优先直连，失败再用免密 sudo。"""
    attempts = [cmd] + ([["sudo", "-n"] + cmd] if need_root else [])
    for attempt in attempts:
        try:
            p = subprocess.run(attempt, capture_output=True, text=True, timeout=timeout)
            if p.returncode == 0:
                return p.stdout
        except (OSError, subprocess.TimeoutExpired):
            continue
    return ""


def boot_epoch():
    """开机时刻的 epoch 秒，用于把内核单调时钟换算成墙钟。"""
    try:
        return float(run(["stat", "-c", "%Y", "/proc/1"]).strip())
    except ValueError:
        pass
    try:
        return float(run(["awk", "/^btime/ {print $2}", "/proc/stat"]).strip() or 0)
    except ValueError:
        return 0.0


def collect_dmesg(boot):
    events = []
    for line in run(["dmesg"], timeout=15, need_root=True).splitlines():
        m = DMESG_RE.match(line)
        if not m:
            continue
        ts, body = boot + float(m.group(1)), m.group(2)
        low = body.lower()
        if "2bc5" not in low and "usb 2-1.4" not in low and "uvcvideo" not in low:
            continue
        if "usb disconnect" in low:
            kind = EV_USB_DISCONNECT
        elif "new superspeed usb device" in low or "new high-speed usb device" in low:
            kind = EV_USB_ENUM
        elif "reset superspeed" in low or "reset high-speed" in low:
            kind = EV_USB_RESET
        elif "found uvc" in low:
            continue  # 每次枚举都跟 3 行同样的内容，纯噪音
        else:
            continue
        events.append({"ts": ts, "kind": kind, "src": "dmesg", "text": body.strip()[:150]})
    return events


def collect_journal(minutes):
    events = []
    out = run(["journalctl", "-u", SERVICE, "-o", "short-unix", "--no-pager",
               "-n", "20000", "--since", f"-{minutes}min"], timeout=25, need_root=True)
    for line in out.splitlines():
        m = JOURNAL_RE.match(line)
        if not m:
            continue
        ts, body = float(m.group(1)), m.group(2)
        low = body.lower()
        if "viewer at http" in low:
            kind = EV_START
        elif "stopped delivering frames" in low:
            kind = EV_CAP_STALL
        elif "no orbbec camera connected" in low:
            kind = EV_CAP_NO_DEV
        elif "capture interrupted" in low:
            kind = EV_CAP_RETRY
        elif "uvc_open failed" in low:
            kind = EV_UVC_OPEN_FAIL
        elif "partial frameset" in low:
            kind = EV_PARTIAL
        else:
            continue
        events.append({"ts": ts, "kind": kind, "src": "journal", "text": body.strip()[:150]})
    return events


def collect_status():
    try:
        with urllib.request.urlopen(STATUS_URL, timeout=3) as r:
            return json.loads(r.read().decode())
    except Exception as error:  # noqa: BLE001 - 诊断工具，失败只影响这一节
        return {"_error": str(error)}


def collect_processes():
    out = run(["pgrep", "-af", "camera_capture|server.py"], timeout=5)
    return [line for line in out.splitlines() if line.strip()]


def collect_sysinfo():
    info = {}
    for key, path in (("usbfs_memory_mb", "/sys/module/usbcore/parameters/usbfs_memory_mb"),
                      ("camera_speed_mbps", "/sys/bus/usb/devices/2-1.4/speed"),
                      ("camera_present", "/sys/bus/usb/devices/2-1.4/idVendor")):
        info[key] = run(["cat", path], timeout=3).strip() or "缺失"
    return info


def hhmmss(ts):
    return datetime.fromtimestamp(ts).strftime("%H:%M:%S")


def detect_aggregate_mode():
    """读采集源码里实际用的聚合模式，避免结论和代码对不上。"""
    from pathlib import Path
    try:
        return MODE_RE.search((Path.home() / SOURCE).read_text()).group(1)
    except (OSError, AttributeError):
        return "unknown"


def segment_by_start(events):
    """按服务启动切分。每段代表"一次干净的启动"，段内的故障可比。"""
    segments, current = [], []
    for event in events:
        if event["kind"] == EV_START:
            if current:
                segments.append(current)
            current = [event]
        else:
            current.append(event)
    if current:
        segments.append(current)
    return segments


def nearest_usb_offset(fail, usb_events):
    """采集失败与最近 USB 事件的时间差；负数=USB 先发生，正数=USB 后发生。"""
    if not usb_events:
        return None, None
    best = min(usb_events, key=lambda e: abs(e["ts"] - fail["ts"]))
    return round(best["ts"] - fail["ts"], 1), best["kind"]


def segment_stats(segment):
    fails = [e for e in segment if e["kind"] in FAIL_KINDS]
    usb = [e for e in segment if e["kind"] in USB_KINDS]
    return {
        "采集失败": len(fails),
        "USB掉线": len([e for e in segment if e["kind"] == EV_USB_DISCONNECT]),
        "USB枚举": len([e for e in segment if e["kind"] == EV_USB_ENUM]),
        "打开失败": len([e for e in segment if e["kind"] == EV_UVC_OPEN_FAIL]),
        "单路缺帧": len([e for e in segment if e["kind"] == EV_PARTIAL]),
        "失败间隔秒": [round(b["ts"] - a["ts"], 1) for a, b in zip(fails, fails[1:])],
        "_fails": fails,
        "_usb": usb,
        "_partial": [e for e in segment if e["kind"] == EV_PARTIAL],
    }


def verdict(stats, status, procs, mode="unknown"):
    """按证据强弱给结论。只看当前 epoch，避免历史抢占污染判断。"""
    lines = []
    fails, opens, usbdown = stats["采集失败"], stats["打开失败"], stats["USB掉线"]
    partial, fails_list, usb_list = stats["单路缺帧"], stats["_fails"], stats["_usb"]

    if fails == 0:
        lines.append("✅ 本轮没有采集失败记录。")
        if usbdown:
            lines.append(f"   但有 {usbdown} 次 USB 掉线，链路仍需观察。")
        if partial:
            lines.append(f"   另出现 {partial} 次单路缺帧（已被缓存补齐，未影响出图），"
                         f"说明深/彩两路偶有不同步。")
        return lines

    # 统计每次失败与最近 USB 事件的关系
    preceded = sum(1 for f in fails_list
                   if (o := nearest_usb_offset(f, usb_list))[0] is not None
                   and 0 <= o[0] <= 5)

    if opens > fails * 0.5:
        lines.append(f"🔴 判定：设备被抢占 —— {opens} 次 uvc_open failed(-6)，"
                     f"有别的进程同时占着 UVC 设备。")
        lines.append("   处理：只保留一个采集实例（systemd 或 run.sh，二选一）。")
    elif preceded > fails * 0.5:
        lines.append(f"🔴 判定：USB 链路层故障 —— {preceded}/{fails} 次采集失败前 5 秒内"
                     f"有 USB 事件，相机被内核踢下线。")
        lines.append("   处理：检查供电与线缆；相机是否经外部 HUB（当前经 Genesys Hub）。")
    elif usbdown == 0:
        lines.append(f"🟠 判定：UVC 数据流层断供 —— {fails} 次采集失败，"
                     f"但本轮 USB 层**一次都没掉线**。")
        lines.append("   即：相机稳定挂在总线上，是 SDK 侧拿不到帧。")
        if "REQUIRE" in mode:
            lines.append(f"   ⚠️ 当前聚合模式是 {mode}（强制两路配对），")
            lines.append("   这是已知会整体停摆的模式：改成 ANY_SITUATION 并放宽看门狗。")
        elif "ANY_SITUATION" in mode:
            lines.append(f"   当前聚合模式是 {mode}（不强制配对），已经是对的选择；")
            lines.append("   若仍失败，说明是相机整机停发（温度/供电/固件），")
            lines.append("   而不是两路不同步。下一步查相机温度与供电。")
        else:
            lines.append(f"   当前聚合模式：{mode}")
        if partial:
            lines.append(f"   本轮有 {partial} 次单路缺帧记录，可看出是哪一路掉队。")
    else:
        lines.append(f"🟠 判定：UVC 数据流层断供 —— {fails} 次采集失败，"
                     f"USB 掉线 {usbdown} 次（未紧邻失败）。")

    gaps = stats["失败间隔秒"]
    if gaps:
        lines.append(f"   失败间隔：{len(gaps)} 个样本，{min(gaps)}~{max(gaps)}s，"
                     f"均值 {sum(gaps) / len(gaps):.1f}s")

    if len(procs) > 1:
        lines.append(f"⚠️ 当前 {len(procs)} 个相机相关进程，有抢占风险：")
        for p in procs:
            lines.append(f"     {p[:110]}")
    elif procs:
        lines.append(f"ℹ️ 当前 {len(procs)} 个相机相关进程，无抢占。")

    if "_error" in status:
        lines.append(f"⚠️ 取 /api/status 失败：{status['_error']}")
    else:
        lines.append(f"ℹ️ 实时状态：connected={status.get('connected')} "
                     f"frame_id={status.get('total_frames')} "
                     f"fps={status.get('fps', 0):.1f} 帧龄={status.get('frame_age_ms')}ms"
                     + (f" stale累计={status['stale_total']}" if "stale_total" in status else ""))
    return lines


def do_report(minutes, show=40):
    boot = boot_epoch()
    events = sorted(collect_dmesg(boot) + collect_journal(minutes), key=lambda e: e["ts"])
    segments = segment_by_start(events)
    status, procs, sysinfo = collect_status(), collect_processes(), collect_sysinfo()

    print("=" * 78)
    print(f"HotPotter 相机链路诊断   {datetime.now():%Y-%m-%d %H:%M:%S}")
    print("=" * 78)

    print("\n--- 系统事实 ---")
    print(f"usbfs_memory_mb = {sysinfo['usbfs_memory_mb']}   (<256 易丢帧)")
    print(f"相机链路速率     = {sysinfo['camera_speed_mbps']} Mbps   (5000=USB3 / 480=降速USB2)")
    print(f"相机 idVendor    = {sysinfo['camera_present']}")
    print(f"聚合模式         = {detect_aggregate_mode()}   (源码实际配置)")
    print(f"服务历史段数     = {len(segments)}  (按 Viewer at 切分)")

    if segments:
        latest = segments[-1]
        start = latest[0]["ts"]
        print(f"\n--- 本轮（自 {hhmmss(start)} 起）事件时间线，共 {len(latest)} 条 ---")
        for e in latest[-show:]:
            print(f"-> {hhmmss(e['ts'])} [{LABELS.get(e['kind'], e['kind']):<8}] {e['text'][:92]}")
        if len(latest) > show:
            print(f"   ... 省略前 {len(latest) - show} 条")

        stats = segment_stats(latest)
        print("\n--- 本轮统计 ---")
        for key in ("采集失败", "USB掉线", "USB枚举", "打开失败", "单路缺帧"):
            print(f"{key:<8} : {stats[key]}")
        if stats["失败间隔秒"]:
            print(f"{'失败间隔':<8} : {stats['失败间隔秒']}")

        if stats["_fails"]:
            print("\n--- 失败与 USB 事件的真实先后 ---")
            for fail in stats["_fails"][-10:]:
                offset, kind = nearest_usb_offset(fail, stats["_usb"])
                if offset is None:
                    note = "期间无任何 USB 事件 → 链路没断，是 SDK 取不到帧"
                else:
                    when = "之前" if offset < 0 else "之后"
                    note = f"最近 USB 事件 {LABELS[kind]} 在{when} {abs(offset)}s"
                print(f"  {hhmmss(fail['ts'])} {note}")

        print("\n--- 结论（仅基于本轮）---")
        for line in verdict(stats, status, procs, detect_aggregate_mode()):
            print(line)

    if len(segments) > 1:
        print("\n--- 历史段的失败次数（含调试期抢占，仅供参考）---")
        for index, segment in enumerate(segments, 1):
            s = segment_stats(segment)
            print(f"  第{index}段 起于 {hhmmss(segment[0]['ts'])}: "
                  f"采集失败={s['采集失败']} 打开失败={s['打开失败']} USB掉线={s['USB掉线']}")
    print()


def do_watch(seconds, interval=0.5):
    """实时采样，专抓「进程活着但不出帧」的卡顿窗口。"""
    print(f"--- 实时采样 {seconds}s（每 {interval}s）---")
    samples, deadline = [], time.time() + seconds
    while time.time() < deadline:
        st = collect_status()
        if "_error" not in st:
            samples.append((time.time(), st.get("total_frames", 0)))
        time.sleep(interval)

    if len(samples) < 2:
        print("采样不足，/api/status 不可用")
        return
    stalls, current = [], None
    for i in range(1, len(samples)):
        (t0, f0), (t1, f1) = samples[i - 1], samples[i]
        if f1 == f0:
            current = current or t0
        elif current:
            stalls.append((current, t1))
            current = None
    if current:
        stalls.append((current, samples[-1][0]))

    span = samples[-1][0] - samples[0][0]
    advanced = samples[-1][1] - samples[0][1]
    print(f"帧数推进 {advanced} / {span:.1f}s = 平均 {advanced / span:.1f} fps")
    print(f"卡顿窗口 {len(stalls)} 个：")
    for begin, end in stalls:
        print(f"   {end - begin:5.1f}s  ({hhmmss(begin)} → {hhmmss(end)})")
    if stalls:
        print("👉 进程未必退出，但 UVC 流已间歇断供；")
        print("   camera_capture 的 6 秒看门狗会把这种断供判成设备失效。")
    print()


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("mode", choices=["report", "watch", "all"])
    parser.add_argument("--minutes", type=int, default=60, help="回看多少分钟日志")
    parser.add_argument("--seconds", type=int, default=60, help="watch 采样时长")
    parser.add_argument("--show", type=int, default=40, help="时间线最多显示多少条")
    args = parser.parse_args()

    if args.mode in ("watch", "all"):
        do_watch(args.seconds)
    if args.mode in ("report", "all"):
        do_report(args.minutes, args.show)


if __name__ == "__main__":
    main()
