#!/usr/bin/env bash
# hotpotOS-backend 一键极简启动脚本（零参数）
# 自动完成：拉起 CAN -> 启动相机(若未起) -> 启动检测(若未起) -> 启动 hotpotOS-backend (端口 8770)
set -e

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"

# 1. 自动拉起 USB-CAN（如未 UP）
for iface in can0 can1; do
  if [ -d "/sys/class/net/$iface" ]; then
    if ! ip link show "$iface" | grep -q "UP"; then
      sudo -n ip link set "$iface" type can bitrate 1000000 2>/dev/null || true
      sudo -n ip link set "$iface" txqueuelen 1000 2>/dev/null || true
      sudo -n ip link set "$iface" up 2>/dev/null || true
    fi
  fi
done

# 2. 若相机未运行，自动用默认手动曝光(60/24)拉起
if ! pgrep -f "camera_container" >/dev/null 2>&1; then
  echo "[1/3] 启动 Gemini 305 相机..."
  nohup "$ROOT/scripts/start_camera.sh" 60 24 > "$ROOT/camera.log" 2>&1 < /dev/null &
  sleep 4
fi

# 3. 若 detector 未运行，自动拉起
if ! pgrep -f "detector_node" >/dev/null 2>&1; then
  echo "[2/3] 启动 AprilTag 检测节点..."
  nohup ros2 launch hotpotter_detector detector.launch.py mode:=continuous confirm_frames:=1 > "$ROOT/detector.log" 2>&1 < /dev/null &
  sleep 2
fi

# 4. 优雅停止冲突的旧 CAN/8770 进程（不发急停，避免机械臂进 ERROR）
PIDS=$(ps -eo pid,args | grep -E "piper_x_bridge|arm_node|calib_web|hotpotos_backend/server\.py|closed_loop\.launch\.py|move_group|control_node" | grep -v grep | grep -v "ps -eo" | grep -v "start_backend" | awk -v self=$$ -v parent=$PPID '$1!=self && $1!=parent {print $1}' | tr '\n' ' ')
if [ -n "${PIDS// }" ]; then
  echo "[3/3] 清理旧控制/Web 进程..."
  kill -TERM $PIDS 2>/dev/null || true
  sleep 1
  kill -9 $PIDS 2>/dev/null || true
fi

echo "=================================================="
echo " hotpotOS-backend 启动中：http://$(hostname -I | awk '{print $1}'):8770"
echo "=================================================="
exec python3 "$ROOT/hotpotos_backend/server.py"
