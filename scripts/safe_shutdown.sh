#!/usr/bin/env bash
# HotPotter / HotpotOS 安全退出脚本
#
# 用法：
#   ./scripts/safe_shutdown.sh            # 默认：急停锁死（保持使能不掉臂）+ 优雅停全部节点（含释放相机）
#   ./scripts/safe_shutdown.sh --home     # 先 15% 低速回零位，再停全部节点（保持使能）
#   ./scripts/safe_shutdown.sh --disable  # 停节点前提示手扶机械臂，确认后失能断抱闸

set -u

DO_HOME=0
DO_DISABLE=0
for arg in "$@"; do
  case "$arg" in
    --home)    DO_HOME=1 ;;
    --disable) DO_DISABLE=1 ;;
    -h|--help)
      sed -n '2,8p' "$0"
      exit 0
      ;;
    *)
      echo "未知参数: $arg"
      exit 1
      ;;
  esac
done

source /opt/ros/humble/setup.bash 2>/dev/null || true
source "$HOME/Workspace/HotPotter/ros2_ws/install/setup.bash" 2>/dev/null || true

echo "[1/4] 停止当前机械臂运动（保持使能不掉臂）..."
timeout 3 ros2 service call /control/stop std_srvs/srv/Trigger "{}" >/dev/null 2>&1 || true

if [ "$DO_HOME" -eq 1 ]; then
  echo "[2/4] 低速（15%）回零位..."
  timeout 25 ros2 action send_goal /control/go_home hotpotter_msgs/action/GoHome "{speed_ratio: 0.15}" || \
    echo "⚠ 回零未完成或服务未运行，继续安全停止。"
else
  echo "[2/4] 跳过回零（如需先回零请加 --home）"
fi

if [ "$DO_DISABLE" -eq 1 ]; then
  echo ""
  echo "⚠ 警告：失能会松开电机抱闸，机械臂将失去支撑！"
  read -r -p "请先用手扶住机械臂末端，确认失能请输入 y 回车: " ans
  if [ "${ans,,}" = "y" ]; then
    timeout 3 ros2 service call /arm/enable std_srvs/srv/SetBool "{data: false}" || true
    echo "✓ 已发送失能指令"
  else
    echo "已取消失能，机械臂保持使能状态。"
  fi
fi

_graceful_stop() {
  local label="$1"
  local pattern="$2"
  local pids
  pids=$(ps -eo pid,args | grep -E "$pattern" | grep -v grep | grep -v "ps -eo" | grep -v "safe_shutdown" | awk '{print $1}' | tr '\n' ' ')
  if [ -n "${pids// }" ]; then
    echo "  -> 优雅停止 $label (PID: $pids)"
    kill -TERM $pids 2>/dev/null || true
    sleep 2
    kill -9 $pids 2>/dev/null || true
  fi
}

echo "[3/4] 优雅停止上层与控制/检测节点..."
_graceful_stop "HotpotOS 任务与控制台" "hotpotos\.(real_task_manager|task_manager|console)"
_graceful_stop "HotPotter 控制与标定栈" "closed_loop\.launch\.py|control\.launch\.py|control_node|move_group|piper_x_bridge|arm_node|detector_node|detector\.launch\.py|calib_web|calib\.launch\.py|arm_debug|vision_pick_debug|robot_state_publisher|static_transform_publisher"

echo "[4/4] 优雅停止相机驱动（释放 UVC 流，防下次启动锁死）..."
_graceful_stop "orbbec_camera" "orbbec_camera|camera_container"

echo "✓ 安全退出完成（机械臂默认保持使能，断电前请手扶末端）。"
