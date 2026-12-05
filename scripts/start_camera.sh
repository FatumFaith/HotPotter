#!/usr/bin/env bash
# HotPotter Gemini 305 标准启动脚本（自动关闭 frame_sync/点云/IR 并持久化手动曝光参数）
#
# 用法：
#   ./scripts/start_camera.sh                  # 默认：手动曝光 40、增益 24、自动白平衡开
#   ./scripts/start_camera.sh 50 20            # 自定义：手动曝光 50、增益 20

set -euo pipefail

EXPOSURE="${1:-60}"
GAIN="${2:-24}"

source /opt/ros/humble/setup.bash

# 后台等待相机服务上线后自动固化手动曝光（重启不丢失）
(
  for _ in $(seq 1 30); do
    if ros2 service list 2>/dev/null | grep -q "/camera/set_color_auto_exposure"; then
      sleep 1
      ros2 service call /camera/set_color_auto_exposure std_srvs/srv/SetBool "{data: false}" >/dev/null 2>&1 || true
      ros2 service call /camera/set_color_exposure orbbec_camera_msgs/srv/SetInt32 "{data: ${EXPOSURE}}" >/dev/null 2>&1 || true
      ros2 service call /camera/set_color_gain orbbec_camera_msgs/srv/SetInt32 "{data: ${GAIN}}" >/dev/null 2>&1 || true
      ros2 service call /camera/set_auto_white_balance std_srvs/srv/SetBool "{data: true}" >/dev/null 2>&1 || true
      echo "[start_camera] 已自动应用手动曝光=${EXPOSURE}、增益=${GAIN}、自动白平衡=ON"
      break
    fi
    sleep 1
  done
) &

exec ros2 launch orbbec_camera gemini_301_series.launch.py \
  enable_frame_sync:=false \
  enable_point_cloud:=false \
  enable_ir:=false
