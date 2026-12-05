#!/usr/bin/env bash
# 一键启动 HotPotter 下层闭环（MoveIt 2 + control_node + 可选 RViz / 实机 / 检测）
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SIM="true"; EXEC_REAL="false"; RVIZ="false"; SCENE="true"; DET="false"; PLAN_ONLY="false"; CAN="auto"; SPD="15"; EXTRA=()

while [ $# -gt 0 ]; do
  case "$1" in
    --sim) SIM="true"; shift ;;
    --real) SIM="false"; shift ;;
    --execute) EXEC_REAL="true"; shift ;;
    --rviz) RVIZ="true"; shift ;;
    --no-scene) SCENE="false"; shift ;;
    --detector) DET="true"; shift ;;
    --plan-only) PLAN_ONLY="true"; shift ;;
    --can) CAN="$2"; shift 2 ;;
    --speed) SPD="$2"; shift 2 ;;
    *) EXTRA+=("$1"); shift ;;
  esac
done

set +u
source /opt/ros/humble/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"
set -u
export LC_NUMERIC=C ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
[ "$RVIZ" = "true" ] && [ -n "${SSH_CONNECTION:-}" ] && export QT_X11_NO_MITSHM=1 LIBGL_ALWAYS_SOFTWARE=1

exec ros2 launch hotpotter_control closed_loop.launch.py \
  sim:="$SIM" can_iface:="$CAN" execute_real:="$EXEC_REAL" speed_pct:="$SPD" \
  use_rviz:="$RVIZ" load_scene:="$SCENE" with_detector:="$DET" plan_only:="$PLAN_ONLY" "${EXTRA[@]}"
