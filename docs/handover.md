# HotPotter / HotpotOS 现场开发交接文档

> 更新时间：2026-12-06 01:50 (CST)  
> 适用目标：接班成员 / 下一个 Agent 快速接手 RDK S100 车端实机联调与黑客松演示。

---

## 1. 硬件、网络与当前在线状态

### 1.1 主控车端（RDK S100，ROS 2 Humble）
| 项 | 当前值 | 备注 |
|---|---|---|
| SSH 地址 | `ssh sunrise@10.10.20.11` | 同机还有 `10.20.40.165`（Wi-Fi `DDC2026-hackathon`）、`192.168.127.10` |
| 网络配置 | `wlan0` 走默认外网与 DNS；`eth0` 已设 `never-default` + `ignore-auto-dns` | 不断 `10.10.20.11` SSH，外网 HTTPS/apt 正常 |
| 相机 | Orbbec Gemini 305（`2bc5:0840`），固件 `1.0.70` | **必须插在 `Bus 04` USB3 口**（原装线）；`Bus 02` 存在供电不足掉线问题 |
| 机械臂 | PiPER-X 6DoF + 二指夹爪 | USB-CAN（`1d50:606f`，`gs_usb`）映射为 **`can0`**（1 Mbps，已 `UP`） |
| 依赖环境 | ROS 2 Humble、`ros-humble-orbbec-camera` 2.10.7、`ros-humble-moveit`、`piper_sdk` 0.6.2、`python-can` 4.6.1、OpenCV 4.11 | Orbbec udev 规则已装至 `/etc/udev/rules.d/99-obsensor-libusb.rules` |

### 1.2 当前车端正在运行的节点与 Web 端口
* **相机驱动**：`orbbec_camera`（`camera_container`，已关闭 `frame_sync` / 点云 / IR，手动曝光 `60`、增益 `24`、自动白平衡 `ON`）
* **感知**：`hotpotter_detector`（`detector_node`，`mode=continuous`，`confirm_frames=1`，`BEST_EFFORT` QoS）
* **机械臂与规划控制**：`piper_x_bridge`（`can0`）+ `move_group`（MoveIt 2）+ `control_node`
* **调试 Web 界面**：
  * `http://10.10.20.11:8770`：`calib_web`（实时画面 + AprilTag 检测框/3D 坐标轴 + 机械臂状态/限位告警 + 解除急停/使能/急停按钮）
  * `http://10.10.20.11:8771`：`tools/vision_viz_node.py`（车端额外启动的视觉可视化节点）

---

## 2. 双仓库分工与代码同步状态

当前采用**双仓库分离架构**（黑客松期间建议保持分离，通过 `hotpotter_msgs` ROS 2 接口解耦）：

| 仓库 | 本地路径 | 车端路径 | 远端 | 职责 |
|---|---|---|---|---|
| **HotPotter**（下层） | `/media/fatum/H/workspaceH/Hotpot` | `~/Workspace/HotPotter` | `FatumFaith/HotPotter` | 相机、手眼标定、AprilTag 检测、PiPER-X 桥接、MoveIt 2 控制、`hotpotter_msgs` |
| **HotpotOS**（上层） | `/media/fatum/H/workspaceH/HotpotOS` | `~/hotpotos` | `AzureDescent/HotpotOS` | Web 点菜/聊天控制台、SQLite 持久化 `TaskManager`、v0.4 `GlobalPlanner` 状态机、ROS 2 适配器 |

### 2.1 待合并/同步的改动提醒（接班前务必先 `diff`！）
1. **本地 `HotPotter` 有未提交改动**（基线 `74f7e5d`，均已同步到车上）：
   * 新增 `ros2_ws/src/hotpotter_msgs/action/Gripper.action` 及 `CMakeLists.txt` 注册
   * 修改 `control_node.py`（新增 `/control/gripper_action` 直发夹爪控制器、关闭默认笛卡尔规划改走 OMPL、放宽位置/姿态容差、起始越界自动拉回、`allowed_planning_time=10s`）
   * 修改 `closed_loop.launch.py`（`start_state_max_bounds_error=0.35`）、`piper_x_bridge.py`（`max_start_diff_deg=20°`、`_exec_grip` 补切 `CAN_CTRL`）
   * 修改 `detector_node.py`（`continuous` 模式同步更新 `self._frame`、`BEST_EFFORT` QoS）、`calib_web_node.py` & `index.html`（集成 `/arm/status` 状态面板与解除急停/使能/急停按钮、`BEST_EFFORT` QoS）
   * 新增脚本：`scripts/arm_recover.py`、`scripts/safe_shutdown.sh`、`scripts/start_camera.sh`、`scripts/vision_pick_debug.py`
2. **本地 `HotpotOS` 有未提交改动**（基线 `7c8b5ea`，均已同步到车上）：
   * `hotpotos/ros_adapters.py`：`RosControlAdapter.gripper()` 优先走 `/control/gripper_action`
   * `config/planner_real.yaml`：`detect_timeout_sec: 10.0`
3. **车端独有 / 现场改过的文件（同步前勿直接覆盖！）**：
   * `~/Workspace/HotPotter/scripts/vision_pick_debug.py`（车端 `13641 B` 较本地更新，有现场修改）
   * `~/Workspace/HotPotter/scripts/start_vision_rviz.sh` 与 `~/Workspace/HotPotter/tools/vision_viz_node.py`

---

## 3. 手眼标定产物与精度验收

* **当前生效外参**：`~/Workspace/HotPotter/calib/config/handeye.yaml`（本地同路径已留档）
  * 变换方向：`flange -> camera_color_optical_frame`
  * 平移：`translation_mm: [-6.27, -93.46, 28.96]`
  * 四元数：`rotation_quat_xyzw: [0.00772, 0.007774, 0.024953, 0.999629]`（RPY ≈ `[0.91°, 0.87°, 2.87°]`）
* **标定精度**：基于 23 组 4-tag 数据经 4-tag 板自标定融合 + 剔除 7 组远距离群样本 + SE(3) 非线性精修：
  * 拟合平移离散：**2.67 mm**（中位 2.27 mm），旋转离散：**0.95°**
  * 留一交叉验证（LOOCV）：**3.42 mm / 1.13°**
  * **车端实机跨视角实测**（tag 3，相机大幅度换视角 8 cm）：`base_link` 坐标 `(-2.0, -351.9, 133.9) mm` vs `(-1.7, -352.5, 134.8) mm`，**三轴误差均 `< 1 mm`**。
* **其他已导出备份**：`calib/config/handeye_raw_23.yaml`、`calib/config/board_params/`（含相机彩色/深度内参及各节点运行参数快照）。

---

## 4. ROS 2 接口总表（已对齐 `HotpotOS`）

### 4.1 Actions（长时运动，支持中途 Cancel 与 Feedback）
| 接口 | 类型 | 提供者 | 说明 |
|---|---|---|---|
| `/control/move_joints` | `hotpotter_msgs/action/MoveJoints` | `control_node` | 关节空间运动到指定 6 角 |
| `/control/go_home` | `hotpotter_msgs/action/GoHome` | `control_node` | 回零位 |
| `/control/execute_waypoints` | `hotpotter_msgs/action/ExecuteWaypoints` | `control_node` | 逐点 OMPL 规划执行（含 `min_z_m=0.02`、半径 `<=0.62m` 软限位） |
| `/control/gripper_action` | `hotpotter_msgs/action/Gripper` | `control_node` | 夹爪开合（直发 `/gripper_controller`，跳过 OMPL） |

### 4.2 Services（瞬时计算、开关与急停）
| 接口 | 类型 | 提供者 | 说明 |
|---|---|---|---|
| `/detector/detect` | `hotpotter_msgs/srv/Detect` | `detector_node` | 按 `min_stamp_sec` 与 `want_ids` 返回相机系 tag 位姿 |
| `/control/transform` | `hotpotter_msgs/srv/Transform` | `control_node` | 按图像 `stamp` 查 35 s 法兰缓冲转 `base_link`（R3 铁律） |
| `/control/gripper` | `hotpotter_msgs/srv/GripperCmd` | `control_node` | 夹爪开合（兼容接口） |
| `/control/stop` | `std_srvs/srv/Trigger` | `control_node` | **软件急停**：打断当前 Action 并锁死原地（保持使能不掉臂） |
| `/arm/enable` | `std_srvs/srv/SetBool` | `piper_x_bridge` | 使能 / 失能（`execute_real=true` 时生效） |
| `/arm/recover` | `std_srvs/srv/Trigger` | `piper_x_bridge` | 解除软件急停 |

### 4.3 上层任务总线（`HotpotOS`）
* `/hotpotos/task/submit`（`std_msgs/String` JSON：`{"task_id": "<uuid>", "food_tag_id": 3}`）
* `/hotpotos/task/feedback`（`std_msgs/String` JSON：状态、阶段、终态与错误码）

---

## 5. 标准操作手册（直接复制执行）

所有 ROS 终端先执行环境加载：
```bash
source /opt/ros/humble/setup.bash
source ~/Workspace/HotPotter/ros2_ws/install/setup.bash
```

### 5.1 启动顺序
1. **拉起 CAN（如重启过车机）**：
   ```bash
   sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 txqueuelen 1000 && sudo ip link set can0 up
   ```
2. **启动相机（自动应用手动曝光 `60`、增益 `24`、自动白平衡 `ON`）**：
   ```bash
   ~/Workspace/HotPotter/scripts/start_camera.sh
   ```
3. **启动检测与 Web 调试**：
   ```bash
   ros2 launch hotpotter_detector detector.launch.py mode:=continuous confirm_frames:=1
   ros2 run hotpotter_calib_web calib_web --ros-args -p target_tag_id:=3 -p http_port:=8770 -p preview_detect_hz:=0.0 -p stream_fps:=20.0
   ```
4. **启动 MoveIt 2 闭环控制**（`--no-scene` 可关闭虚拟锅碰撞，实机联调加 `--execute`）：
   ```bash
   ROS_LOCALHOST_ONLY=0 ~/Workspace/HotPotter/scripts/start_closed_loop.sh \
     --real --execute --can can0 --speed 15 --no-scene
   ```
5. **检查机械臂状态并退出示教 / 解除急停**：
   ```bash
   python3 ~/Workspace/HotPotter/scripts/arm_recover.py --status
   python3 ~/Workspace/HotPotter/scripts/arm_recover.py --speed 15
   ```
6. **单目标视觉抓取调试（以 tag 3 为例）**：
   ```bash
   # 只读验坐标 / 跨视角验手眼
   python3 ~/Workspace/HotPotter/scripts/vision_pick_debug.py --tag 3
   python3 ~/Workspace/HotPotter/scripts/vision_pick_debug.py --tag 3 --watch
   # 悬停到上方 5 cm 对准（-Y 侧建议带 --rpy 180 0 -90）
   python3 ~/Workspace/HotPotter/scripts/vision_pick_debug.py --tag 3 --hover --pre-z 0.05 --rpy 180 0 -90 --speed 0.15
   # 完整抓取（开爪 -> 上方 -> 下探 -> 闭爪 -> 抬起）
   python3 ~/Workspace/HotPotter/scripts/vision_pick_debug.py --tag 3 --pick --pre-z 0.05 --grasp-z 0.03 --rpy 180 0 -90 --speed 0.15
   ```
7. **启动上层 `HotpotOS` 完整流程**（需先填好 `~/hotpotos/config/planner_real.yaml`）：
   ```bash
   cd ~/hotpotos
   python3 -m hotpotos.real_task_manager --config config/planner_real.yaml --food-tag-id 3
   # 另开终端起 Web 点菜控制台 (http://10.10.20.11:8000)
   python3 -m hotpotos.console --mode ros --port 8000
   ```

### 5.2 急停与安全退出
* **一级急停（原地刹停、保持使能不掉臂）**：
  ```bash
  ros2 service call /control/stop std_srvs/srv/Trigger "{}"
  ```
  或直接在 `http://10.10.20.11:8770` 点击红色 **「急停 STOP」** 按钮。
* **安全退出脚本**（默认急停保使能 + 优雅停全栈并释放相机 UVC）：
  ```bash
  ~/Workspace/HotPotter/scripts/safe_shutdown.sh           # 原地锁死并优雅退全栈
  ~/Workspace/HotPotter/scripts/safe_shutdown.sh --home    # 先 15% 低速回零再退出
  ~/Workspace/HotPotter/scripts/safe_shutdown.sh --disable # 手扶末端确认后失能断抱闸
  ```
* **硬件急停**：直接拍 PiPER-X 物理急停开关或断电（务必手扶末端）。

---

## 6. 已踩过的关键坑（切勿重踩）

1. **相机 USB 口与帧同步**：Gemini 305 必须插 **`Bus 04`**，且启动必须传 `enable_frame_sync:=false enable_point_cloud:=false enable_ir:=false`；插 `Bus 02` 或开 `frame_sync` 会每 13 秒触发 `LIBUSB_ERROR_IO` 掉线。
2. **手动曝光数值不可过大**：设 `120` 会触发慢快门导致整条视频流掉到 `1.3 FPS`；实测 **`40 ~ 60` + 增益 `24` + 自动白平衡 `ON`** 兼顾流畅与稳定。
3. **图像订阅 QoS**：`detector_node` 与 `calib_web` 必须用 `BEST_EFFORT` + `depth=1`，否则多订阅者 `RELIABLE` 背压会把相机拖慢。
4. **PiPER 示教模式（`TEACHING_MODE`）**：
   * 示教模式下固件忽略 CAN 运动和夹爪指令；
   * **禁止**在 `TEACHING_MODE` 下直接发 `MotionCtrl_1(0x02)`（会直接导致 6 轴失能掉电），必须先切 `STANDBY(0x00)` 再 `EnablePiper()` 再切 `CAN_CTRL(0x01)`（`arm_recover.py` 已按此修复）。
5. **夹爪不要走 MoveIt OMPL**：`gripper` 组走 OMPL 会报 `code=-6 (TIMED_OUT)`，已改为直发 `/gripper_controller/follow_joint_trajectory`。
6. **MoveIt 起始越界与笛卡尔规划**：PiPER-X 静止时偶发 `J2 < 0°` / `J3 > 0°` 导致规划报 `code=99999`，已关闭默认笛卡尔规划、放宽 `start_state_max_bounds_error=0.35` 并自动钳制起始关节角。

---

## 7. 下一班待办清单（按优先级）

1. **同步并整理 Git**：先将车端 `scripts/vision_pick_debug.py`、`scripts/start_vision_rviz.sh`、`tools/vision_viz_node.py` 与本地 `diff` 合并，再把本地 `HotPotter` 和 `HotpotOS` 的未提交改动 commit 并推送到 GitHub。
2. **示教并填写 `~/hotpotos/config/planner_real.yaml`**：
   * 现场示教 `pot_view_joints_rad`（能看到锅 tag）和 `food_view_joints_rad`（能看到食材 tag）；
   * 确定 `pot_tag_id`、`food_tag_ids`、`tag_to_grasp`、`tag_to_release` 与实际 `clearance_m`。
3. **冷锅空篮全链路联调**：
   * 先用 `vision_pick_debug.py --pick` 跑通单目标稳定抓取；
   * 再切到 `real_task_manager` + `console --mode ros` 跑通「Web 下单 → 双视角识别 → 抓取 → 放锅 → 回零」完整闭环；
   * 若实机抓取时出现单帧抖动，可将 `detector_node` 参数切回 `mode:=on_demand confirm_frames:=3`。
