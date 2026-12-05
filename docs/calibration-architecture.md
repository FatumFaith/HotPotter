# HotPotter 手眼标定系统架构

> 目标：把"相机看到 tag"变成"机械臂能到 tag 旁边的抓取位姿"。
> 硬件：Gemini 305（腕部） + PiPER X（桌面固定） + tag25h9 2×2 标定板（id 0–3，黑框 23.4mm）。

配套图：`docs/calibration-architecture.svg`

---

## 1. 要标定的四个量

| # | 量 | 符号 | 谁产生 | 频率 |
|---|---|---|---|---|
| C0 | 相机内参 | `K, D` | 自标定 / 驱动 `CameraInfo` | 一次 |
| C1 | 手眼变换 | `T_flange_cam` | **手眼标定（核心）** | 拆装相机后重标 |
| C2 | 板模型 | `T_tag_i_board` | 板自标定（4 个 tag 粘死后实测） | 一次 |
| C3 | 标签→抓取 | `T_tag_grasp` | 每类工件示教 | 每类一次 |
| C4 | 法兰→TCP | `T_flange_tcp` | 夹爪图纸 / 示教 | 换夹爪时 |

> C2 不是"设计值"，而是"粘死后的真实相对位姿"。手工粘的板必须自标定，不能填设计尺寸。
> **tag 尺寸用黑框 23.4mm = 0.0234m，不是 30mm。** 用 30 会让所有距离偏大 28%。

---

## 2. 总体架构（分层）

```
┌─────────────────────────────────────────────────────────────────────┐
│ L4 应用层                                                           │
│   grasp_planner：T_base_tag → T_base_tcp_goal → 逆解 → 执行          │
└───────────────▲─────────────────────────────────────────────────────┘
                │ handeye.yaml + grasp_offsets.yaml + tcp.yaml
┌───────────────┴─────────────────────────────────────────────────────┐
│ L3 标定层                                                           │
│   handeye_calibrator：采样状态机 · AX=XB 解算 · 触碰验证              │
│   离线脚本：板自标定 / 内参 / 解算 / 验证 / 示教                       │
└───────▲───────────────────────────────▲─────────────────────────────┘
        │ /tag/board_pose               │ /piper/flange_pose
┌───────┴──────────────┐      ┌─────────┴───────────────────────────┐
│ L2 感知层             │      │ L1 驱动层                            │
│   tag_detector        │      │   orbbec_camera（官方 ROS2）          │
│   25h9 检测 + 歧义消解 │      │   piper_bridge（piper_sdk → ROS2）   │
│   多 tag 板 PnP        │      │   robot_state_publisher / tf2_ros    │
└───────▲──────────────┘      └─────────▲───────────────────────────┘
        │ /camera/color/image_raw        │ CAN 1Mbps
┌───────┴──────────────┐      ┌─────────┴───────────┐
│ L0 硬件               │      │                     │
│   Gemini 305 (USB3.2) │      │   PiPER X (6DoF)    │
│   标定板 tag25h9 ×4    │      │                     │
└───────────────────────┘      └─────────────────────┘
```

**为什么驱动层用 ROS 而不是复用 server.py**
`server.py` 那条链路只出 JPEG，没有 `CameraInfo`，也没有原始深度和 tf。手眼标定需要像素级原始图 + 内参 + 时间戳，走 ROS2 的 `orbbec_camera` 最省事。代价是**标定期间必须停掉 `hotpotter-camera` 服务**（相机独占，见 §8）。

---

## 3. 目录与文件职责

```
Hotpot/
├── README.md                          现有：预览服务说明（不改）
├── run.sh                             现有：预览服务启动（不改）
├── server.py                          现有：预览 HTTP 服务（标定期间必须停）
├── CMakeLists.txt                     现有：native 采集/对齐测试（不改）
├── deploy/
│   ├── hotpotter-camera.service       现有：预览服务
│   └── hotpotter-calib.service        新增：标定会话（可选，便于一键起停）
├── calib/                             ★ 标定子工程
│   ├── README.md                      标定操作手册（步骤 + 验收 + 故障处理）
│   ├── run_calib.sh                   一键：停预览 → source ROS → launch
│   ├── config/
│   │   ├── tags.yaml                  tag 族/尺寸/ID 白名单（唯一尺寸真值）
│   │   ├── board_2x2.yaml             板模型（自标定产出，C2）
│   │   ├── intrinsics.yaml            内参（C0）
│   │   ├── handeye.yaml               手眼结果（C1，核心产物）
│   │   ├── tcp.yaml                   法兰→TCP（C4）
│   │   └── grasp_offsets.yaml         每类工件 tag→抓取（C3）
│   ├── data/
│   │   ├── intrinsics/                内参标定原始图
│   │   ├── session_YYYYmmdd_HHMM/     每次标定会话：NNN.png + NNN.json
│   │   └── verify/                    验证记录（触碰偏差、重复性）
│   ├── scripts/                       离线脚本（不进 ROS，直接 python3 跑）
│   │   ├── board_selfcalib.py         C2：从多视角同时检测 4 tag → 估出板模型
│   │   ├── intrinsics_calib.py        C0：棋盘格/ChArUco 标内参
│   │   ├── handeye_solve.py           离线解算：4 种 method 对比 + 残差报告
│   │   ├── handeye_validate.py        触碰法验证 + 重复性统计
│   │   └── teach_grasp.py             C3：每类工件示教 T_tag_grasp
│   └── ros2_ws/src/
│       ├── hotpotter_calib/           标定节点包
│       │   ├── package.xml
│       │   ├── setup.py
│       │   ├── msg/TagDetection.msg
│       │   ├── msg/TagDetectionArray.msg
│       │   ├── srv/CaptureSample.srv
│       │   ├── srv/SolveHandEye.srv
│       │   ├── srv/ValidatePose.srv
│       │   ├── hotpotter_calib/tag_detector.py        检测节点
│       │   ├── hotpotter_calib/handeye_calibrator.py  采样/解算/验证节点
│       │   └── hotpotter_calib/board_model.py         板模型加载与多 tag PnP
│       └── hotpotter_piper/          PiPER X 桥接包
│           ├── package.xml
│           ├── setup.py
│           └── hotpotter_piper/piper_bridge.py        CAN ↔ ROS2
├── tools/
│   ├── log_diag.py                    现有：相机链路诊断
│   └── calib_check.py                 新增：标定前置检查（相机占用/ID/尺寸/抖动）
└── docs/
    ├── calibration-architecture.md    本文档
    └── calibration-architecture.svg   架构图
```

### 各文件职责明细

| 文件 | 职责 | 关键点 |
|---|---|---|
| `calib/run_calib.sh` | 停预览服务 → source ROS → `ros2 launch` | 必须先停 `hotpotter-camera`，否则 `uvc_open failed: -6` |
| `config/tags.yaml` | 族 `tag25h9`、`size_m: 0.0234`、ID 白名单 `[0,1,2,3]` | 尺寸写死一处，所有节点只读这里 |
| `config/board_2x2.yaml` | 4 个 tag 在板系下的位姿 | 自标定产出，禁止手改设计值 |
| `config/handeye.yaml` | `T_flange_cam` + 残差 + 元数据 | 唯一真值，运行时只读这个文件 |
| `config/grasp_offsets.yaml` | 每类工件 `T_tag_grasp` + 预抓取距离 | 按 `tag_id` 索引 |
| `scripts/board_selfcalib.py` | 多视角估板模型，写 `board_2x2.yaml` | 每视角需 4 个 tag 全部可见 |
| `scripts/intrinsics_calib.py` | 棋盘格标内参，写 `intrinsics.yaml` | 与驱动 `CameraInfo` 交叉核对 |
| `scripts/handeye_solve.py` | 读会话数据 → 4 方法 → 报告 → 写 yaml | 离线可重跑，便于调参 |
| `scripts/handeye_validate.py` | 触碰法 + 10 次重复性 | 直接判"能不能上线" |
| `scripts/teach_grasp.py` | 夹住工件 → 反解 `T_tag_grasp` | 每类工件一次，标准化流程 |
| `ros2_ws/.../tag_detector.py` | 检测 + 歧义消解 + 板 PnP | 25h9 误检多，必须 ID 白名单 + 连续帧确认 |
| `ros2_ws/.../handeye_calibrator.py` | 采样状态机 + 服务接口 | 停稳判定是精度关键 |
| `ros2_ws/.../piper_bridge.py` | CAN 收发、关节/位姿发布、运动服务 | 负责使能/限速/到位判定 |
| `tools/calib_check.py` | 前置检查 | 相机被占、ID 错、尺寸错、抖动大，先拦住 |

---

## 4. ROS 2 节点与接口

### 4.1 节点清单

| 节点 | 包 | 职责 | 启动方式 |
|---|---|---|---|
| `/orbbec_camera` | `orbbec_camera`（官方 2.10.7） | 取彩色/深度流 + `CameraInfo` | `ros2 launch orbbec_camera gemini_301_series.launch.py` |
| `/piper_bridge` | `hotpotter_piper` | CAN ↔ ROS2：位姿/关节/运动/使能 | `ros2 run hotpotter_piper piper_bridge` |
| `/tag_detector` | `hotpotter_calib` | 25h9 检测 + 歧义消解 + 板位姿 | `ros2 run hotpotter_calib tag_detector` |
| `/handeye_calibrator` | `hotpotter_calib` | 采样、解算、验证 | `ros2 run hotpotter_calib handeye_calibrator` |
| `/robot_state_publisher` | 官方 | 由 URDF 发布 tf | 标定用可省（`T_flange_cam` 自己算） |
| `/grasp_planner` | 应用层（后续） | 目标位姿 → 逆解 → 执行 | 标定完成后接入 |

### 4.2 话题

| 话题 | 类型 | 发布 → 订阅 | 说明 |
|---|---|---|---|
| `/camera/color/image_raw` | `sensor_msgs/Image` | orbbec → detector | 原始彩色，`bgr8` |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | orbbec → detector, calibrator | `K`/`D`，也是内参核对源 |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | orbbec → detector | 可选，仅用于消歧/粗定位 |
| `/tag/detections` | `hotpotter_calib/TagDetectionArray` | detector → calibrator, planner | 每帧全部 tag |
| `/tag/board_pose` | `geometry_msgs/PoseStamped` | detector → calibrator | 多 tag 板整体位姿 `T_cam_board` |
| `/tag/debug_image` | `sensor_msgs/Image` | detector → （rviz/网页） | 叠加检测框，调参用 |
| `/piper/joint_states` | `sensor_msgs/JointState` | bridge → calibrator, rsp | 6 关节角 |
| `/piper/flange_pose` | `geometry_msgs/PoseStamped` | bridge → calibrator, planner | 法兰在基座系位姿 |
| `/calib/status` | `std_msgs/String` (JSON) | calibrator → UI | 当前状态/样本数/残差 |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | rsp / orbbec | 光学系、法兰系 |

### 4.3 服务

| 服务 | 类型 | 提供者 | 入参 → 出参 |
|---|---|---|---|
| `/piper/enable` | `std_srvs/SetBool` | bridge | `data` → `success` |
| `/piper/move_to_pose` | `hotpotter_piper/MoveToPose` | bridge | `target(geometry_msgs/Pose)`, `speed_ratio`, `wait` → `success`, `message` |
| `/piper/move_joints` | `hotpotter_piper/MoveJoints` | bridge | `joints[6]`, `speed_ratio`, `wait` → `success`, `message` |
| `/calib/capture_sample` | `hotpotter_calib/CaptureSample` | calibrator | `—` → `success`, `index`, `image_path`, `meta_path`, `message` |
| `/calib/solve` | `hotpotter_calib/SolveHandEye` | calibrator | `methods[]`, `min_samples` → `success`, `trans_residual_mm`, `rot_residual_deg`, `output_path`, `report` |
| `/calib/validate` | `hotpotter_calib/ValidatePose` | calibrator | `target(Pose)` → `success`, `err_mm`, `err_deg` |
| `/calib/reset` | `std_srvs/Trigger` | calibrator | `—` → `success`（清空当前会话） |

### 4.4 消息定义（字段约定）

```
# TagDetection.msg
std_msgs/Header        header
int32                  id              # 25h9 的 ID，白名单过滤
float64[8]             corners         # 4 角点 (u,v)，亚像素
float64                hamming         # 期望 0
float64                decision_margin # 越大越好
geometry_msgs/PoseStamped pose_cam     # T_cam_tag
bool                   ambiguous       # 单 tag 翻转歧义标志
```

```
# TagDetectionArray.msg
std_msgs/Header           header
TagDetection[]            detections
geometry_msgs/PoseStamped board_pose   # T_cam_board（>=2 个 tag 才有效）
float64                   board_reproj_err_px
```

```
# CaptureSample.srv
--- 
bool     success
uint32   index
string   image_path
string   meta_path
string   message
```

```
# SolveHandEye.srv
string[] methods          # 空 = 全部 4 种
uint32   min_samples
---
bool     success
float64  trans_residual_mm
float64  rot_residual_deg
string   output_path
string   report
```

```
# ValidatePose.srv
geometry_msgs/Pose target
---
bool     success
float64  err_mm
float64  err_deg
```

```
# MoveToPose.srv
geometry_msgs/Pose target     # 基座系
float64           speed_ratio # 0.0-1.0，标定默认 0.3
bool              wait
---
bool     success
string   message
```

### 4.5 节点参数

| 节点 | 参数 | 默认 | 说明 |
|---|---|---|---|
| `tag_detector` | `tags_config` | `calib/config/tags.yaml` | 族/尺寸/白名单 |
| | `board_config` | `calib/config/board_2x2.yaml` | 板模型 |
| | `min_tags_for_board` | `2` | 少于 2 个 tag 不出板位姿 |
| | `confirm_frames` | `3` | 连续 N 帧同 ID 才上报 |
| | `use_depth_disambiguation` | `true` | 用深度消歧 |
| | `max_reproj_err_px` | `2.0` | 超限丢弃 |
| `handeye_calibrator` | `settle_sec` | `1.5` | 采样前停稳时间 |
| | `min_samples` | `12` | 最少样本 |
| | `pose_timeout_ms` | `200` | 位姿/图像时间差上限 |
| | `methods` | `[TSAI,PARK,ANDREFF,HORAUD]` | 全部对比 |
| | `output` | `calib/config/handeye.yaml` | 产物路径 |
| `piper_bridge` | `can_iface` | `can0` | CAN 口 |
| | `speed_ratio_limit` | `0.5` | 安全限速 |
| | `pose_source` | `sdk_end_pose` | 优先用 SDK 末端位姿反馈 |
| | `publish_hz` | `50` | 位姿发布频率 |

---

## 5. 标定时序

```
操作员                /handeye_calibrator        /tag_detector        /piper_bridge
  │                          │                        │                    │
  │  /calib/reset            │                        │                    │
  │─────────────────────────►│ 清空会话                │                    │
  │                          │                        │                    │
  │  /piper/move_to_pose(i)  │                        │                    │
  │─────────────────────────►│────────────────────────────────────────────►│
  │                          │                        │            到位/静止 │
  │                          │◄─────────────────────────────────────────────│
  │                          │ 等 settle_sec(1.5s)    │                    │
  │  /calib/capture_sample   │                        │                    │
  │─────────────────────────►│ 取最新 board_pose/图像  │                    │
  │                          │ 取最新 flange_pose      │                    │
  │                          │ 时间戳差 < 200ms 才接受  │                    │
  │                          │ 写 NNN.png + NNN.json  │                    │
  │        ... 重复 ≥12 组，三轴都要转 ...            │                    │
  │                          │                        │                    │
  │  /calib/solve            │                        │                    │
  │─────────────────────────►│ AX=XB × 4 method       │                    │
  │                          │ 选最优 → handeye.yaml  │                    │
  │  /calib/validate         │                        │                    │
  │─────────────────────────►│ 触碰法 → err_mm/err_deg│                    │
```

### 采样状态机

```
IDLE ──enable──► READY ──capture──► CAPTURED ──(n < 12)──► READY
                  ▲                                     │
                  └─────────────────────────────────────┘
                        (n ≥ 12) ──► SOLVING ──► VALIDATING ──► DONE
                                                 └── fail ──► FAILED
```

**精度的真正决定因素在"停稳判定"**：CAN 反馈和图像采集不同步，动的时候采的样本一定有偏差。宁可多等 2 秒。

---

## 6. 产物与运行时用法

### handeye.yaml

```yaml
parent_frame: piper_flange
child_frame: camera_color_optical_frame
translation_mm: [12.3, -4.5, 88.1]
rotation_quat_xyzw: [0.0, 0.0, 0.0, 1.0]
meta:
  method: PARK
  samples: 16
  tag_size_m: 0.0234
  board: board_2x2.yaml
  trans_residual_mm: 1.2
  rot_residual_deg: 0.4
  date: "2026-12-05T17:30:00+08:00"
```

### grasp_offsets.yaml（每类工件一条）

```yaml
types:
  - tag_id: 10
    pre_grasp_mm: 100
    grasp_offset:            # T_tag_grasp
      translation_mm: [0.0, 0.0, 45.0]
      rotation_quat_xyzw: [0.0, 0.0, 0.7071, 0.7071]
```

### 运行时公式

```
T_base_tag      = T_base_flange · T_flange_cam · T_cam_tag
T_base_tcp_goal = T_base_tag · T_tag_grasp          # 由 grasp_offsets 提供
q_goal          = IK(T_base_tcp_goal)               # PiPER X 逆解
```

> `T_flange_cam` 是唯一由标定产生、且必须随相机拆装更新的量。

---

## 7. 相机独占与模式切换

本机硬约束：`server.py`、`run.sh`、`orbbec_camera` 三者**互斥**，同时开会互相踢，出现 `uvc_open failed: -6`。

| 模式 | 占用者 | 启用方式 |
|---|---|---|
| 预览 | `hotpotter-camera.service` | `sudo systemctl start hotpotter-camera` |
| 标定 | `orbbec_camera` + 本工程节点 | `calib/run_calib.sh`（内部先 stop 预览） |
| 应用 | `orbbec_camera` + `grasp_planner` | 同标定，只是 launch 换文件 |

`run_calib.sh` 的检查顺序：

1. `systemctl is-active hotpotter-camera` → 是则 `stop`
2. `fuser /dev/video*` 仍有占用 → 报错退出
3. `tools/calib_check.py` 前置检查（ID/尺寸/抖动）
4. `source /opt/ros/humble/setup.bash && source install/setup.bash`
5. `ros2 launch hotpotter_calib calib.launch.py`

---

## 8. 验收标准

| 阶段 | 指标 | 目标 |
|---|---|---|
| C2 板自标定 | 4 tag 重投影误差 | < 1.0 px |
| C0 内参 | 重投影误差 | < 0.3 px |
| C1 手眼 | 平移残差 | < 2 mm |
| C1 手眼 | 旋转残差 | < 1° |
| C1 验证 | 触碰偏差 | < 2 mm |
| C1 验证 | 同目标 10 次散布 σ | < 1 mm |
| C3 抓取 | 同类工件随机摆位 | ≥ 95% 成功 |

任一项不达标，不允许进入应用层。

---

## 9. 实施顺序

| 步 | 内容 | 产出 | 阻塞点 |
|---|---|---|---|
| 1 | 卡尺确认黑框 23.4mm | `tags.yaml` | 尺寸错 → 全部白做 |
| 2 | `piper_bridge` 打通，能读位姿/关节 | `/piper/flange_pose` | CAN 权限、SDK 位姿坐标系 |
| 3 | `tag_detector` 打通，15–20cm 稳定检出 4 个 ID | `/tag/detections` | 25h9 误检、遮挡 |
| 4 | `board_selfcalib` 出板模型 | `board_2x2.yaml` | 板不平面/翘边 |
| 5 | 采样 12–20 组 | `data/session_*` | 机械臂构型摆不开 |
| 6 | 解算 + 验证 | `handeye.yaml` | 方向搞反（`T_base_flange` vs `T_flange_base`） |
| 7 | 每类工件示教 | `grasp_offsets.yaml` | `T_tag_grasp` 未做 → 抓不准 |
| 8 | 应用层接入 | — | — |

---

## 10. 风险清单

| 风险 | 影响 | 对策 |
|---|---|---|
| tag 尺寸传 30mm | 距离偏大 28% | `tags.yaml` 单一来源，前置检查卡住 |
| 手粘板不共面 | 板模型错，手眼标定偏 | 自标定 + 压平，翘边就重粘 |
| 30mm tag 太小 | 20cm 处仅 ~78px，位姿抖 | 相机贴到 15–20cm，或打印 80–100mm 专用板 |
| CAN 与图像不同步 | 采样噪声 | 停稳 1.5s + 时间戳差 <200ms |
| 25h9 误检 | 错误 tag 进入位姿 | ID 白名单 + 3 帧确认 + 重投影阈值 |
| 拆装后忘记重标 | 抓取系统性偏移 | 固定校验 tag，开机比对 `T_base_board` |
| 相机被预览服务占用 | 启动失败 | `run_calib.sh` 前置 stop |
| `T_flange_cam` 方向反 | 标定"成功"但抓不准 | 触碰验证兜底 |
