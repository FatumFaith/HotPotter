# HotPotter 抓取系统 设计文档

| 项 | 内容 |
|---|---|
| 版本 | **v0.4**（双视角分工 + 加 `transform` 原语 + 暂不做抓取失败判定） |
| 硬件 | RDK X5 + Gemini 305（腕部）+ PiPER X（桌面固定）+ 二指夹爪 |
| 视觉 | tag25h9 AprilTag；锅的 tag_id **写死**，食物 tag_id **由 Task Manager 下发** |
| 首个任务 | `task_id = 1`：取食物 → 放入锅 |

> 原始手绘：[assets/system-architecture-sketch.png](assets/system-architecture-sketch.png)
> 节点与数据流（矢量源：[system-architecture.svg](./system-architecture.svg)）
> 标定子系统：[calibration-architecture.md](./calibration-architecture.md)

### 变更记录

| 版本 | 变更 |
|---|---|
| v0.1 | 从手绘梳理：Task Manager / FSM / detector / MoveIt / Control / Arm |
| v0.2 | `LOCATE` → `MOVE_TO_FOOD`；运动统一走 Control；GRAB/RELEASE 只做夹爪 |
| v0.3 | `FSM` → `global_planner`；MoveIt 并入 Control；Control 支持外部传入途径点；入参带帧约定；`RETURN` 回零位 |
| v0.4 | **双视角分工**（视角1 看锅 / 视角2 看食物）；锅 tag_id 写死、食物 tag_id 由 Task Manager 下发；新增 `/control/transform`；**暂不做抓取失败判定** |

---

## 1. 项目目标

`task_id = 1`：Task Manager 指定食物 tag → 双视角检测 → 抓取 → 放入锅 → 回零位。

**范围内**：单目标抓取搬运、双视角检测、全流程状态机。
**范围外**：多目标选序、动态抓取、力控装配、**抓取成败判定（v0.4 明确不做）**。

---

## 2. 架构

![节点与数据流](assets/system-architecture.png)

### 2.1 五条铁律

| # | 铁律 | 原因 |
|---|---|---|
| R1 | **只有 Control 能指挥 Arm** | 单一运动出口，限幅 / 到位 / 急停只写一处 |
| R2 | **GRAB / RELEASE 不含任何移动** | 抬升与撤离放进相邻的 MOVE 状态 |
| R3 | **坐标转换用「检测帧时间戳对应的 joint_states」** | 用调用时刻的当前值，机械臂动过就全错 |
| R4 | **途径点由 `global_planner` 生成，Control 只做转换 + 执行** | 「去哪」和「怎么去」分开 |
| R5 | **两个视角各自独立检测、各自用自己的 stamp 转换** | 视角1 看锅、视角2 看食物，中间机械臂动过 |

### 2.2 分工

| 节点 | 只做这些 | 不做 |
|---|---|---|
| `task_manager` | 下发 `task_id` + `food_tag_id`、汇总结果 | 不碰运动 |
| `global_planner` | 状态机、**生成目标点与途径点**、调 service | 不做坐标变换、不发关节指令 |
| `detector` | 图像 → **相机系** tag 位姿（带 stamp） | 不知道手眼、不知道基座系、不选目标 |
| `control` | 坐标变换、途径点执行、插值/限幅、夹爪、到位判定；内部可调 MoveIt | 不决定流程 |
| `arm_bridge` | CAN ↔ ROS2 | 无逻辑 |
| `init` | 启动自检 | — |

---

## 3. 坐标与帧约定

| 帧标识 | 含义 | 谁转成 base |
|---|---|---|
| `camera` | 相机光学系（z 向前） | **Control**（按 stamp 查 joint 缓冲） |
| `base` | 机械臂基座系 | 直通 |
| `joint` | 关节角 | 不适用 |

```
T_base_flange(t_stamp) = lookup(joint_buffer, t_stamp)
T_base_tag   = T_base_flange(t_stamp) · T_flange_cam · T_cam_tag
T_base_grasp = T_base_tag · T_tag_grasp          # 食物：tag → 抓取位
T_base_place = T_base_pot_tag · T_pot_offset     # 锅：tag → 放置位
```

**约定**

- 位姿一律 `PoseStamped`；`frame=camera` 时 **stamp 必填**，缺失直接拒绝（R3）
- **joint 缓冲长度 ≥ 30 s**：视角2 检测完还要回位，再转换时 stamp 可能已经过去好几秒，2 s 缓冲不够
- 单位 SI：m / rad

---

## 4. 节点与接口

### 4.1 话题

| 话题 | 类型 | 发布 → 订阅 | 频率 |
|---|---|---|---|
| `/arm/joint_states` | `sensor_msgs/JointState` | arm_bridge → control, global_planner | 100 Hz |
| `/arm/flange_pose` | `geometry_msgs/PoseStamped` | arm_bridge → control | 100 Hz |
| `/arm/gripper_state` | `sensor_msgs/JointState` | arm_bridge → control | 50 Hz |
| `/camera/color/image_raw` | `sensor_msgs/Image` | orbbec_camera → detector | 30 Hz |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | orbbec_camera → detector | 30 Hz |
| `/detector/result` | `hotpotter_msgs/DetectionArray` | detector → global_planner | 30 Hz |
| `/executor/joint_cmd` | `sensor_msgs/JointState` | control → arm_bridge | 100 Hz |
| `/task/command` | `hotpotter_msgs/TaskCommand` | task_manager → global_planner | 事件 |
| `/global_planner/state` | `std_msgs/String` | global_planner → task_manager | 事件 |

### 4.2 服务与动作（Service / Action）

> 瞬时计算、单步开关与急停保留 `Service`；耗时物理运动改为 `Action`（支持中途 Cancel 与进度 Feedback）。

| 接口 | 通信类型 | 类型 | 提供者 | 说明 |
|---|---|---|---|---|
| `/detector/detect` | Service | `Detect` | detector | 返回**新鲜度下限之后**、多帧确认的 tag（相机系） |
| `/control/transform` | Service | `Transform` | control | **相机系 → 基座系**（按 stamp 查历史缓冲） |
| `/control/gripper` | Service | `GripperCmd` | control | 夹爪开合（不含机械臂移动） |
| `/control/stop` | Service | `std_srvs/Trigger` | control | **急停**：打断当前运动 Action 并锁定原地（保持使能） |
| `/arm/enable` | Service | `SetBool` | arm_bridge | 使能 / 失能 |
| `/control/execute_waypoints` | **Action** | `ExecuteWaypoints` | control | 逐点执行途径点（含 Z 轴软限位、Cancel 与 Feedback） |
| `/control/move_joints` | **Action** | `MoveJoints` | control | 关节空间到指定 6 角 + 到位停稳（观测位 / 回位） |
| `/control/go_home` | **Action** | `GoHome` | control | 回零位（支持 Cancel 与 Feedback） |

### 4.3 消息定义

```
# TaskCommand.msg          —— 食物 tag 由 Task Manager 指定
std_msgs/Header header
string          task_id          # "1"
int32           food_tag_id      # 要抓的食物 tag
```

```
# Detect.srv
float64  min_stamp_sec           # 只接受不早于此的帧
int32[]  want_ids                # 只回这些 id（空=全部）
---
bool     success
hotpotter_msgs/DetectionArray detections
```

```
# Transform.srv
geometry_msgs/PoseStamped pose_in     # frame=camera，stamp 必填
---
bool                       success
geometry_msgs/PoseStamped  pose_out   # frame=base
string                     message
```

```
# ExecuteWaypoints.srv
string                       frame        # "camera" | "base"
std_msgs/Header              header       # camera 时 stamp = 图像时刻
geometry_msgs/PoseStamped[]  waypoints
float64                      speed_ratio
bool                         wait
---
bool                         success
geometry_msgs/PoseStamped[]  resolved_base
string                       message
```

```
# MoveJoints.srv
float64[6]  joints_rad
float64     speed_ratio
bool        wait
---
bool        success
string      message

# GripperCmd.srv
float64  width_m     # 0.0~0.08
float64  effort      # 0.0~1.0
---
bool     success
string   message
```

```
# Detection.msg
std_msgs/Header           header       # stamp = 图像采集时刻
int32                     id
geometry_msgs/PoseStamped pose_cam     # frame=camera
float64                   hamming
float64                   decision_margin
bool                      ambiguous
```

### 4.4 配置

```yaml
# config/tags.yaml
pot_tag_id: 5            # 写死，锅上的 tag
board_ids: [0, 1, 2, 3]  # 标定板，不参与任务

# config/tasks.yaml
tasks:
  1:
    name: food_to_pot
    views: [view_pot, view_food]   # 两个观测位的关节角，见 views.yaml
    place_offset_mm: [0, 0, 150]   # 锅 tag → 放置位
  2:                               # 预留
    name: pot_to_fixed
```

```yaml
# config/views.yaml
view_pot:  {joints: [0.0, 0.3, -0.6, 0.0, 0.9, 0.0]}   # 视角1：看锅
view_food: {joints: [0.2, 0.1, -0.5, 0.0, 1.0, 0.0]}   # 视角2：看食物
home:      {joints: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}
```

### 4.5 参数总表（全部可调）

> **原则：代码里不写死任何数值。** 分三层生效方式：

| 层 | 生效方式 | 适用 |
|---|---|---|
| ROS 参数 | 启动时 `--ros-args -p name:=value`，或 yaml 参数文件 | 调完需重启该节点 |
| 配置文件 | `config/*.yaml`，改完重启节点 | 视角、tag、任务偏移 |
| 调用参数 | service 请求里带 | 逐次可改，如 `speed_ratio` |

**global_planner**

| 参数 | 默认 | 来源 | 说明 |
|---|---|---|---|
| `views.view_pot.joints` | 示教值 | `views.yaml` | **写死关节角**，视角1 看锅 |
| `views.view_food.joints` | 示教值 | `views.yaml` | **写死关节角**，视角2 看食物 |
| `views.home.joints` | 全 0 | `views.yaml` | 回位 / 回零 |
| `settle_s` | `0.8` | ROS param | 到位后等待时间 |
| `settle_vel_tol` | `0.01` rad/s | ROS param | 判稳阈值 |
| `speed_ratio` | **`0.3`** | ROS param | 下发速度比例（可被调用参数覆盖） |
| `timeout_detect_s` | `20` | ROS param | |
| `timeout_move_s` | `20` | ROS param | |
| `timeout_grab_s` | `3` | ROS param | |
| `timeout_pot_s` | `30` | ROS param | |
| `timeout_home_s` | `20` | ROS param | |
| `pot_tag_id` | `5` | `tags.yaml` | 锅的 tag，写死 |
| `place_offset` | `[0,0,150]` mm | `tasks.yaml` | 锅 tag → 放置位 |
| `grasp_offset` | 按 tag | `tasks.yaml` | 食物 tag → 抓取位 |
| `lift_mm` | `120` | `tasks.yaml` | 抬升高度 |
| `retreat_mm` | `100` | `tasks.yaml` | 撤离高度 |

**detector**

| 参数 | 默认 | 说明 |
|---|---|---|
| `tag_family` | `tag25h9` | |
| `tag_size_m` | `0.0234` | 黑框边长，不是 30 mm |
| `max_hamming` | `0` | 超过即丢 |
| `min_decision_margin` | `30` | 越小越容易误检 |
| `confirm_frames` | `3` | 连续 N 帧同 ID 才上报 |

**control**

| 参数 | 默认 | 说明 |
|---|---|---|
| `handeye_yaml` | `handeye.yaml` | `T_flange_cam` |
| `joint_buffer_s` | `30` | 按 stamp 查历史关节角 |
| `servo_rate_hz` | `100` | 下发频率 |
| `max_speed_ratio` | `0.5` | 上限钳制，防误传 1.0 |
| `arrive_tol_mm` | `2` | 到位判定 |
| `arrive_tol_deg` | `0.5` | 到位判定 |
| `gripper_default_effort` | `0.6` | |

**arm_bridge**

| 参数 | 默认 | 说明 |
|---|---|---|
| `can_iface` | `can1` | USB-CAN（`can0` 为板载 SPI 未启用） |
| `publish_hz` | `100` | 状态发布频率 |
| `gripper_max_width_m` | `0.08` | PiPER 夹爪行程上限 |

---

## 5. 状态机（global_planner）

### 5.1 状态表

| ID | 状态 | 动作 | 成功 → | 能失败吗 | 超时 |
|---|---|---|---|---|---|
| S0 | `IDLE` | 等 task | S1 | — | — |
| S1 | `DETECT` | 视角1 看锅 → 视角2 看食物 → 回位（见 §5.3） | S2 | 超时 → ERROR | 20 s |
| S2 | `MOVE_TO_FOOD` | 食物位姿 → 抓取位 → 途径点 → `execute_waypoints` | S3 | 超时 → ERROR | 20 s |
| S3 | `GRAB` | `/control/gripper` 闭合，**不校验成败** | S4 | — | 3 s |
| S4 | `MOVE_TO_POT` | 抬升 → 锅上方 → 放置位 | S5 | 超时 → ERROR | 30 s |
| S5 | `RELEASE` | `/control/gripper` 打开，**不校验** | S6 | — | 3 s |
| S6 | `RETURN` | `/control/go_home` 回零位 | S0 | 超时 → ERROR | 20 s |
| — | `ERROR` | 停止运动、保持使能、上报 | S0（人工复位） | — | — |

> v0.4 明确：**不做抓取成败判定**。S3/S5 发完指令即视为成功，失败检测留到 M6。

### 5.2 迁移

```
IDLE ──task──► DETECT ──ok──► MOVE_TO_FOOD ──ok──► GRAB ──ok──► MOVE_TO_POT ──ok──► RELEASE ──ok──► RETURN ──ok──► IDLE
                 │               │                              │                        │           │
                 └───────────────┴──────────────────────────────┴────────────────────────┴───────────┴──► ERROR
                                                                                                          │
                                                                                          人工复位 ───────► IDLE
```

### 5.3 DETECT 的完整动作（双视角）

```
1. /control/move_joints(view_pot)                 # 视角1：看锅
2. 等稳定 settle_s(0.8s) + 关节速度 < 阈值
3. /detector/detect(min_stamp_sec=now, want_ids=[pot_tag_id])
   → T_cam_pot(stamp1)                            # 锅 tag 在相机系
4. /control/transform(T_cam_pot)                  # 立刻转，别拖
   → T_base_pot

5. /control/move_joints(view_food)                # 视角2：看食物
6. 等稳定 settle_s
7. /detector/detect(min_stamp_sec=now, want_ids=[food_tag_id])
   → T_cam_food(stamp2)
8. /control/transform(T_cam_food)
   → T_base_food

9. /control/move_joints(home)                     # 回位
10. 把 T_base_pot、T_base_food 交给 S2
```

**为什么每检测完立刻 transform**：视角2 之后还要回位，若等到最后统一转换，stamp1 可能已经过去十几秒，超出 joint 缓冲。**检测完立即转换**是最省心的做法（缓冲拉到 30 s 只是兜底）。

### 5.4 两条因 GRAB/RELEASE 不含移动而产生的硬约束

| 约束 | 原因 |
|---|---|
| `MOVE_TO_POT` 首途经点 = **抬升点**（抓取位 +Z 10~15 cm） | 夹爪闭合后水平移动会刮桌面或拖工件 |
| `RETURN` 前首途经点 = **撤离点**（锅口上方 +Z 10 cm） | 松爪后直接回零，手指会蹭锅沿 |

---

## 6. 单次任务时序（task_id = 1）

| # | 发起 → 接收 | 接口 | 说明 |
|---|---|---|---|
| 1 | task_manager → global_planner | `/task/command` | `task_id=1` + `food_tag_id` |
| 2 | global_planner → control | `/control/move_joints` | 视角1 |
| 3 | global_planner → detector | `/detector/detect` | 只要锅 tag |
| 4 | global_planner → control | `/control/transform` | 锅 → base |
| 5 | global_planner → control | `/control/move_joints` | 视角2 |
| 6 | global_planner → detector | `/detector/detect` | 只要食物 tag |
| 7 | global_planner → control | `/control/transform` | 食物 → base |
| 8 | global_planner → control | `/control/move_joints` | 回位 |
| 9 | global_planner（内部） | — | 生成抓取途径点 |
| 10 | global_planner → control | `/control/execute_waypoints` | `frame=base` |
| 11 | global_planner → control | `/control/gripper` | **GRAB**：仅闭合 |
| 12 | global_planner → control | `/control/execute_waypoints` | 抬升 → 锅上方 → 放置位 |
| 13 | global_planner → control | `/control/gripper` | **RELEASE**：仅打开 |
| 14 | global_planner → control | `/control/execute_waypoints` | 撤离点 |
| 15 | global_planner → control | `/control/go_home` | 回零位 |
| 16 | global_planner → task_manager | `/global_planner/state` | 上报完成 |

---

## 7. 关键决策

| # | 决策 | 理由 |
|---|---|---|
| D1 | `global_planner` 生成途径点，Control 只执行 | 「去哪」与「怎么去」分离 |
| D2 | 新增 `/control/transform` 原语 | planner 要在 base 系里算抬升/撤离，必须先拿到 base 位姿 |
| D3 | 检测完立即 transform | 避免等回位后 stamp 过期（缓冲不够） |
| D4 | 双视角各自独立转换 | 两个视角之间机械臂动过，不能共用一个 flange 位姿 |
| D5 | 锅 tag_id 写死、食物 tag_id 下发 | 锅是固定设施，食物是任务参数 |
| D6 | `RETURN` = 回零位 | 状态可复现 |
| D7 | v0.4 不做抓取失败判定 | 先把主链路跑通，失败检测放 M6 |
| D8 | **观测位写死关节角**（`views.yaml`） | 位姿会随臂的绝对精度漂，关节角可复现；示教完直接填 |
| D9 | **所有参数可调**，代码不写死数值 | ROS param / yaml / service 入参三层，现场能调不用改代码 |
| D10 | `speed_ratio` 默认 **0.3**，上限 `max_speed_ratio=0.5` | 首次跑通宁慢勿快，Control 侧再钳一次防误传 |

---

## 8. 与现有资产

| 资产 | 复用 |
|---|---|
| `47PRP/src/piper_python/piper_function.py` | 直接复用：使能、单位换算、`JointCtrl` / `EndPoseCtrl`、夹爪 |
| `47PRP` 的 `arm_bridge.py` | 不可用（发 A1Y 话题），重写 |
| `Hotpot/server.py`、`native/camera_capture.cpp` | 预览用；运行前**必须先停**（相机独占） |
| `docs/calibration-architecture.md` | 产出 `handeye.yaml`（`T_flange_cam`） |

---

## 9. 里程碑

| 阶段 | 交付 | 验收 |
|---|---|---|
| M0 | arm_bridge 状态 + Control 下发 + joint 缓冲 | `/arm/flange_pose` 100 Hz 稳定 |
| M1 | detector + `/detector/detect` 新鲜度过滤 | 30 cm 处抖动 < 1 mm |
| M2 | 手眼 `handeye.yaml` + `/control/transform` | 已知点转换误差 < 2 mm |
| M3 | 双视角检测（锅 + 食物） | 两个视角各自稳定出位姿 |
| M4 | task_id=1 全链路 | 10 次全成功 |
| M5 | 稳定性 | 200 次 ≥ 95% |
| M6 | 抓取失败判定（本次不做） | — |

---

## 10. 待确认

1. **锅 tag 和食物 tag 会不会同时出现在一个视角里？** 现在按「视角1 只看到锅、视角2 只看到食物」设计。如果会混在一起，`want_ids` 已能过滤，但要确认示教视角真的覆盖得到。
2. **`food_tag_id` 不合法怎么办？** Task Manager 给了一个桌上没有的 id，是直接 ERROR，还是等若干秒后重试？

---

## 11. 风险

| 风险 | 影响 | 对策 |
|---|---|---|
| 回位后再 transform，stamp 过期 | 转换失败 / 用错 flange | 检测完立即 transform + 30 s 缓冲 |
| 用调用时刻 joint_states | 机械臂动过后全错 | R3 |
| GRAB 后直接水平移动 | 刮桌面 / 拖工件 | 抬升点作为首途经点 |
| RELEASE 后直接回零 | 手指蹭锅沿 | 撤离点作为首途经点 |
| 观测位看不到 tag | 检测超时 → ERROR | 视角示教时确认覆盖 |
| 相机被预览服务占用 | 启动失败 | 运行前 stop `hotpotter-camera` |
