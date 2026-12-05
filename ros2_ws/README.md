# ros2_ws · 标定与运行节点

第一阶段只需要两个节点：一个把机械臂状态变成 TF，一个把图像变成 tag 位姿。
两者一起，就凑齐了 easy_handeye2 采样需要的两条 TF 链。

## 目录

```
ros2_ws/src/
├── hotpotter_msgs/        Detection / DetectionArray / Detect 服务
├── hotpotter_arm/         arm_node：机械臂反馈 + 法兰 TF（只读）
│   └── launch/calib.launch.py
└── hotpotter_detector/    detector_node：AprilTag 检测 + tag TF
```

## 两条 TF 链（easy_handeye2 到底要什么）

```
base_link ──①arm_node──▶ flange ──②哑元静态──▶ camera_color_optical_frame ──③detector──▶ tag_5
      └──────────── robot_effector_frame ───────────┘
                                          └──── tracking_base_frame ────┘  └─ tracking_marker_frame ─┘
```

| # | 谁发 | 类型 | 作用 |
|---|---|---|---|
| ① | `arm_node` | 动态，50 Hz | `base_link → flange`，机械臂此刻的姿态 |
| ② | launch 里的 `static_transform_publisher` | **静态** | `flange → camera`，相机装在法兰上的**初始猜测** |
| ③ | `detector` | 动态，随图像 | `camera → tag_<id>`，tag 在相机系下的位姿 |

### 「tag TF」是什么

detector 每帧都会算出 tag 在**相机光学系**下的 6DoF 位姿（`T_cam_tag`）。把它广播成 TF，下游就能直接
`lookup_transform('camera_color_optical_frame', 'tag_5')` 拿到它，不用自己解析消息。

easy_handeye2 采样的「跟踪链」就是查这条：`tracking_base_frame`（相机）→ `tracking_marker_frame`（tag）。
**没有这条 TF，它一个样本都采不到。**

### 「哑元静态 TF」是什么

厂商和 `easy_handeye2` 都不知道相机具体装在法兰的哪个位置——这恰恰是要标定的量。
但采样时 TF 树必须连通，所以 `easy_handeye2` 的 `calibrate.launch.py` 会先发一条
«法兰 → 相机» 的**假**变换（默认平移 0.1 m），把链临时接上。

- 它只是**初值**，取多少都不影响标定结果，算法会把真实外参解出来
- 结果算出来后，这条哑元链被标定结果取代
- 我们不走它的 launch（那会顺带拉起 rqt 图形界面），所以在 `calib.launch.py` 里自己发一条同样的

**不要在别处再发一条 `flange → camera`**：TF 树里同一对父子只能有一个父节点，重复会互相打架。

## 构建

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 运行

```bash
# 相机独占：先让出预览服务
sudo systemctl stop hotpotter-camera

# 终端 A：相机驱动
ros2 launch orbbec_camera gemini_301_series.launch.py

# 终端 B：机械臂 + 检测 + 哑元 TF
ros2 launch hotpotter_arm calib.launch.py \
  can_iface:=can1 \
  camera_frame:=camera_color_optical_frame
```

`camera_frame` 必须和 `camera_info.header.frame_id` 完全一致。先确认：

```bash
ros2 topic echo /camera/color/camera_info --field header.frame_id --once
```

## 验证

```bash
# 1. 机械臂 TF 是否在动
ros2 run tf2_ros tf2_echo base_link flange

# 2. 检测结果
ros2 topic echo /detector/result --once

# 3. 完整链：这条能查到，easy_handeye2 就能采样本
ros2 run tf2_ros tf2_echo base_link tag_5

# 4. 服务
ros2 service call /detector/detect hotpotter_msgs/srv/Detect \
  "{min_stamp_sec: 0.0, want_ids: [5], wait_timeout_s: 2.0}"
```

## 与 easy_handeye2 的参数对照

```bash
ros2 run easy_handeye2 handeye_server --ros-args \
  -p name:=piper_eih \
  -p calibration_type:=eye_in_hand \
  -p robot_base_frame:=base_link \
  -p robot_effector_frame:=flange \
  -p tracking_base_frame:=camera_color_optical_frame \
  -p tracking_marker_frame:=tag_5
```

| easy_handeye2 参数 | 本工程对应 |
|---|---|
| `robot_base_frame` | `base_link` |
| `robot_effector_frame` | `flange`（arm_node 发） |
| `tracking_base_frame` | `camera_color_optical_frame` |
| `tracking_marker_frame` | `tag_<id>`（detector 发） |

## 注意事项

- **相机独占**：`server.py`、`orbbec_camera`、`gemini_301_series.launch.py` 三者互斥，同时开会 `uvc_open failed: -6`
- **CAN 口是 `can1`**：`can0` 是板载 SPI 那路，初始化失败（`tcan4x5x: Failed to init module`）
- **采样要停稳**：easy_handeye2 取的是「最新」TF，不是按时间戳配对；摆好姿态后停 1~2 秒再按空格
- **示教模式很方便**：机械臂在 `TEACHING_MODE` 时可以手拖摆位，正好配合 `freehand_robot_movement=true`
- `tag_size_m` 是**黑框外边缘边长**（23.4 mm），不是整块 30 mm；用错会让所有距离偏大 28%

## 已安装的第三方包

`src/` 下已内置 `easy_handeye2` 与 `easy_handeye2_msgs`（LGPLv3，来自
[marcoesposito1988/easy_handeye2](https://github.com/marcoesposito1988/easy_handeye2)）。
板端无法直连 PyPI / GitHub，所以这两个包与 `transforms3d` 的 wheel 都是从开发机拷进去的。

| 依赖 | 版本 | 安装方式 |
|---|---|---|
| `colcon` | 0.3.0 | `apt install python3-colcon-common-extensions` |
| `transforms3d` | 0.4.2 | wheel 离线安装（apt 的 0.3.1 与 numpy 1.26 不兼容） |
| `easy_handeye2` | 0.5.0 | 源码内置，colcon 构建 |
