# 手眼标定操作手册（网页版）

> 适用：RDK X5 + Gemini 305（腕部）+ PiPER X（桌面固定）+ tag25h9 标定板
> 工具：`hotpotter_arm` / `hotpotter_detector` / `hotpotter_calib_web`
> 本手册所有操作都在网页里完成，不需要 ROS 命令行。

---

## 0. 先说清楚三件事

**① 标定的是哪一段**

```
T_base_tag = T_base_flange · T_flange_cam · T_cam_tag
                              ↑ 本手册要标的
```

`T_flange_cam` = 相机光心在**法兰坐标系**下的位姿，固定值，只有拆装相机才需要重标。

**② 精度预期**

单 tag 方案（本工具默认）实测可达 **2~5 mm** 级别。误差主要来自：
标签像素尺寸、标定板平整度、机械臂重复性、样本姿态多样性。

**③ 目前只做了「相机→法兰」**

`T_flange_tcp`（夹爪指尖）和 `T_tag_grasp`（标签→抓取位）**不在本手册范围内**，
它们分别由夹爪图纸和每类工件示教确定。缺它们照样能标定，但抓取会偏。

---

## 1. 前置条件

### 1.1 硬件摆放

| 项 | 要求 |
|---|---|
| 标定板 | 固定在桌面上，**全程不能动**；用胶带或夹具压死 |
| 板面平整度 | < 0.5 mm；翘边会让位姿漂 |
| 距离 | 相机距板 **15~20 cm**（Gemini 305 最佳 7~50 cm，近距离像素更足） |
| 角度 | 不要正对也不要太斜，**30°~60°** 之间位姿最稳 |
| 环境光 | 避免显示器/灯光直射板面；过曝会吃掉黑色边框 |

> **本次实测发现的问题**：现有 2×2 板上 4 个 tag 贴得太紧，相邻 tag 之间白边不足
> 1 个模块宽度，导致 id 0 和 id 3 检出不稳定，只有 id 1、id 2 能稳定识别。
> 处理方式二选一：
> - **先用单 tag（id 2）跑通**（本工具默认 `target_tag_id:=2`）
> - **重做一块板**：每个 tag 四周留 ≥ 1 格白边，tag 之间间距 ≥ 10 mm

### 1.2 机械臂状态

- 机械臂上电，CAN 连接正常（`can1`，不是 `can0`）
- 处于 `TEACHING_MODE` 时可以**手拖摆位**，正好配合本流程
- 如需程序移动，需要先切到 `CAN_CTRL` 模式（`MotionCtrl_2`）

### 1.3 相机独占

预览服务和 ROS 驱动**不能同时跑**，否则 `uvc_open failed: -6`：

```bash
sudo systemctl stop hotpotter-camera
```

---

## 2. 启动

```bash
# 终端 1：相机驱动
source /opt/ros/humble/setup.bash
ros2 launch orbbec_camera gemini_301_series.launch.py

# 终端 2：标定三件套（机械臂反馈 + 按需检测 + 网页控制台）
source ~/Workspace/HotPotter/ros2_ws/install/setup.bash
ros2 launch hotpotter_arm calib.launch.py target_tag_id:=2
```

网页访问（两种方式任选）：

```bash
# A. 同一局域网，直接开
http://10.20.40.76:8770

# B. 走 SSH 隧道（更稳）
ssh -N -L 8770:127.0.0.1:8770 sunrise@192.168.127.10
# 然后浏览器打开 http://127.0.0.1:8770
```

> launch 同时会发一条 `flange → camera` 的哑元静态 TF（z=0.1 m），仅供
> easy_handeye2 / RViz 交叉验证；网页工具不依赖它。不想要就加 `publish_dummy_tf:=false`。

---

## 3. 网页操作流程

界面分左右两栏：左边实时画面 + 操作按钮，右边状态 + 样本列表。

### 第 1 步：确认链路

顶部三个状态灯：

| 灯 | 含义 | 不亮的排查 |
|---|---|---|
| 视频 ● | 收到图像 | 相机驱动没起 / 被预览服务占用 |
| 检测服务 ● | `/detector/detect` 可用 | detector 节点没起 |
| 机械臂 ● | 关节 + 法兰位姿都在 | `arm_node` 没起 / CAN 口不对 |

### 第 2 步：点一次「检测一次」

画面左上角会出现 `id=2 z=0.239m` 之类的叠加文字，右侧「最近检测」同步显示。

- **看不到任何 tag**：把板子摆到画面中央、拉近到 15 cm 左右
- **只看到部分 id**：正常（白边不足），只要**靶标 id 能稳定出现**就行

### 第 3 步：摆位 + 采样（核心）

**每个姿态按一次「拍照采样」（或按空格）**，重复 **12~20 次**。

摆位要求（很重要，直接决定精度）：

| 要点 | 说明 |
|---|---|
| 绕 Z 轴转 | 至少 3 个不同朝向（0° / +30° / −30°） |
| 绕 X、Y 倾斜 | 俯仰 ±20°、横滚 ±20° 各来几组 |
| 不要只平移 | 纯平移解不出旋转分量，标定会退化 |
| 每次停稳 | 手松开后等 1~2 秒再按空格 |
| 保持距离 | 全程 15~20 cm，别忽远忽近 |
| 别出画面 | 靶标必须在画面内且完整 |

每次采样会提示「已采样 #N（共 M），图像差 xx ms」。图像差 ≤ 33 ms 表示图像与机械臂
位姿配对良好；如果报「机械臂还在动」，松手等稳再采。

### 第 4 步：解算

样本 ≥ 12 后点「解算」。默认用 Park 算法，其余 4 种（Tsai / Horaud / Andreff /
Daniilidis）可以用命令行重跑对比：

```bash
curl -X POST "http://127.0.0.1:8770/api/solve?method=Tsai-Lenz"
```

结果会显示 4 个数字：

| 字段 | 含义 | 合格线 |
|---|---|---|
| 相机位置 | 相机光心在法兰系下的 xyz（mm） | 与实物目测一致 |
| 相机姿态 | 相机姿态 RPY（°） | 与安装方向一致 |
| **平移离散** | 所有样本反算的靶标位置离散度 | **< 3 mm** |
| **旋转离散** | 同上，旋转标准差 | **< 1°** |

> 这两个"离散"比任何重投影误差都更贴近实际：标定正确时，同一个靶标在基座系下的
> 位置应该**处处相同**。离散大 = 样本姿态不够多样，或者采样时机械臂没停稳。

### 第 5 步：保存

点「保存 yaml」，写到：

```
~/Workspace/HotPotter/calib/config/handeye.yaml
```

同时所有样本（图像 + json）都存在
`~/Workspace/HotPotter/calib/data/session_<时间戳>/`，方便复算和追责。

---

## 4. 结果怎么用

```yaml
parent_frame: flange
child_frame: camera_color_optical_frame
translation_mm: [x, y, z]
rotation_quat_xyzw: [x, y, z, w]
meta:
  method: Park
  samples: 16
  target_spread_mm: 1.8
  target_spread_deg: 0.4
```

运行时的用法：

```
T_base_tag = T_base_flange(q) · T_flange_cam · T_cam_tag
```

注意 `T_base_flange(q)` 要用**图像拍摄那一刻**的关节角/法兰位姿——相机有约 47 ms 管道
延迟，用"当前"值会引入误差。本工具的采样逻辑已经这样做了，业务代码也要照做。

---

## 5. 故障排查

| 症状 | 原因 | 处理 |
|---|---|---|
| 网页打不开 | 端口被旧进程占用 | `ss -ltnp \| grep 8770`，杀掉旧进程 |
| 「检测服务未就绪」 | detector 没起 / 崩了 | 看 `ros2 node list`、查 detector 日志 |
| 「没检测到靶标」 | 距离太远 / 角度太斜 / 白边不足 | 拉近到 15 cm、摆正、换一个 id |
| 「机械臂还在动」 | 手没松开或刚拖完 | 等 1~2 秒再采 |
| 「图像不够新」 | 相机没出图 | `ros2 topic hz /camera/color/image_raw` |
| 「找不到匹配的位姿」 | arm_node 停止发布 | 查 CAN、`ros2 topic hz /arm/flange_pose` |
| 解算后离散很大 | 样本姿态太单一 / 没停稳 | 删掉可疑样本，补采不同姿态 |
| `uvc_open failed: -6` | 相机被预览服务占用 | `sudo systemctl stop hotpotter-camera` |

**关键命令**：

```bash
ros2 node list
ros2 topic hz /camera/color/image_raw
ros2 topic hz /arm/flange_pose
ros2 service call /detector/detect hotpotter_msgs/srv/Detect \
  "{min_stamp_sec: 0.0, want_ids: [2], wait_timeout_s: 3.0}"
```

---

## 6. 性能实测（本次现场数据）

| 项 | 数值 | 说明 |
|---|---|---|
| 单次检测耗时 | **≈ 110 ms** | 848×530，A55；因此**不做连续检测** |
| 检测模式 | 按需（service 触发） | 空闲 CPU ≈ 0（只剩图像消息反序列化） |
| 图像管道延迟 | **≈ 47 ms**（中位） | 用 depth=1 QoS 实测；更早测到的 0.4 s 是订阅端队列积压的假象 |
| 采样图像-位姿差 | 0~33 ms | 一帧以内，满足要求 |
| 机械臂发布 | 20 Hz | 够用；50 Hz 更平滑但更吃 CPU |

> 最初的实现是「每帧检测 + 持续发布 `/detector/result`」，结果 CPU 打到 300%、
> 帧堆积、检测结果变陈旧，表现就像"标签在闪"。改成按需检测后恢复正常。

---

## 7. 已知限制

1. **单 tag 标定**：只用 `target_tag_id` 指定的一个 tag。多 tag 板融合需要先标板模型
   （tag 之间的相对位姿），样本 json 里已经存了全部检测，后续可直接离线做，不用重采。
2. **没有触碰验证工具**：目前用「平移/旋转离散」判断质量，建议再用实物验证一次
   （让末端去碰已知点，量偏差 < 2 mm）。
3. **没有测 TCP**：`T_flange_tcp` 需要夹爪图纸或示教。
4. **示教模式采样**：手拖摆位天然满足 `freehand`，但如果要自动化采点，需要先实现
   关节位姿运动接口（`/control/move_joints`，尚未实现）。
