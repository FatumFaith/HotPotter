# HotPotter · Gemini 305 实时可视化

工作目录位于 RDK X5：/home/sunrise/Workspace/HotPotter。

在电脑浏览器同时查看 Gemini 305 的彩色画面和深度伪彩画面，点击深度图获取该点的实际距离。深度已通过**硬件 D2C 对齐到彩色视角**，因此同坐标点击即可得到该彩色像素的真实距离。支持相机曝光/增益/白平衡调节、保存 JPEG、全屏、暂停预览和相机断开后的自动重连。

## 启动

板端已安装 Orbbec SDK 2.10.6、OpenCV、nlohmann-json3-dev 和官方 udev 权限规则。无需 sudo 运行采集。

~~~bash
ssh sunrise@192.168.127.10
cd ~/Workspace/HotPotter
./run.sh
~~~

默认监听板端 127.0.0.1:8765。在电脑另一个终端建立转发：

~~~bash
ssh -N -L 18765:127.0.0.1:8765 sunrise@192.168.127.10
~~~

电脑浏览器访问 http://127.0.0.1:18765 。如果 18765 已经被本次调试建立的转发占用，直接打开网页即可。

已部署 systemd 服务时，使用以下命令管理，勿同时启动两个采集实例：

~~~bash
sudo systemctl start hotpotter-camera
sudo systemctl stop hotpotter-camera
sudo systemctl restart hotpotter-camera
journalctl -u hotpotter-camera -n 50 --no-pager
~~~

## 页面操作

- 两路采集配置均为 640 × 480、30 FPS。实际帧率见页面。
- 点击深度图读取所选深度像素的毫米距离；默认选择中心。无效深度值 0 不显示为距离。
- 深度伪彩固定映射 0.2–5.0 m，近处为红色、远处为紫色，超出范围的有效深度会被颜色截断，距离读数仍为原始深度乘以设备 scale。
- 深度已由相机 ASIC 完成 D2C 对齐（`hw_d2c` 字段可确认），与彩色图同视角同分辨率，同坐标可直接互查。
- 深度伪彩图只用于人眼观察，按 1/2 频率重绘（15 FPS）以省 CPU；**原始深度仍是逐帧 30 FPS**，测距与 AprilTag 用的是原始数组，不受影响。可用环境变量 `HOTPOT_DEPTH_JPEG_DIV` 调整。
- 相机参数面板可关闭自动曝光并手动设定曝光值，用于压制过曝；增益与白平衡同理。
- 暂停按钮或空格键冻结预览；采集进程继续运行。
- 保存当前帧下载服务器最新 JPEG，暂停时保存的图片仍可能是更新后的帧。
- 最近帧距今为板端接收后到查询状态时的时间，不是端到端显示延迟。

## 文件与接口

- native/camera_capture.cpp：Orbbec SDK C++ 采集、深度着色与 JPEG 编码。
- server.py：Python 标准库 HTTP 服务；只保留最新帧，慢客户端跳过旧帧，采集进程退出后自动重启。
- web/index.html：无前端构建依赖的网页。
- tools/log_diag.py：相机链路诊断，把 dmesg、journalctl 与实时状态合成时间线并按服务启动分段，用于区分「USB 链路故障」与「UVC 数据流断供」。
- native/align_test.cpp：深度-彩色对齐测试，量化「按索引直接查深度」的误差，并给出视差像素数与投影校验。
- /api/status：设备、帧率、帧序号、连接状态与当前相机参数。
- /api/depth?x=0.5&y=0.5：归一化深度坐标测距（已对齐）。
- /api/camera：不带参数读取当前曝光/增益/白平衡；带参数下发设置，例如 `/api/camera?auto_exposure=off`、`/api/camera?exposure=60`。
- /stream/color、/stream/depth：MJPEG 视频。
- /snapshot/color.jpg、/snapshot/depth.jpg：最新 JPEG。

## 深度-彩色对齐（D2C）

Gemini 305 规格书 4.9 节：深度原点与彩色原点同在左 RGB 模组光心，**基线为 0**。因此两图错位不来自视差，而来自内参差异（实测主点在垂直方向相差约 2.66 像素，合计约 3 像素）。不做对齐时，按彩色像素坐标直接查深度会有大量错误，在掠射的桌面上尤其明显。

采集程序启动时自动选择被 `getD2CDepthProfileList` 认可的 profile 对并开启 `ALIGN_D2C_HW_MODE`；若不支持则回退为不对齐并打印警告，不会导致服务不可用。

注意两条实测坑：

- 硬件 D2C 不能用 `enableVideoStream(w,h,fps,fmt)` 泛泛开流，必须用 `enableStream(profile)` 指定经过校验的 profile 对。
- 调用 `pipe->enableFrameSync()` 会导致一个 FrameSet 都不输出，本机不可用。

对齐测试：

~~~bash
sudo systemctl stop hotpotter-camera   # 相机独占，先让出
./build/align_test --probe             # 查看设备支持的对齐组合
./build/align_test --hw --frames 40    # 硬件 D2C 逐像素误差与对比图
~~~

## 设备与故障排查

本次验证设备为 Gemini 305，固件 1.0.70，USB 3.2。未升级相机固件。

官方 USB 权限规则：/etc/udev/rules.d/99-obsensor-libusb.rules。
USB 传输缓冲已设为 256 MB，由 orbbec-usb-buffer.service 在开机时设置。

如果画面频繁重连，先跑诊断脚本，它会按服务启动分段并指出故障层级：

~~~bash
./tools/log_diag.py report --minutes 30   # 归因：USB 链路 / 设备抢占 / UVC 断供
./tools/log_diag.py watch --seconds 60    # 抓「进程活着但不出帧」的卡顿
~~~

本次排查结论：`OB_FRAME_AGGREGATE_OUTPUT_ALL_TYPE_FRAME_REQUIRE` 会让深/彩两路凑不齐时整体停摆，配合 6 秒看门狗会形成「判死→重启→reset 相机→再停摆」的死循环。已改为 `ANY_SITUATION` + 缓存补齐 + 10 秒活性看门狗。

**同一时刻只能有一个进程占用相机**，systemd 服务与 `run.sh`、ROS2 驱动三者互斥，否则会互相踢掉并产生 `uvc_open failed: -6`。

ROS 2 Humble 驱动 2.10.7 已安装。单独使用 ROS 时先停预览服务，避免两个程序占用相机：

~~~bash
sudo systemctl stop hotpotter-camera
source /opt/ros/humble/setup.bash
ros2 run orbbec_camera list_devices_node
ros2 launch orbbec_camera gemini_301_series.launch.py
~~~

官方上游：https://github.com/orbbec/OrbbecSDK_v2 和 https://github.com/orbbec/OrbbecSDK_ROS2 。
