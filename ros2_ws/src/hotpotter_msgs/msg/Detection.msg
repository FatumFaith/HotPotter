# 单个 tag 的检测结果（相机光学系）
# 坐标系约定：pose_cam.header.frame_id 必须是相机光学系（z 向前、x 向右、y 向下）
# 时间戳约定：pose_cam.header.stamp 必须是图像采集时刻，下游据此查 joint 缓冲

int32 id

geometry_msgs/PoseStamped pose_cam

# 该 tag 的 4 个角点像素坐标，顺序：左上 -> 右上 -> 右下 -> 左下（与 PnP 物点顺序一致）
# 用于在画面上叠加检测框
float64[8] corners

# 检测质量：OpenCV 不提供 decision_margin 时置 0
int32 hamming
float64 decision_margin

# 单 tag 平面位姿存在镜像二义性（IPPE_SQUARE 两个解误差接近时为 true）
bool ambiguous
