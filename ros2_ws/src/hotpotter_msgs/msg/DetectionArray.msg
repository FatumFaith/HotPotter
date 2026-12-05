# 一帧图像上的全部 tag 检测结果
# header.stamp = 图像采集时刻；header.frame_id = 相机光学系

std_msgs/Header header

hotpotter_msgs/Detection[] detections
