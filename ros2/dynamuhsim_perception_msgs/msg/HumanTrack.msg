# Ported from AI4Robotics@62cee62:ros/social_nav_msgs/msg/HumanTrack.msg (Winding Through integration).
uint32 id
geometry_msgs/Point position      # frame của header mảng (odom)
geometry_msgs/Vector3 velocity    # m/s
float32 confidence
uint8 SOURCE_CAMERA = 0
uint8 SOURCE_LIDAR = 1
uint8 SOURCE_FUSED = 2
uint8 SOURCE_GHOST = 3
uint8 source                      # nguồn của lần cập nhật gần nhất
float32 time_since_camera         # giây kể từ lần camera thấy người này
# Hướng C: keypoint 3D COCO-17 (x, y, z odom, NaN nếu thiếu) của lần camera gần nhất ghép vào track,
# đo lúc (header.stamp - time_since_camera). Rỗng nếu detector không chạy pose.
float32[] keypoints
# Hướng thân từ LiDAR 2D (leg_pose_tracker, Gao et al. JIRS 2025): yaw trong frame của header (rad), chỉ dùng khi
# has_yaw = true. yaw_std là độ lệch chuẩn của KF (rad).
bool has_yaw
float32 yaw
float32 yaw_rate
float32 yaw_std
