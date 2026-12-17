# Single RGB-D human detection (E09.3).
string class_name
uint32 class_id
float32 confidence

# 2D bounding box in RGB pixel coordinates [0..width, 0..height].
float32 bbox_xmin
float32 bbox_ymin
float32 bbox_xmax
float32 bbox_ymax

# 3D position in camera_frame_id and in header.frame_id (odom), in meters.
geometry_msgs/Point position_camera
geometry_msgs/Point position_odom
bool has_odom_pose
float32 depth_m
uint32 valid_depth_samples
