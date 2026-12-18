# Single unified semantic + geometric tracked object in the odometry frame (E09.4).
uint8 TRACKING_TENTATIVE=0
uint8 TRACKING_CONFIRMED=1
uint8 TRACKING_COASTED=2

uint8 MOTION_UNKNOWN=0
uint8 MOTION_STATIC=1
uint8 MOTION_DYNAMIC=2

uint8 CLASS_UNKNOWN=0
uint8 CLASS_PERSON=1

uint8 SOURCE_LIDAR=1
uint8 SOURCE_RGBD=2

uint32 id
uint8 class_id
string class_name
uint8 tracking_state
uint8 motion_state

# Bitmask of currently active sources (SOURCE_LIDAR | SOURCE_RGBD) and human-readable names.
uint8 source_mask
string[] sources

# Position and velocity are expressed in FusedObjectArray.header.frame_id (odom).
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
float32 radius
float32 confidence
float32 semantic_confidence

# 4x4 row-major state covariance for [x, y, vx, vy].
float64[16] covariance

# Last observation timestamps and ages (seconds relative to header.stamp; < 0 if never observed).
builtin_interfaces/Time last_lidar_stamp
builtin_interfaces/Time last_camera_stamp
float32 lidar_age_s
float32 camera_age_s
uint32 age
uint32 lidar_hits
uint32 camera_hits
uint32 missed
