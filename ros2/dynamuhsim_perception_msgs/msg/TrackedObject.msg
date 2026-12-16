# Single tracked 2D object in the odometry frame (E09.1 + E09.2).
uint8 TRACKING_TENTATIVE=0
uint8 TRACKING_CONFIRMED=1
uint8 TRACKING_COASTED=2

uint8 MOTION_UNKNOWN=0
uint8 MOTION_STATIC=1
uint8 MOTION_DYNAMIC=2

uint32 id
uint8 tracking_state
uint8 motion_state

# Position and velocity are expressed in TrackedObjectArray.header.frame_id (odom).
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
float32 radius
float32 confidence

# 4x4 row-major state covariance for [x, y, vx, vy].
float64[16] covariance

uint32 age
uint32 hits
uint32 missed
