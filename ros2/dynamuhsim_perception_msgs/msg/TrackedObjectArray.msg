# Array of tracked objects in the odometry frame at the scan midpoint (first beam if deskew is disabled).
std_msgs/Header header
dynamuhsim_perception_msgs/TrackedObject[] objects
float32 processing_time_ms
