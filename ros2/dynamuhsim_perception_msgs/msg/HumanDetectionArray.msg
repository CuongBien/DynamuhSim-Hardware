# Array of RGB-D human detections at the synchronized camera frame timestamp (E09.3).
std_msgs/Header header
string camera_frame_id
dynamuhsim_perception_msgs/HumanDetection[] detections
float32 inference_time_ms
float32 processing_time_ms
