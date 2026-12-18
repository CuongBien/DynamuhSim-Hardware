# Ported from AI4Robotics@62cee62:ros/social_nav_msgs/msg/HumanTrackArray.msg (Winding Through integration).
# Mọi track đã xác nhận, đã được dự đoán về cùng thời điểm header.stamp.
std_msgs/Header header            # frame_id = odom
HumanTrack[] tracks
