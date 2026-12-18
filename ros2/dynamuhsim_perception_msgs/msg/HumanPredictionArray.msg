# Ported from AI4Robotics@62cee62:ros/social_nav_msgs/msg/HumanPredictionArray.msg (Winding Through integration).
std_msgs/Header header            # stamp = thời điểm quan sát cuối dùng để dự báo; frame_id = odom
HumanPrediction[] humans
float32[] conformal_radius        # q_h, h = 0..H (q_0 = 0), cùng lưới dt; toàn 0 nếu tắt conformal
string predictor                  # "socialvae" | "moflow" | "transmotion" | "cvm" | "cvm-fallback"
