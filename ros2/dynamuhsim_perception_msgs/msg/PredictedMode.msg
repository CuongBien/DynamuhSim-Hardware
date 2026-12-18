# Ported from AI4Robotics@62cee62:ros/social_nav_msgs/msg/PredictedMode.msg (Winding Through integration).
float32 weight                    # tổng trọng số các mode của một người = 1
float32 dt                        # bước thời gian của lưới dự báo (s), ví dụ 0.4
float32[] x                       # x[0] = vị trí hiện tại, x[1..H] = tương lai
float32[] y
