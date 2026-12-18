# Ported from AI4Robotics@62cee62:ros/social_nav_msgs/msg/HumanPrediction.msg (Winding Through integration).
uint32 id
bool learned                      # true: mô hình học được; false: CVM dự phòng (track còn ngắn)
PredictedMode[] modes
