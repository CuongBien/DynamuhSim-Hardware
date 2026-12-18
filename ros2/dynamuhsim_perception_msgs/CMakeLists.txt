cmake_minimum_required(VERSION 3.8)
project(dynamuhsim_perception_msgs)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HumanDetection.msg"
  "msg/HumanDetectionArray.msg"
  "msg/TrackedObject.msg"
  "msg/TrackedObjectArray.msg"
  "msg/HumanTrack.msg"
  "msg/HumanTrackArray.msg"
  "msg/PredictedMode.msg"
  "msg/HumanPrediction.msg"
  "msg/HumanPredictionArray.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
