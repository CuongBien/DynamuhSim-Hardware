cmake_minimum_required(VERSION 3.8)
project(dynamuhsim_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(dynamuhsim_perception_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

find_library(NVINFER_LIB nvinfer)
find_library(CUDART_LIB cudart HINTS /usr/local/cuda/lib64)
find_path(NVINFER_INCLUDE NvInfer.h HINTS /usr/local/cuda/include)
find_path(CUDART_INCLUDE cuda_runtime.h HINTS /usr/local/cuda/include)

add_library(${PROJECT_NAME}_core STATIC
  src/human_localizer.cpp
  src/scan_processor.cpp
  src/object_detector.cpp
  src/object_tracker.cpp
)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME}_core ${OpenCV_LIBS})

add_executable(dynamic_perception_node
  src/dynamic_perception_node.cpp
)
target_compile_features(dynamic_perception_node PRIVATE cxx_std_17)
target_link_libraries(dynamic_perception_node ${PROJECT_NAME}_core)
ament_target_dependencies(dynamic_perception_node
  dynamuhsim_perception_msgs
  geometry_msgs
  rclcpp
  sensor_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs
)

# The E09 LiDAR tracker can also run on systems without TensorRT.
if(NVINFER_LIB AND CUDART_LIB AND NVINFER_INCLUDE AND CUDART_INCLUDE)
  add_executable(human_detector_node
    src/human_detector_node.cpp
    src/yolo_trt_engine.cpp
  )
  target_compile_features(human_detector_node PRIVATE cxx_std_17)
  target_include_directories(human_detector_node PRIVATE ${CUDART_INCLUDE} ${NVINFER_INCLUDE})
  target_link_libraries(human_detector_node
    ${PROJECT_NAME}_core
    ${NVINFER_LIB}
    ${CUDART_LIB}
  )
  ament_target_dependencies(human_detector_node
    dynamuhsim_perception_msgs
    geometry_msgs
    message_filters
    rclcpp
    sensor_msgs
    std_msgs
    tf2
    tf2_geometry_msgs
    tf2_ros
    visualization_msgs
  )
  install(TARGETS human_detector_node DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "No TensorRT/CUDA development files. Building E09 LiDAR tracker only.")
endif()

install(TARGETS ${PROJECT_NAME}_core
  ARCHIVE DESTINATION lib
)
install(TARGETS dynamic_perception_node
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/build_yolo_trt_engine.sh
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_dynamuhsim_perception
    test/test_human_localizer.cpp
    test/test_scan_processor.cpp
    test/test_object_detector.cpp
    test/test_object_tracker.cpp
  )
  if(TARGET test_dynamuhsim_perception)
    target_compile_features(test_dynamuhsim_perception PRIVATE cxx_std_17)
    target_link_libraries(test_dynamuhsim_perception ${PROJECT_NAME}_core)
  endif()
endif()

ament_package()
