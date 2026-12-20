cmake_minimum_required(VERSION 3.18)
project(dynamuhsim_perception)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:-Wall;-Wextra;-Wpedantic>")
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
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

find_library(NVINFER_LIB nvinfer REQUIRED)
# Jetson Orin. The build can run without access to the GPU.
set(CMAKE_CUDA_ARCHITECTURES 87 CACHE STRING "Target GPU architectures")
if(NOT DEFINED CMAKE_CUDA_COMPILER AND NOT DEFINED ENV{CUDACXX})
  find_program(CMAKE_CUDA_COMPILER nvcc HINTS /usr/local/cuda/bin REQUIRED)
endif()
enable_language(CUDA)
find_package(CUDAToolkit REQUIRED)
add_library(yolo_preprocess STATIC src/yolo_preprocess.cu)
set_target_properties(yolo_preprocess PROPERTIES CUDA_STANDARD 17 CUDA_STANDARD_REQUIRED ON)
target_link_libraries(yolo_preprocess PUBLIC CUDA::cudart)

add_library(${PROJECT_NAME}_core STATIC
  src/human_localizer.cpp
  src/scan_processor.cpp
  src/object_detector.cpp
  src/object_tracker.cpp
  src/sensor_fusion.cpp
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

add_executable(sensor_fusion_node
  src/sensor_fusion_node.cpp
)
target_compile_features(sensor_fusion_node PRIVATE cxx_std_17)
target_link_libraries(sensor_fusion_node ${PROJECT_NAME}_core)
ament_target_dependencies(sensor_fusion_node
  builtin_interfaces
  dynamuhsim_perception_msgs
  geometry_msgs
  rclcpp
  std_msgs
  tf2
  tf2_ros
  visualization_msgs
)

add_executable(human_detector_node
  src/human_detector_node.cpp
  src/yolo_trt_engine.cpp
)
target_compile_features(human_detector_node PRIVATE cxx_std_17)
target_link_libraries(human_detector_node
  ${PROJECT_NAME}_core
  ${NVINFER_LIB}
  yolo_preprocess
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

set(PERCEPTION_TARGETS
  dynamic_perception_node
  sensor_fusion_node
  human_detector_node
)

install(TARGETS ${PROJECT_NAME}_core
  ARCHIVE DESTINATION lib
)
install(TARGETS ${PERCEPTION_TARGETS}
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
  ament_add_gtest(test_yolo_preprocess test/test_yolo_preprocess.cpp)
  if(TARGET test_yolo_preprocess)
    target_link_libraries(test_yolo_preprocess ${PROJECT_NAME}_core yolo_preprocess)
  endif()
  ament_add_gtest(test_dynamuhsim_perception
    test/test_human_localizer.cpp
    test/test_scan_processor.cpp
    test/test_object_detector.cpp
    test/test_object_tracker.cpp
    test/test_sensor_fusion.cpp
  )
  if(TARGET test_dynamuhsim_perception)
    target_compile_features(test_dynamuhsim_perception PRIVATE cxx_std_17)
    target_link_libraries(test_dynamuhsim_perception ${PROJECT_NAME}_core)
  endif()
endif()

ament_package()
