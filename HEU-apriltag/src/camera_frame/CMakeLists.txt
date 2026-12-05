cmake_minimum_required(VERSION 3.16)
project(camera_frame)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc videoio calib3d)

# ============================================================
# 采集节点（原有）
# ============================================================
add_library(camera_source SHARED src/source_node.cpp)
target_compile_features(camera_source PRIVATE cxx_std_20)
target_compile_options(camera_source PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(camera_source
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  camera_info_manager
  cv_bridge
)
target_include_directories(camera_source PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(camera_source ${OpenCV_LIBS})
rclcpp_components_register_nodes(camera_source "camera_frame::SourceNode")

add_executable(camera_source_node src/main.cpp)
target_compile_features(camera_source_node PRIVATE cxx_std_20)
ament_target_dependencies(camera_source_node rclcpp)
target_link_libraries(camera_source_node camera_source)

# ============================================================
# 解码节点（ChArUco → 位姿 → Foxglove）
# ============================================================
add_library(camera_decode SHARED src/decode_node.cpp)
target_compile_features(camera_decode PRIVATE cxx_std_20)
target_compile_options(camera_decode PRIVATE -Wall -Wextra)
ament_target_dependencies(camera_decode
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  camera_info_manager
  cv_bridge
  geometry_msgs
  tf2
  tf2_ros
  visualization_msgs
)
target_include_directories(camera_decode PRIVATE ${OpenCV_INCLUDE_DIRS})
# 注意：ament_target_dependencies 用的是 plain 签名，
#       所以这里不能再写 PRIVATE，否则报
#       "The plain signature for target_link_libraries has already been used"
target_link_libraries(camera_decode ${OpenCV_LIBS})
# 解码组件：C++ 命名空间是 decode_node（与采集节点的 camera_frame 分开）
rclcpp_components_register_nodes(camera_decode "decode_node::DecodeNode")

add_executable(decode_node src/decode_main.cpp)
target_compile_features(decode_node PRIVATE cxx_std_20)
ament_target_dependencies(decode_node rclcpp)
target_link_libraries(decode_node camera_decode)

# ============================================================
# 安装
# ============================================================
install(TARGETS camera_source LIBRARY DESTINATION lib)
install(TARGETS camera_source_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS camera_decode LIBRARY DESTINATION lib)
install(TARGETS decode_node DESTINATION lib/${PROJECT_NAME})
# launch 目录（排除 py_compile 生成的 __pycache__）
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)

ament_package()
