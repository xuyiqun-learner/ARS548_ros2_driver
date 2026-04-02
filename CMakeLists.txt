cmake_minimum_required(VERSION 3.8)
project(radar_parser)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 定义消息文件
set(msg_files
  "msg/UdpMsg.msg"
  "msg/DetectionMsg.msg"
  "msg/ObjectMsg.msg"
  "msg/StatusMsg.msg"
)

# 生成消息
rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  DEPENDENCIES std_msgs
)

# 添加可执行文件
add_executable(udp_receive_parser_node 
                 src/udp_parser_node.cpp
                 src/udp_receiver_node.cpp)
ament_target_dependencies(udp_receive_parser_node
  rclcpp
  std_msgs
)
rosidl_target_interfaces(udp_receive_parser_node
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)

add_executable(radar_pointcloud_viz src/pointcloud_viz.cpp)
ament_target_dependencies(radar_pointcloud_viz
  rclcpp
  sensor_msgs
  std_msgs
)
rosidl_target_interfaces(radar_pointcloud_viz
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)

# 安装
install(TARGETS
  udp_receive_parser_node
  radar_pointcloud_viz
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  msg
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()