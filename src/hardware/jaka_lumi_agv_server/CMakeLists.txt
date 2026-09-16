# 中文注释说明：
# 1. 这是 JAKA Lumi AGV 底盘节点的构建脚本。
# 2. 第一版只编译一个可执行节点，并安装 launch 资源。

cmake_minimum_required(VERSION 3.8)
project(jaka_lumi_agv_server)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/MoveToMarker.action"
  DEPENDENCIES builtin_interfaces
)

add_executable(jaka_lumi_agv_server_node
  src/jaka_lumi_agv_server.cpp
)

ament_target_dependencies(jaka_lumi_agv_server_node
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  std_srvs
  tf2_ros
  rosidl_default_generators
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(jaka_lumi_agv_server_node ${cpp_typesupport_target})

install(TARGETS jaka_lumi_agv_server_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
