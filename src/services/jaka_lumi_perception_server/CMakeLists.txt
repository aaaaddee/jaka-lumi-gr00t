# 中文注释说明：
# 1. 本包是感知服务骨架包。
# 2. 当前只提供一个占位节点，周期发布空的感知快照。

cmake_minimum_required(VERSION 3.8)
project(jaka_lumi_perception_server)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(jaka_lumi_perception_interfaces REQUIRED)

install(PROGRAMS
  scripts/perception_server_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
