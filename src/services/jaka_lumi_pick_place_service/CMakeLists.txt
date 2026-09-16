# 中文注释说明：
# 1. 本包安装 Python action server 节点。
# 2. 节点内部先兼容旧 demo 话题，后续可替换成真实感知与运动执行。

cmake_minimum_required(VERSION 3.8)
project(jaka_lumi_pick_place_service)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(jaka_lumi_app_interfaces REQUIRED)

install(PROGRAMS
  scripts/pick_place_service_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
