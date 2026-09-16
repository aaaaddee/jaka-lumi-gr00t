# 中文注释说明：
# 1. 本包是 Agent 服务骨架包。
# 2. 当前只保留一个轻量命令入口，把用户输入转成待执行技能请求文本。

cmake_minimum_required(VERSION 3.8)
project(jaka_lumi_agent_service)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(jaka_lumi_app_interfaces REQUIRED)

install(PROGRAMS
  scripts/agent_service_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
