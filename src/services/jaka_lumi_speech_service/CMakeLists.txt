# 中文注释说明：
# 1. 本包是语音服务骨架包。
# 2. 当前节点只把输入文本回显到输出文本，先固定输入输出边界。

cmake_minimum_required(VERSION 3.8)
project(jaka_lumi_speech_service)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)

install(PROGRAMS
  scripts/speech_service_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
