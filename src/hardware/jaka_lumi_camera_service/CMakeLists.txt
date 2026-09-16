# 中文注释说明：
# 1. 安装相机接入 Python 节点和 launch 文件。
# 2. 节点只依赖标准 ROS2 Image 消息，避免把 Orbbec SDK 绑定进业务代码。

cmake_minimum_required(VERSION 3.8)
project(jaka_lumi_camera_service)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

install(PROGRAMS
  scripts/camera_service_node.py
  scripts/v4l2_color_camera_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
