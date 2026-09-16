# 中文注释说明：
# 1. 本包定义感知层对外输出的最小消息边界。
# 2. 当前只给出目标与快照两类消息，便于 perception_server 先占好接口位置。

cmake_minimum_required(VERSION 3.8)
project(jaka_lumi_perception_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PerceptionTarget.msg"
  "msg/PerceptionSnapshot.msg"
  DEPENDENCIES builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
