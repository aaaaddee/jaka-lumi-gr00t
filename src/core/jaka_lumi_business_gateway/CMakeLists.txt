# 中文注释说明：
# 1. 本包实现 JAKA Lumi 的业务网关节点。
# 2. 它不直接控制底层硬件，而是对外暴露更稳定的业务层 action / service，
#    再把请求路由到 task_orchestrator 和 agv_server。
# 3. 第一版先实现最小闭环：
#    - RunNamedSkill.action
#    - NavigateToLocation.action
#    - QueryRobotState.srv
#    - CancelCurrentTask.srv

cmake_minimum_required(VERSION 3.8)
project(jaka_lumi_business_gateway)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(jaka_lumi_app_interfaces REQUIRED)
find_package(jaka_lumi_agv_server REQUIRED)
find_package(jaka_lumi_task_orchestrator REQUIRED)

add_executable(jaka_lumi_business_gateway_node
  src/jaka_lumi_business_gateway.cpp
)

ament_target_dependencies(jaka_lumi_business_gateway_node
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  jaka_lumi_app_interfaces
  jaka_lumi_agv_server
  jaka_lumi_task_orchestrator
)

install(TARGETS jaka_lumi_business_gateway_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
