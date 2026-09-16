cmake_minimum_required(VERSION 3.8)
project(jaka_lumi_task_orchestrator)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(jaka_lumi_agv_server REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/RunTask.action"
  DEPENDENCIES builtin_interfaces
)

add_executable(jaka_lumi_task_orchestrator_node
  src/jaka_lumi_task_orchestrator.cpp
)

ament_target_dependencies(jaka_lumi_task_orchestrator_node
  rclcpp
  rclcpp_action
  control_msgs
  moveit_msgs
  trajectory_msgs
  builtin_interfaces
  jaka_lumi_agv_server
  rosidl_default_generators
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(jaka_lumi_task_orchestrator_node ${cpp_typesupport_target})

install(TARGETS jaka_lumi_task_orchestrator_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
