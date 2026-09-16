# 中文注释说明：
# 1. 这是 JAKA MiniCobo 机械臂动作服务包的构建脚本。
# 2. 该脚本会编译节点、链接 SDK 头文件/库，并安装启动资源。

cmake_minimum_required(VERSION 3.8)
project(jaka_lumi_minicobo_arm_server)

set(CMAKE_BUILD_TYPE Debug)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
option(BUILD_JAKA_SERVO_J_SERVER "Build the experimental servo_j trajectory server" OFF)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_visual_tools REQUIRED)
find_package(moveit_core REQUIRED)


# Optionally find additional dependencies
# find_package(Boost REQUIRED)

# Declare executable targets
add_executable(jaka_lumi_arm_joint_move_server src/jaka_lumi_arm_joint_move_server.cpp)
add_executable(jaka_lumi_eef_safety_bridge src/jaka_lumi_eef_safety_bridge.cpp)
if(BUILD_JAKA_SERVO_J_SERVER)
  add_executable(jaka_lumi_arm_servo_j_server src/jaka_lumi_arm_servo_j_server.cpp)
endif()

# Link libraries
if(BUILD_JAKA_SERVO_J_SERVER)
  ament_target_dependencies(jaka_lumi_arm_servo_j_server
    rclcpp
    std_msgs
    geometry_msgs
    sensor_msgs
    moveit_msgs
    action_msgs
    control_msgs
    moveit_ros_planning_interface
  )
endif()

ament_target_dependencies(jaka_lumi_arm_joint_move_server
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  moveit_msgs
  action_msgs
  control_msgs
  moveit_ros_planning_interface
)

ament_target_dependencies(jaka_lumi_eef_safety_bridge
  rclcpp
  std_msgs
  geometry_msgs
)

# For including directories in ROS 2
if(BUILD_JAKA_SERVO_J_SERVER)
  target_include_directories(jaka_lumi_arm_servo_j_server
    PUBLIC
      include
    PRIVATE
      ${ament_INCLUDE_DIRS}
  )
endif()

target_include_directories(jaka_lumi_arm_joint_move_server
  PUBLIC
    include
  PRIVATE
    ${ament_INCLUDE_DIRS}
)

target_include_directories(jaka_lumi_eef_safety_bridge
  PUBLIC
    include
  PRIVATE
    ${ament_INCLUDE_DIRS}
)


# Specify where to find external libraries
set(LIBRARY_DIR ${CMAKE_CURRENT_SOURCE_DIR}/lib)

# Add the directory to the search path
link_directories(${LIBRARY_DIR})

# Find the library and link it properly
target_link_libraries(jaka_lumi_arm_joint_move_server ${LIBRARY_DIR}/libjakaAPI.so)
target_link_libraries(jaka_lumi_eef_safety_bridge ${LIBRARY_DIR}/libjakaAPI.so)
if(BUILD_JAKA_SERVO_J_SERVER)
  target_link_libraries(jaka_lumi_arm_servo_j_server ${LIBRARY_DIR}/libjakaAPI.so)
endif()

# Install executables
install(TARGETS
  jaka_lumi_arm_joint_move_server
  jaka_lumi_eef_safety_bridge
  DESTINATION lib/${PROJECT_NAME}
)
if(BUILD_JAKA_SERVO_J_SERVER)
  install(TARGETS
    jaka_lumi_arm_servo_j_server
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

install(PROGRAMS
  scripts/jaka_lumi_gripper_keyboard.py
  DESTINATION lib/${PROJECT_NAME}
)


# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()



