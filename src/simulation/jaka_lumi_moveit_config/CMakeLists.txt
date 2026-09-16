# 中文注释说明：
# 1. 这是 MoveIt 配置包的 CMake 入口，主要负责安装 launch、config 等静态资源。
# 2. 本包通常不包含复杂编译逻辑，修改重点一般集中在资源安装范围和依赖声明。

cmake_minimum_required(VERSION 3.22)
project(jaka_lumi_moveit_config)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

ament_package()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
    PATTERN "setup_assistant.launch" EXCLUDE)
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})
