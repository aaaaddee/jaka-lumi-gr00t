# 中文注释说明：
# 1. 本包用于集中定义 JAKA Lumi 上层业务接口。
# 2. 这些接口不直接面向单一硬件驱动，而是面向“业务网关 / 状态中枢 / Agent / Web”等上层模块。
# 3. 第一版先定义最关键的业务层消息、服务和动作，为后续包逐步接入留出统一边界。

cmake_minimum_required(VERSION 3.8)
project(jaka_lumi_app_interfaces)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

# 生成业务层接口。
# 当前范围：
# - RobotStateSummary: 给状态中枢/业务网关提供统一状态视图
# - SkillExecutionState: 给 action feedback 提供统一步骤状态
# - RunNamedSkill / NavigateToLocation: 给业务入口提供标准动作接口
# - QueryRobotState / CancelCurrentTask: 给外部系统提供统一查询与取消接口
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotStateSummary.msg"
  "msg/SkillExecutionState.msg"
  "action/RunNamedSkill.action"
  "action/NavigateToLocation.action"
  "action/PickPlaceNumberBlock.action"
  "srv/QueryRobotState.srv"
  "srv/CancelCurrentTask.srv"
  DEPENDENCIES builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
