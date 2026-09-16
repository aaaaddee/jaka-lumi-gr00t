# 中文注释说明：
# 1. 本包集中放置任务名、技能名、业务位置名等静态配置。
# 2. 当前阶段先只安装配置文件，不提供运行节点。

cmake_minimum_required(VERSION 3.8)
project(jaka_lumi_mission_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
