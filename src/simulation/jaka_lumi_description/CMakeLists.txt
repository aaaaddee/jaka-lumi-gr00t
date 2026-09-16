# 中文注释说明：
# 1. 这是机器人描述包的构建入口，主要安装 URDF、mesh、launch 与 RViz 配置。
# 2. 本文件通常只有资源安装逻辑，适合作为描述包发布边界的总入口。

cmake_minimum_required(VERSION 3.8)

project(jaka_lumi_description)

find_package(ament_cmake REQUIRED)

install(
	DIRECTORY config launch meshes urdf 
	DESTINATION share/${PROJECT_NAME}
)

ament_package()
