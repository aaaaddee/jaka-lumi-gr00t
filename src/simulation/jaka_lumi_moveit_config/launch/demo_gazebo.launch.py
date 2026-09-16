# 中文注释说明：
# 1. 包装启动文件：启动 Gazebo + MoveIt + RViz 的完整演示链路。
# 2. 适合作为仿真联调入口。

from moveit_configs_utils import MoveItConfigsBuilder
from jaka_lumi_moveit_config.launches import generate_demo_gazebo_launch


def generate_launch_description():
    # 启动描述生成函数：
    # 读取 MoveIt 配置并交给 Gazebo 演示模板，生成 Gazebo 联调所需节点集合。
    moveit_config = MoveItConfigsBuilder("jaka_lumi", package_name="jaka_lumi_moveit_config").to_moveit_configs()
    return generate_demo_gazebo_launch(moveit_config)
