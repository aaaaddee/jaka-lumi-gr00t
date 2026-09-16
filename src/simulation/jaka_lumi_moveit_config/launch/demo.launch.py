# 中文注释说明：
# 1. 包装启动文件：启动默认 demo 入口。
# 2. 支持按参数切换 RViz 仿真、Isaac Sim 等不同模式。

from moveit_configs_utils import MoveItConfigsBuilder
from jaka_lumi_moveit_config.launches import generate_demo_launch


def generate_launch_description():
    # 启动描述生成函数：
    # 读取 jaka_lumi 的 MoveIt 配置，并转调通用 demo launch 生成逻辑。
    moveit_config = MoveItConfigsBuilder("jaka_lumi", package_name="jaka_lumi_moveit_config").to_moveit_configs()
    return generate_demo_launch(moveit_config)

