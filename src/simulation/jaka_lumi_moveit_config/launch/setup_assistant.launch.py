# 中文注释说明：
# 1. 这是 MoveIt Setup Assistant 的轻量包装启动文件。
# 2. 它会把当前 moveit_config 包传给主生成函数，方便重新维护 SRDF 和规划配置。

from moveit_configs_utils import MoveItConfigsBuilder
from jaka_lumi_moveit_config.launches import generate_setup_assistant_launch


def generate_launch_description():
    # 启动描述生成函数：
    # 基于当前机器人配置生成 MoveIt Setup Assistant 的入口。
    moveit_config = MoveItConfigsBuilder("jaka_lumi", package_name="jaka_lumi_moveit_config").to_moveit_configs()
    return generate_setup_assistant_launch(moveit_config)
