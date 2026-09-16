# 中文注释说明：
# 1. 这是 move_group 的轻量包装启动文件。
# 2. 实际的参数拼装和条件逻辑在根目录的 launches.py 中完成。

from moveit_configs_utils import MoveItConfigsBuilder
from jaka_lumi_moveit_config.launches import generate_move_group_launch


def generate_launch_description():
    # 启动描述生成函数：
    # 构建当前机器人 MoveIt 配置，并生成 move_group 服务端启动描述。
    moveit_config = MoveItConfigsBuilder("jaka_lumi", package_name="jaka_lumi_moveit_config").to_moveit_configs()
    return generate_move_group_launch(moveit_config)
