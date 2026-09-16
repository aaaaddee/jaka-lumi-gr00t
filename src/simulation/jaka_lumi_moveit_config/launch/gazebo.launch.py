# 中文注释说明：
# 1. 包装启动文件：启动 Gazebo 相关演示流程。
# 2. 内部会转调主脚本中面向 Gazebo 的组合启动逻辑。

from moveit_configs_utils import MoveItConfigsBuilder
from jaka_lumi_moveit_config.launches import generate_gazebo_launch


def generate_launch_description():
    # 启动描述生成函数：
    # 使用 MoveItConfigsBuilder 生成配置对象，再包装为 Gazebo 模式的 LaunchDescription。
    moveit_config = MoveItConfigsBuilder("jaka_lumi", package_name="jaka_lumi_moveit_config").to_moveit_configs()
    return generate_gazebo_launch(moveit_config)
