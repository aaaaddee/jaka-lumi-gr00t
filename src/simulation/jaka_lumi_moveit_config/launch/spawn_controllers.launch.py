# 中文注释说明：
# 1. 包装启动文件：启动 ros2_control 控制器实例。
# 2. 通常与 demo、Gazebo、Isaac Sim 等模式联动使用。

from moveit_configs_utils import MoveItConfigsBuilder
from jaka_lumi_moveit_config.launches import generate_spawn_controllers_launch


def generate_launch_description():
    # 启动描述生成函数：
    # 生成 ros2_control 控制器加载/启动所需的 LaunchDescription。
    moveit_config = MoveItConfigsBuilder("jaka_lumi", package_name="jaka_lumi_moveit_config").to_moveit_configs()
    return generate_spawn_controllers_launch(moveit_config)

