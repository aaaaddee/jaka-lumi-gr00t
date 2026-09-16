# 中文注释说明：
# 1. 这是 RViz 启动入口的轻量包装文件。
# 2. 默认会读取 moveit_config 包中的 moveit.rviz 作为界面布局配置。

from moveit_configs_utils import MoveItConfigsBuilder
from jaka_lumi_moveit_config.launches import generate_moveit_rviz_launch


def generate_launch_description():
    # 启动描述生成函数：
    # 构建 MoveIt 配置对象，并生成带预设 RViz 布局的可视化启动描述。
    moveit_config = MoveItConfigsBuilder("jaka_lumi", package_name="jaka_lumi_moveit_config").to_moveit_configs()
    return generate_moveit_rviz_launch(moveit_config)
