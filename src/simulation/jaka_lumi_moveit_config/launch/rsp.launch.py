# 中文注释说明：
# 1. 这是 robot_state_publisher 的轻量包装启动文件。
# 2. 它负责把当前 MoveIt 配置中的 robot_description 交给主启动逻辑处理。

from moveit_configs_utils import MoveItConfigsBuilder
from jaka_lumi_moveit_config.launches import generate_rsp_launch


def generate_launch_description():
    # 启动描述生成函数：
    # 利用统一配置生成 robot_state_publisher 对应的启动描述。
    moveit_config = MoveItConfigsBuilder("jaka_lumi", package_name="jaka_lumi_moveit_config").to_moveit_configs()
    return generate_rsp_launch(moveit_config)
