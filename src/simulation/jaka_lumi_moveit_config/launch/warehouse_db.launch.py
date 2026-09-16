# 中文注释说明：
# 1. 包装启动文件：调用主脚本中的仓库数据库启动函数。
# 2. 主要用于在需要保存规划场景或离线数据库时启用 warehouse_ros_mongo。

from moveit_configs_utils import MoveItConfigsBuilder
from jaka_lumi_moveit_config.launches import generate_warehouse_db_launch


def generate_launch_description():
    # 启动描述生成函数：
    # 构建 MoveIt 配置后，生成 warehouse 数据库节点的启动描述。
    moveit_config = MoveItConfigsBuilder("jaka_lumi", package_name="jaka_lumi_moveit_config").to_moveit_configs()
    return generate_warehouse_db_launch(moveit_config)

