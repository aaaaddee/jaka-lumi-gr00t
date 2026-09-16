# 中文注释说明：
# 1. 包装启动文件：发布 SRDF 中定义的虚拟关节静态 TF。
# 2. 当机器人基座与世界坐标系需要固定连接时，会通过本入口转调主脚本逻辑。

from moveit_configs_utils import MoveItConfigsBuilder
from jaka_lumi_moveit_config.launches import generate_static_virtual_joint_tfs_launch


def generate_launch_description():
    # 启动描述生成函数：
    # 根据 SRDF 中的虚拟关节配置生成静态 TF 发布节点。
    moveit_config = MoveItConfigsBuilder("jaka_lumi", package_name="jaka_lumi_moveit_config").to_moveit_configs()
    return generate_static_virtual_joint_tfs_launch(moveit_config)

