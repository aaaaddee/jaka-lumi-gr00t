# 中文注释说明：
# 1. 这是 Lumi 本体服务节点的独立启动入口。
# 2. 适合在不使用标准轨迹动作接口时，直接暴露 ROS 服务控制能力。

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 启动描述生成函数：
    # 返回仅包含一个 lumi_body_node 节点的 LaunchDescription，
    # 适合作为直接控制底盘外轴的最小启动入口。
    return LaunchDescription([
        Node(
            package='jaka_lumi_body_node',
            executable='lumi_body_node',
            name='lumi_body_node',
            output='screen'
        )
    ])
