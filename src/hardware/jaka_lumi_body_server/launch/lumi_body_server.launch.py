# 中文注释说明：
# 1. 这是 Lumi 外轴动作服务节点的独立启动入口。
# 2. 启动后会创建 /jaka_lumi_body_controller/follow_joint_trajectory 对应的服务端节点。

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 启动描述生成函数：
    # 创建 Lumi 底盘外轴动作服务节点，让 MoveIt 可以通过标准轨迹动作接口控制本体。
    return LaunchDescription([
        Node(
            package='jaka_lumi_body_server',
            executable='lumi_body_server',
            name='lumi_body_server',
            output='screen'
        )
    ])
