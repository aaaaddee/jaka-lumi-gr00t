# 中文注释说明：
# 1. 这是机械臂 servo_j 原始版本动作服务节点的启动入口。
# 2. 启动后会创建 MoveIt 所需的机械臂轨迹执行服务端。

import launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # 启动描述生成函数：
    # 1. 声明机械臂控制器 IP 参数。
    # 2. 启动原始 servo_j 版本节点并把 IP 透传给节点参数。
    return LaunchDescription([
        # Declare 'ip' and 'model' arguments
        DeclareLaunchArgument('ip', default_value='192.168.10.90', description='IP address'),
        
        # Launch the original servo_j version node from the package
        Node(
            package='jaka_lumi_minicobo_arm_server',
            executable='jaka_lumi_arm_servo_j_server',
            name='jaka_lumi_arm_servo_j_server',
            output='screen',
            parameters=[
                {'ip': LaunchConfiguration('ip')},  # Pass 'ip' parameter
            ],
        ),
    ])
