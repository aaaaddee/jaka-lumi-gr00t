# 中文注释说明：
# 1. 这是 JAKA Lumi AGV 底盘节点的最小启动入口。
# 2. 默认连接真实底盘；离线联调需显式传入 use_mock_backend:=true。

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_mock_backend", default_value="false"),
        DeclareLaunchArgument("tcp_host", default_value="192.168.10.10"),
        DeclareLaunchArgument("tcp_port", default_value="31001"),
        DeclareLaunchArgument("tcp_connect_timeout_ms", default_value="1000"),
        DeclareLaunchArgument("tcp_read_timeout_ms", default_value="1000"),
        DeclareLaunchArgument("publish_rate_hz", default_value="50.0"),
        DeclareLaunchArgument("wheel_radius", default_value="0.1"),
        DeclareLaunchArgument("wheel_track", default_value="0.3586"),
        DeclareLaunchArgument("max_linear_velocity", default_value="0.8"),
        DeclareLaunchArgument("max_angular_velocity", default_value="1.5"),
        Node(
            package="jaka_lumi_agv_server",
            executable="jaka_lumi_agv_server_node",
            name="jaka_lumi_agv_server",
            output="screen",
            parameters=[{
                "use_mock_backend": LaunchConfiguration("use_mock_backend"),
                "tcp_host": LaunchConfiguration("tcp_host"),
                "tcp_port": LaunchConfiguration("tcp_port"),
                "tcp_connect_timeout_ms": LaunchConfiguration("tcp_connect_timeout_ms"),
                "tcp_read_timeout_ms": LaunchConfiguration("tcp_read_timeout_ms"),
                "publish_rate_hz": LaunchConfiguration("publish_rate_hz"),
                "wheel_radius": LaunchConfiguration("wheel_radius"),
                "wheel_track": LaunchConfiguration("wheel_track"),
                "max_linear_velocity": LaunchConfiguration("max_linear_velocity"),
                "max_angular_velocity": LaunchConfiguration("max_angular_velocity"),
            }],
        ),
    ])
