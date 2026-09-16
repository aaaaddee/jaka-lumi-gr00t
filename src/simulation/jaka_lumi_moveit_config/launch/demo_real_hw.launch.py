# 中文注释说明：
# 1. 这是面向真实硬件联调的 MoveIt 启动入口。
# 2. 它只启动真实硬件需要的组件，不拉起 ros2_control_node 或 controller spawner。

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument
from pathlib import Path


def generate_launch_description():
    # 启动描述生成函数：
    # 1. 发布虚拟关节静态 TF。
    # 2. 启动 robot_state_publisher。
    # 3. 启动 move_group。
    # 4. 按需启动 RViz。
    # 该入口假设真实硬件动作服务端已经在外部单独启动。
    launch_dir = Path(__file__).resolve().parent

    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / "static_virtual_joint_tfs.launch.py"))
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / "rsp.launch.py"))
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / "move_group.launch.py"))
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / "moveit_rviz.launch.py")),
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ])
