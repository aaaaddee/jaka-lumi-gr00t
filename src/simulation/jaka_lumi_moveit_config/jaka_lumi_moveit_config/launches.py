"""
中文注释说明：
1. 本文件是整个项目的主启动编排入口，负责把 MoveIt、RViz、Gazebo、Isaac Sim、控制器与仓库数据库等组件组合成不同运行模式。
2. 每个 generate_* 函数都返回一段可复用的 LaunchDescription，供 moveit_config 包中的轻量包装 launch 文件直接调用。
3. 阅读本文件时，建议重点关注 LaunchConfiguration 参数、条件启动分支以及 robot_description 的 xacro 映射关系。
"""

import os
import xacro
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    TimerAction, 
    OpaqueFunction, 
    ExecuteProcess, 
    RegisterEventHandler
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from srdfdom.srdf import SRDF

from moveit_configs_utils.launch_utils import (
    add_debuggable_node,
    DeclareBooleanLaunchArg,
)

from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils.moveit_configs_builder import MoveItConfigsBuilder
from launch.event_handlers import OnProcessExit


def generate_rsp_launch(moveit_config):
    """Launch file for robot state publisher (rsp)"""

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument("publish_frequency", default_value="15.0"))

    # 根据 joint_states 持续发布整机 TF 树和 robot_description，
    # 让 RViz、MoveIt 与仿真器共享同一套机器人状态。
    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        respawn=True,
        output="screen",
        parameters=[
            moveit_config.robot_description,
            {
                "publish_frequency": LaunchConfiguration("publish_frequency"),
            },
        ],
    )
    ld.add_action(rsp_node)

    return ld


def generate_moveit_rviz_launch(moveit_config):
    """Launch file for rviz"""
    ld = LaunchDescription()

    ld.add_action(DeclareBooleanLaunchArg("debug", default_value=False))
    ld.add_action(
        DeclareLaunchArgument(
            "rviz_config",
            default_value=str(moveit_config.package_path / "config/moveit.rviz"),
        )
    )

    rviz_parameters = [
        moveit_config.planning_pipelines,
        moveit_config.robot_description_kinematics,
        moveit_config.joint_limits,
    ]

    add_debuggable_node(
        ld,
        package="rviz2",
        executable="rviz2",
        output="log",
        respawn=False,
        arguments=["-d", LaunchConfiguration("rviz_config")],
        parameters=rviz_parameters,
    )

    return ld


def generate_setup_assistant_launch(moveit_config):
    """Launch file for MoveIt Setup Assistant"""
    ld = LaunchDescription()

    ld.add_action(DeclareBooleanLaunchArg("debug", default_value=False))
    add_debuggable_node(
        ld,
        package="moveit_setup_assistant",
        executable="moveit_setup_assistant",
        arguments=[["--config_pkg=", str(moveit_config.package_path)]],
    )

    return ld


def generate_static_virtual_joint_tfs_launch(moveit_config):
    ld = LaunchDescription()

    name_counter = 0

    # 从 SRDF 中解析虚拟关节，为 world/map 到机器人基座之间补发静态 TF。
    for key, xml_contents in moveit_config.robot_description_semantic.items():
        srdf = SRDF.from_xml_string(xml_contents)
        for vj in srdf.virtual_joints:
            ld.add_action(
                Node(
                    package="tf2_ros",
                    executable="static_transform_publisher",
                    name=f"static_transform_publisher{name_counter}",
                    output="log",
                    arguments=[
                        "--frame-id",
                        vj.parent_frame,
                        "--child-frame-id",
                        vj.child_link,
                    ],
                )
            )
            name_counter += 1
    return ld


def generate_spawn_controllers_launch(moveit_config):
    # 按 MoveIt 控制器配置依次拉起轨迹控制器和 joint_state_broadcaster。
    controller_names = moveit_config.trajectory_execution.get(
        "moveit_simple_controller_manager", {}
    ).get("controller_names", [])
    ld = LaunchDescription()
    for controller in controller_names + ["joint_state_broadcaster"]:
        ld.add_action(
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[controller],
                output="screen",
            )
        )
    return ld


def generate_warehouse_db_launch(moveit_config):
    """Launch file for warehouse database"""
    ld = LaunchDescription()
    ld.add_action(
        DeclareLaunchArgument(
            "moveit_warehouse_database_path",
            default_value=str(
                moveit_config.package_path / "default_warehouse_mongo_db"
            ),
        )
    )
    ld.add_action(DeclareBooleanLaunchArg("reset", default_value=False))

    # The default DB port for moveit (not default MongoDB port to avoid potential conflicts)
    ld.add_action(DeclareLaunchArgument("moveit_warehouse_port", default_value="33829"))

    # The default DB host for moveit
    ld.add_action(
        DeclareLaunchArgument("moveit_warehouse_host", default_value="localhost")
    )

    # Load warehouse parameters
    db_parameters = [
        {
            "overwrite": False,
            "database_path": LaunchConfiguration("moveit_warehouse_database_path"),
            "warehouse_port": LaunchConfiguration("moveit_warehouse_port"),
            "warehouse_host": LaunchConfiguration("moveit_warehouse_host"),
            "warehouse_exec": "mongod",
            "warehouse_plugin": "warehouse_ros_mongo::MongoDatabaseConnection",
        },
    ]
    # Run the DB server
    db_node = Node(
        package="warehouse_ros_mongo",
        executable="mongo_wrapper_ros.py",
        # TODO(dlu): Figure out if this needs to be run in a specific directory
        # (ROS 1 version set cwd="ROS_HOME")
        parameters=db_parameters,
    )
    ld.add_action(db_node)

    # If we want to reset the database, run this node
    reset_node = Node(
        package="moveit_ros_warehouse",
        executable="moveit_init_demo_warehouse",
        output="screen",
        condition=IfCondition(LaunchConfiguration("reset")),
    )
    ld.add_action(reset_node)

    return ld


def generate_move_group_launch(moveit_config):
    ld = LaunchDescription()

    ld.add_action(DeclareBooleanLaunchArg("debug", default_value=False))
    ld.add_action(
        DeclareBooleanLaunchArg("allow_trajectory_execution", default_value=True)
    )
    ld.add_action(
        DeclareBooleanLaunchArg("publish_monitored_planning_scene", default_value=True)
    )
    # load non-default MoveGroup capabilities (space separated)
    ld.add_action(
        DeclareLaunchArgument(
            "capabilities",
            default_value=moveit_config.move_group_capabilities["capabilities"],
        )
    )
    # inhibit these default MoveGroup capabilities (space separated)
    ld.add_action(
        DeclareLaunchArgument(
            "disable_capabilities",
            default_value=moveit_config.move_group_capabilities["disable_capabilities"],
        )
    )

    # do not copy dynamics information from /joint_states to internal robot monitoring
    # default to false, because almost nothing in move_group relies on this information
    ld.add_action(DeclareBooleanLaunchArg("monitor_dynamics", default_value=False))

    ld.add_action(
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", description="Use simulation time"
        )
    )

    # 该参数控制规划场景、状态和 TF 是否需要持续广播给外部可视化/调试工具。
    should_publish = LaunchConfiguration("publish_monitored_planning_scene")

    move_group_configuration = {
        "publish_robot_description_semantic": True,
        "allow_trajectory_execution": LaunchConfiguration("allow_trajectory_execution"),
        # Note: Wrapping the following values is necessary so that the parameter value can be the empty string
        "capabilities": ParameterValue(
            LaunchConfiguration("capabilities"), value_type=str
        ),
        "disable_capabilities": ParameterValue(
            LaunchConfiguration("disable_capabilities"), value_type=str
        ),
        # Publish the planning scene of the physical robot so that rviz plugin can know actual robot
        "publish_planning_scene": should_publish,
        "publish_geometry_updates": should_publish,
        "publish_state_updates": should_publish,
        "publish_transforms_updates": should_publish,
        "monitor_dynamics": False,
    }

    # move_group 同时读取静态配置和这里追加的运行时开关。
    move_group_params = [
        moveit_config.to_dict(),
        move_group_configuration,
        {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)},
    ]

    add_debuggable_node(
        ld,
        package="moveit_ros_move_group",
        executable="move_group",
        commands_file=str(moveit_config.package_path / "launch" / "gdb_settings.gdb"),
        output="screen",
        parameters=move_group_params,
        extra_debug_args=["--debug"],
        # Set the display variable, in case OpenGL code is used internally
        additional_env={"DISPLAY": os.environ.get("DISPLAY", "")},
    )
    return ld



def generate_demo_launch(moveit_config, launch_package_path=None):
    """
    Launches a self contained demo

    launch_package_path is optional to use different launch and config packages

    Includes
     * static_virtual_joint_tfs
     * robot_state_publisher
     * move_group
     * moveit_rviz
     * warehouse_db (optional)
     * ros2_control_node + controller spawners (for RViz simulation)
    """
    # 未显式传入 launch 包路径时，默认回落到当前 moveit_config 包。
    if launch_package_path == None:
        launch_package_path = moveit_config.package_path

    ld = LaunchDescription()

    ld.add_action(
       DeclareBooleanLaunchArg(
           "use_rviz_sim",
           default_value=False,
           description="Set to True to use Rviz simulation mode",
       )
    )
    ld.add_action(
       LogInfo(
           condition=IfCondition(LaunchConfiguration("use_rviz_sim")),
           msg="Rviz simulation mode is enabled"
       )
    )
    ld.add_action(
       LogInfo(
           condition=UnlessCondition(LaunchConfiguration("use_rviz_sim")),
           msg="Rviz simulation mode is disabled"
       )
    )
    ld.add_action(
       DeclareBooleanLaunchArg(
           "use_isaac_sim",
           default_value=False,
           description="Set to True to use Isaac simulation",
       )
    )
    ld.add_action(
       LogInfo(
           condition=IfCondition(LaunchConfiguration("use_isaac_sim")),
           msg="Isaac simulation is enabled"
       )
    )
    ld.add_action(
       LogInfo(
           condition=UnlessCondition(LaunchConfiguration("use_isaac_sim")),
           msg="Isaac simulation is disabled"
       )
    )
    ld.add_action(
        DeclareBooleanLaunchArg(
            "db",
            default_value=False,
            description="By default, we do not start a database (it can be large)",
        )
    )
    ld.add_action(
        DeclareBooleanLaunchArg(
            "debug",
            default_value=False,
            description="By default, we are not in debug mode",
        )
    )
    ld.add_action(DeclareBooleanLaunchArg("use_rviz", default_value=True))

    # 根据不同仿真模式重新生成 robot_description，
    # 这样 xacro 能注入 RViz/Isaac Sim 对应的控制与仿真差异配置。
    moveit_config = (
        MoveItConfigsBuilder(
            robot_name=os.path.basename(str(moveit_config.package_path)).replace("_moveit_config", ""),
            package_name=os.path.basename(str(moveit_config.package_path))
        )
        .robot_description(
            mappings={
                "use_rviz_sim": LaunchConfiguration("use_rviz_sim"), # Ensure RViz simulation is mode enabled
                "use_isaac_sim": LaunchConfiguration("use_isaac_sim"),
            }
        )
        .to_moveit_configs()
    )

    # If there are virtual joints, broadcast static tf by including virtual_joints launch
    virtual_joints_launch = (
        launch_package_path / "launch/static_virtual_joint_tfs.launch.py"
    )

    if virtual_joints_launch.exists():
        ld.add_action(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(virtual_joints_launch)),
            )
        )

    # Given the published joint states, publish tf for the robot links
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/rsp.launch.py")
            ),
        )
    )

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/move_group.launch.py")
            ),
        )
    )

    # Run Rviz and load the default config to see the state of the move_group node
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/moveit_rviz.launch.py")
            ),
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        )
    )

    # If database loading was enabled, start mongodb as well
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/warehouse_db.launch.py")
            ),
            condition=IfCondition(LaunchConfiguration("db")),
        )
    )

    # -- Launch ros2_control node in RViz‑sim mode --
    ld.add_action(
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[
                moveit_config.robot_description,
                str(moveit_config.package_path / "config/ros2_controllers.yaml"),
            ],
            condition=IfCondition(LaunchConfiguration("use_rviz_sim")),        
        )
    )
    # -- Launch ros2_control node in Isaac‑sim mode --
    ld.add_action(
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[
                moveit_config.robot_description,
                str(moveit_config.package_path / "config/ros2_controllers.yaml"),
            ],
            condition=IfCondition(LaunchConfiguration("use_isaac_sim")),        
        )
    )

    # -- Spawn controllers in RViz‑sim --
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/spawn_controllers.launch.py")
            ),
            condition=IfCondition(LaunchConfiguration("use_rviz_sim")),  # Disable controller manager for real robots
        )
    )
    # -- Spawn controllers in Isaac‑sim --
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/spawn_controllers.launch.py")
            ),
            condition=IfCondition(LaunchConfiguration("use_isaac_sim")),  # Disable controller manager for real robots
        )
    )

    return ld

def generate_gazebo_launch(moveit_config, launch_package_path=None):
    """
    Mimics the ROS1 gazebo.launch:
      - Launches an empty world from gazebo_ros (using empty_world.launch.py)
      - Reads the robot URDF from file and sets it as the 'robot_description' parameter.
      - Spawns the robot in Gazebo using the spawn_entity node.
      - Includes the controllers launch file.
    """
    # Gazebo 组合启动也允许外部传入包装包路径，否则默认使用当前 moveit_config 包。
    if launch_package_path is None:
        launch_package_path = moveit_config.package_path

    ld = LaunchDescription()

    ld.add_action(
        DeclareLaunchArgument(
            "entity", default_value=os.path.basename(str(moveit_config.package_path)).replace("_moveit_config", ""), 
            description="Robot entity name (derived from package name)"
        )
    )
    ld.add_action(
        DeclareBooleanLaunchArg(
            "use_gazebo",
            default_value=True,
            description="Use Gazebo simulation mode",
        )
    )

    # Gazebo 模式下重新生成 robot_description，使 xacro 走 Gazebo 对应分支。
    moveit_config = (
        MoveItConfigsBuilder(
            robot_name=os.path.basename(str(moveit_config.package_path)).replace("_moveit_config", ""),
            package_name=os.path.basename(str(moveit_config.package_path))
        )
        .robot_description(
            mappings={
                "use_gazebo": LaunchConfiguration("use_gazebo"),  # Ensure Gazebo simulation is enabled
            }
        )
        .to_moveit_configs()
    )

    # If there are virtual joints, broadcast static tf by including virtual_joints launch
    virtual_joints_launch = (
        launch_package_path / "launch/static_virtual_joint_tfs.launch.py"
    )

    if virtual_joints_launch.exists():
        ld.add_action(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(virtual_joints_launch)),
            )
        )

    # 1) Given the published joint states, publish tf for the robot links
    rsp_launch = generate_rsp_launch(moveit_config)
    ld.add_action(rsp_launch)

    # # 2) Launch Gazebo Classic (from gazebo_ros)
    # gazebo_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py")
    #     ),
    #     launch_arguments={
    #         "gazebo_world": "worlds/empty.world",
    #         "gazebo_ros_init": "true",
    #         "gazebo_ros_factory": "true",
    #     }.items()
    # )
    # ld.add_action(gazebo_launch)

    # 2) Launch Ignition Gazebo (from ros_gz_sim)
    # 当前实现使用 ros_gz_sim 拉起新版 Gazebo，而不是旧的 gazebo_ros 入口。
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": "empty.sdf -r",
        }.items(),
    )
    ld.add_action(gazebo_launch)


    # # 3) Spawn the robot into Gazebo Classic
    # spawn_robot = TimerAction(
    #     period=5.0,  # Wait for Gazebo to fully load
    #     actions=[
    #         Node(
    #             package="gazebo_ros",
    #             executable="spawn_entity.py",
    #             name="urdf_spawner",
    #             arguments=[
    #                 "-entity", LaunchConfiguration("entity"),
    #                 "-topic", "/robot_description",
    #                 "-x", "0", "-y", "0", "-z", "0.06" 
    #             ],
    #             output="screen"
    #         ),
    #     ],
    # )
    # ld.add_action(spawn_robot)

    # 3) Spawn the robot in Ignition Gazebo using ros_gz_sim's create.py
    # 延迟生成机器人实体，避免 robot_state_publisher 尚未完成导致注入失败。
    spawn_robot = TimerAction(
        period=5.0,  # Wait for robot_state_publisher to load the URDF
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_robot",
                output="screen",
                arguments=[
                    "-topic", "/robot_description",
                    "-z", "0.06",  # Slightly lift robot above ground to avoid collision issues
                ],
            ),
        ],
    )
    ld.add_action(spawn_robot)

    # Run MoveIt! move_group
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/move_group.launch.py")
            ),
            launch_arguments={"allow_trajectory_execution": "true"}.items(),
        )
    )

    # Start the controller manager
    ld.add_action(
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[
                moveit_config.robot_description,
                str(moveit_config.package_path / "config/ros2_controllers.yaml"),
            ],
            condition=IfCondition(LaunchConfiguration("use_gazebo")),
        )
    )

    # Start controllers
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/spawn_controllers.launch.py")
            ),
            condition=IfCondition(LaunchConfiguration("use_gazebo")),  # Disable controller manager for real robots
        )
    )

    return ld

def generate_demo_gazebo_launch(moveit_config, launch_package_path=None):
    """
    Launches a self-contained demo in Ignition Gazebo:
      1) Starts Gazebo and spawns the robot
      2) Starts robot_state_publisher
      3) Launches MoveIt! move_group
      4) Launches RViz
      5) Starts controllers
    """

    if launch_package_path is None:
        launch_package_path = moveit_config.package_path

    ld = LaunchDescription()

    # Declare arguments
    ld.add_action(
        DeclareLaunchArgument(
            "entity", default_value=os.path.basename(str(moveit_config.package_path).replace("_moveit_config", "")), 
            description="Robot entity name (derived from package name)"
        )
    )
    ld.add_action(
        DeclareBooleanLaunchArg(
            "use_gazebo",
            default_value=True, 
            description="Use Gazebo simulation mode",
        )
    )
    ld.add_action(
        DeclareBooleanLaunchArg(
            "db",
            default_value=False,
            description="By default, we do not start a database (it can be large)",
        )
    )
    ld.add_action(
        DeclareBooleanLaunchArg(
            "debug",
            default_value=False,
            description="By default, we are not in debug mode",
        )
    )
    ld.add_action(DeclareBooleanLaunchArg("use_rviz", default_value=True))

    # Gazebo 完整演示入口同时联动 Gazebo、MoveIt 和 RViz，因此也需要重新生成描述配置。
    moveit_config = (
        MoveItConfigsBuilder(
            robot_name=os.path.basename(str(moveit_config.package_path)).replace("_moveit_config", ""),
            package_name=os.path.basename(str(moveit_config.package_path))
        )
        .robot_description(
            mappings={
                "use_gazebo": LaunchConfiguration("use_gazebo"),  # Ensure Gazebo simulation is enabled
            }
        )
        .to_moveit_configs()
    )

    # If there are virtual joints, broadcast static tf by including virtual_joints launch
    virtual_joints_launch = (
        launch_package_path / "launch/static_virtual_joint_tfs.launch.py"
    )

    if virtual_joints_launch.exists():
        ld.add_action(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(virtual_joints_launch)),
            )
        )

    # 1) Given the published joint states, publish tf for the robot links
    rsp_launch = generate_rsp_launch(moveit_config)
    ld.add_action(rsp_launch)

    # # 2) Launch Gazebo Classic (from gazebo_ros)
    # gazebo_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py")
    #     ),
    #     launch_arguments={
    #         "gazebo_world": "worlds/empty.world",
    #         "gazebo_ros_init": "true",
    #         "gazebo_ros_factory": "true",
    #     }.items()
    # )
    # ld.add_action(gazebo_launch)

    # 2) Launch Ignition Gazebo (from ros_gz_sim)
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": "empty.sdf -r",
        }.items() 
    )
    ld.add_action(gazebo_launch)

    # # 3) Spawn the robot into Gazebo Classic
    # spawn_robot = TimerAction(
    #     period=5.0,  # Wait for Gazebo to start
    #     actions=[
    #         Node(
    #             package="gazebo_ros",
    #             executable="spawn_entity.py",
    #             arguments=[
    #                 "-entity", LaunchConfiguration("entity"),
    #                 "-topic", "/robot_description",
    #                 "-x", "0", "-y", "0", "-z", "0.06"
    #             ],
    #             output="screen"
    #         ),
    #     ],
    # )
    # ld.add_action(spawn_robot)

    # 3) Spawn the robot in Ignition Gazebo using ros_gz_sim's create.py
    spawn_robot = TimerAction(
        period=5.0,  # Wait for robot_state_publisher to load the URDF
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_robot",
                output="screen",
                arguments=[
                    "-topic", "/robot_description",
                    "-z", "0.06",  # Slightly lift robot above ground to avoid collision issues
                ],
            ),
        ],
    )
    ld.add_action(spawn_robot)

    # Run MoveIt! move_group
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/move_group.launch.py")
            ),
            launch_arguments={"allow_trajectory_execution": "true"}.items(),
        )
    )

    # Run Rviz if enabled
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/moveit_rviz.launch.py")
            ),
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        )
    )

    # If database loading was enabled, start mongodb as well
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/warehouse_db.launch.py")
            ),
            condition=IfCondition(LaunchConfiguration("db")),
        )
    )

    # Start the controller manager
    ld.add_action(
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[
                moveit_config.robot_description,
                str(moveit_config.package_path / "config/ros2_controllers.yaml"),
            ],
            condition=IfCondition(LaunchConfiguration("use_gazebo")),
        )
    )

    # Start controllers
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(launch_package_path / "launch/spawn_controllers.launch.py")
            ),
            condition=IfCondition(LaunchConfiguration("use_gazebo")),  # Disable controller manager for real robots
        )
    )

    return ld


