# JAKA Lumi ROS2 Packages

本目录按系统层级划分 ROS2 包。包名保持不变，`colcon` 会递归发现这些包。

## interfaces

公共消息、服务、动作接口。

- `jaka_lumi_app_interfaces`
- `jaka_lumi_perception_interfaces`

## core

业务编排、任务/技能配置等核心逻辑。

- `jaka_lumi_business_gateway`
- `jaka_lumi_task_orchestrator`
- `jaka_lumi_mission_config`

## services

面向业务能力的服务层，通常承接感知、语音、Agent 或具体技能。

- `jaka_lumi_agent_service`
- `jaka_lumi_speech_service`
- `jaka_lumi_perception_server`
- `jaka_lumi_pick_place_service`

## hardware

直接连接或适配真实硬件的执行层。

- `jaka_lumi_agv_server`
- `jaka_lumi_body_node`
- `jaka_lumi_body_server`
- `jaka_lumi_camera_service`
- `jaka_lumi_minicobo_arm_server`

### 相机接入调试

先启动 Orbbec 驱动，再启动相机状态节点：

```bash
ros2 launch orbbec_camera gemini2L.launch.py enable_colored_point_cloud:=true color_width:=1280 color_height:=800
ros2 launch jaka_lumi_camera_service jaka_lumi_camera_service.launch.py
```

检查相机状态：

```bash
ros2 topic echo /jaka_lumi/camera/status
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw
```

## simulation

机器人描述、MoveIt 和可视化相关包。

- `jaka_lumi_description`
- `jaka_lumi_moveit_config`
