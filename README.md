# JAKA Lumi ROS 2 · 任务编排与 VLA 二次开发 Demo

基于 JAKA Lumi 官方 ROS 工程扩展的个人二次开发项目，围绕 **任务编排、AGV 底盘适配、机械臂控制扩展和 VLA 数据采集 / 策略接入**，将机器人基础控制接口组织成可供上层应用调用的开发工作空间。

核心工作包括：用命名任务串联底盘、本体和机械臂动作；通过业务网关统一调用入口；补充相机与末端控制接口；实现从轨迹录制、数据检查转换到 GR00T 策略接入的实验工具。

这是一个持续整理中的开发 Demo。硬件接口、仿真入口、实验脚本与预留接口的完成程度不同，下表按当前源码说明；不代表所有功能都已在同一环境完成整机验证。

## 导航

- [二次开发重点](#二次开发重点)
- [功能与当前状态](#功能与当前状态)
- [目录结构](#目录结构)
- [环境与依赖](#环境与依赖)
- [快速开始：无需连接机器人](#快速开始无需连接机器人)
- [运行入口](#运行入口)
- [架构与接口](#架构与接口)
- [配置与已知限制](#配置与已知限制)
- [详细文档](#详细文档)
- [来源与许可](#来源与许可)

## 二次开发重点

| 方向 | 本项目新增 / 扩展的内容 | 代码入口 |
| --- | --- | --- |
| **任务编排与业务接口** | JSON 命名任务，顺序调用 AGV / 本体 / 机械臂 / MoveIt，提供步骤反馈与 dry-run；业务网关统一路由技能和导航请求 | [core](src/core)、[app_interfaces](src/interfaces/jaka_lumi_app_interfaces) |
| **AGV 底盘 ROS 适配** | 封装 TCP 通信、marker 导航、状态反馈、停止与取消；提供 mock 后端，支持脱离真机验证调用链路 | [agv_server](src/hardware/jaka_lumi_agv_server) |
| **机械臂控制扩展** | 在官方 SDK 与动作服务基础上扩展 `joint_move` 后端、末端增量控制与工作空间限制，补充末端安全桥和夹爪键盘控制 | [minicobo_arm_server](src/hardware/jaka_lumi_minicobo_arm_server) |
| **VLA 数据与策略接入** | 增加轨迹录制 / 重放、RGB-D 与机器人状态采集、数据检查与转换、GR00T ZMQ 适配和策略客户端 | [isaacsim/scripts](src/simulation/jaka_lumi_isaacsim/scripts) |
| **相机与场景化交互** | 增加相机状态服务、V4L2 输入、中文抓放指令规则解析和数字积木抓放 action；保留感知与语音扩展接口 | [camera_service](src/hardware/jaka_lumi_camera_service)、[services](src/services) |
| **工程集成** | 按职责组织 ROS 包，分离真机与仿真启动入口，将定制 MoveIt 启动逻辑纳入项目模块，补充运行与维护文档 | [moveit_config](src/simulation/jaka_lumi_moveit_config)、[运行指南](docs/GETTING_STARTED.md) |

### 与官方工程的关系

本项目沿用官方的机器人模型、基础本体控制、机械臂 SDK 接口、MoveIt 配置及 Isaac Sim 基础桥接，并在其上增加业务层和实验工具。Orbbec 相机驱动作为第三方依赖保留。

以官方仓库 [`2b3f730`](https://github.com/JAKARobotics/JAKA_Lumi/tree/2b3f730315e1160e8a9cae6dded05aa761e548fa/jaka_lumi_ros) 为对照，2026-09-16 整理时：

- 项目 ROS 包由官方的 **6 个扩展为 17 个**，新增 **11 个包**，不含 Orbbec 第三方包。
- 新增代码文件约 **8,250 行**，涵盖业务编排、AGV、接口、相机、场景服务及 VLA 工具；官方已有文件上的修改另计。
- 行数包含注释、空行、launch 和 ROS 接口定义，不含文档、配置、构建产物、SDK、模型资源及已识别的官方衍生文件。这是相对官方基线的新增规模，不作为逐行原创归属证明。

已有本体、机械臂及 MoveIt 文件按“基于官方实现的扩展”说明。各模块的完成程度与验证边界见下表。

## 功能与当前状态

| 模块 | 当前源码提供的能力 | 状态 / 边界 |
| --- | --- | --- |
| AGV 底盘 | TCP 通信、marker 导航、状态反馈、停止与取消；支持 mock | 已有实现；launch 默认连接真实底盘 |
| Lumi 本体 | HTTP 服务控制、`FollowJointTrajectory` 动作控制 | 已有实现；动作服务取轨迹末点执行 |
| MiniCobo 机械臂 | JAKA SDK、关节状态、轨迹动作、末端与夹爪控制入口 | 默认构建 `joint_move`；`servo_j` 为可选实验实现 |
| MoveIt / RViz | 模型、规划组、控制器配置、仿真与真机入口 | 定制 launch 已收进本项目模块 |
| 任务编排 / 业务网关 | JSON 命名任务、业务动作路由、状态查询与取消 | 已有实现；任务支持 `dry_run` |
| 相机 | Orbbec 驱动、V4L2 彩色相机节点、相机状态服务 | 需按设备配置驱动与话题 |
| Agent / 数字积木抓放 | 中文规则解析、抓放 action、mock / 外部后端适配 | 场景化 Demo；Agent 当前不是 LLM 推理服务 |
| 感知 / 语音 | 消息边界、占位发布与文本转发 | 骨架实现，尚非完整检测或语音识别系统 |
| Isaac Sim / VLA | 场景、遥操作、轨迹录制、数据检查/转换、GR00T 客户端 | 实验流程；仿真器、模型和训练环境单独准备 |

旧笔记中的 `state_hub`、`rl_policy`、`zmq_gateway` 独立包目前不在 `src/` 中；GR00T 的 ZMQ 适配脚本位于 `jaka_lumi_isaacsim`。

## 目录结构

```text
jaka_lumi_ros/
├── src/
│   ├── core/                       # 业务网关、任务编排、任务/位置配置
│   ├── hardware/                   # AGV、本体、机械臂、相机
│   ├── interfaces/                 # 业务与感知 msg / srv / action
│   ├── services/                   # Agent、抓放、感知、语音服务
│   ├── simulation/                 # description、MoveIt、Isaac Sim / VLA
│   └── OrbbecSDK_ROS2/              # 随仓库保留的第三方相机驱动
├── docs/                           # 运行、维护与实验说明
├── README.md
├── ROS2_GRAPH.md                    # 历史接口图与设计笔记
├── ROS2_STUDY_GUIDE.md              # ROS 2 学习笔记
├── VLA_DATA.md                      # 历史实机采集记录
└── .gitignore
```

`build/`、`install/`、`log/` 是本地构建产物；`demo_data/`、`jaka_data/` 和根目录 `lib/` 是本地数据或外部运行环境，不作为源码发布。硬件包内部的 `lib/` 则是 SDK 依赖，不在全局忽略范围内。

## 环境与依赖

项目现有配置以 **ROS 2 Humble / Python 3.10** 为基线，建议在对应的 Ubuntu 22.04 环境复现。源码包含平台相关 SDK，换用 x86_64 / ARM64 时需要检查二进制架构。

| 使用场景 | 额外依赖 |
| --- | --- |
| 通用 ROS 节点 | ROS 2 Humble、colcon、rosdep、C++ 编译工具链 |
| 规划与可视化 | MoveIt 2、ros2_control、ros2_controllers、RViz、xacro |
| 本体 HTTP 控制 | libcurl 开发库 |
| MiniCobo 真机 | 与系统架构匹配的 JAKA SDK：`src/hardware/jaka_lumi_minicobo_arm_server/lib/libjakaAPI.so` |
| Orbbec 相机 | 仓库内相机驱动及其系统依赖，见[驱动说明](src/OrbbecSDK_ROS2/README_CN.MD) |
| Isaac Sim 联动 | 独立安装 Isaac Sim、`topic_based_ros2_control`、对应 USD 资源 |
| VLA / GR00T | 按所用脚本安装 NumPy、OpenCV、PyArrow、pandas、msgpack、PyZMQ；模型与推理服务另行准备 |

包级依赖以各 `package.xml` / `CMakeLists.txt` 为准。当前部分历史声明仍不完整，完整工作空间构建可能需要额外配置；初次上手建议先构建下面的最小组合。

## 快速开始：无需连接机器人

以下命令从**仓库根目录**执行。先将自己的仓库克隆到本地，再进入该目录；这里不预设你的 GitHub 用户名或仓库地址。

### 1. 安装最小依赖并构建

先安装 ROS 2 Humble 和 `python3-colcon-common-extensions`、`python3-rosdep`。如果尚未初始化 rosdep，执行一次 `sudo rosdep init`，然后：

```bash
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths \
  src/hardware/jaka_lumi_agv_server \
  src/core/jaka_lumi_task_orchestrator \
  --ignore-src --rosdistro humble -r -y

colcon build --symlink-install \
  --packages-up-to jaka_lumi_agv_server jaka_lumi_task_orchestrator
source install/setup.bash
```

从其他机器拷贝过工作空间时，不要复用旧 `build/` / `install/`，其中可能包含原机器的绝对路径和二进制文件。

### 2. 运行 AGV mock

终端 A：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch jaka_lumi_agv_server jaka_lumi_agv_server.launch.py \
  use_mock_backend:=true
```

终端 B，同样加载上面的两个环境文件后：

```bash
ros2 action send_goal /jaka_lumi_agv/move_to_marker \
  jaka_lumi_agv_server/action/MoveToMarker \
  "{marker_name: 'demo_station'}" --feedback
ros2 topic echo /jaka_lumi_agv/state --once
```

该模式用于检查 ROS 动作与状态链路，不连接真实底盘。真实 marker 名称由底盘地图决定。

### 3. 任务编排 dry-run

终端 A 另开一个窗口启动编排器：

```bash
ros2 launch jaka_lumi_task_orchestrator jaka_lumi_task_orchestrator.launch.py
```

终端 B：

```bash
ros2 action send_goal /jaka_lumi_task_orchestrator/run_task \
  jaka_lumi_task_orchestrator/action/RunTask \
  "{task_name: 'station_demo', dry_run: true}" --feedback
```

每个新终端都需要加载 ROS 和工作空间环境。`dry_run` 会遍历任务步骤并返回反馈，跳过实际执行，不能用于证明真实动作可达或轨迹安全。

## 运行入口

| 场景 | 入口 | 说明 |
| --- | --- | --- |
| RViz 模拟执行 | `ros2 launch jaka_lumi_moveit_config demo.launch.py use_rviz_sim:=true use_isaac_sim:=false` | 先构建模型和 MoveIt 包 |
| 真机规划界面 | `ros2 launch jaka_lumi_moveit_config demo_real_hw.launch.py` | 只启动规划/显示；硬件动作服务需另启 |
| 本体轨迹服务 | `ros2 launch jaka_lumi_body_server lumi_body_server.launch.py` | HTTP 地址当前写在 C++ 中 |
| 本体直接服务 | `ros2 launch jaka_lumi_body_node lumi_body_node.launch.py` | 与本体轨迹服务二选一 |
| 机械臂轨迹服务 | `ros2 launch jaka_lumi_minicobo_arm_server jaka_lumi_arm_joint_move_server.launch.py ip:=192.168.10.90` | 真机入口，可能上电/使能；IP 改为现场值 |
| 业务网关 | `ros2 launch jaka_lumi_business_gateway jaka_lumi_business_gateway.launch.py` | 依赖相应执行端 |
| Isaac Sim | `ros2 launch jaka_lumi_isaacsim run_lumi_isaacsim.launch.py` | 需要独立仿真环境 |
| 真机数据采集 | `ros2 launch jaka_lumi_isaacsim run_real_vla_collection.launch.py` | 先核对相机话题、动作来源和输出目录 |

详细构建步骤、硬件参数和排错见[运行指南](docs/GETTING_STARTED.md)。真机入口会与机器人通信，首次运行前确认控制器地址、现场工作空间和急停可用。`eef_enable_motion:=false` 只限制末端增量通道，**不等于禁用轨迹 action**。

## 架构与接口

```mermaid
flowchart TD
    UI[CLI / 上层应用] --> Gateway[业务网关]
    Gateway --> Tasks[任务编排]
    Gateway --> AGV[AGV TCP / mock]
    Tasks --> AGV
    Tasks --> MoveIt[MoveIt 规划]
    Tasks --> Body[本体 HTTP 动作服务]
    Tasks --> Arm[MiniCobo SDK 动作服务]
    MoveIt --> Body
    MoveIt --> Arm
    MoveIt --> Sim[ros2_control / 仿真]
    Body --> State[关节状态 / TF / RViz]
    Arm --> State
    Sim --> State
    Camera[相机] --> VLA[VLA 采集 / 策略实验]
    Agent[规则 Agent] --> PickPlace[数字积木抓放服务]
```

| 接口 | 类型 / 用途 |
| --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState`，关节状态 |
| `/jaka_lumi_agv/move_to_marker` | `jaka_lumi_agv_server/action/MoveToMarker` |
| `/jaka_lumi_task_orchestrator/run_task` | `jaka_lumi_task_orchestrator/action/RunTask` |
| `/jaka_lumi_body_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` |
| `/jaka_lumi_minicobo_arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` |
| `/isaac_joint_states` / `/isaac_joint_commands` | Isaac Sim 与 topic-based ros2_control 的桥接话题 |

ROS 轨迹使用米 / 弧度；本体直接服务 `MoveService.target` 使用 `[mm, deg, deg, deg]`。不要把两套单位混用。完整字段见 [interfaces](src/interfaces)、[AGV action](src/hardware/jaka_lumi_agv_server/action/MoveToMarker.action) 和[本体 srv](src/hardware/jaka_lumi_body_node/srv)。

## 配置与已知限制

- **任务步骤**：[tasks.json](src/core/jaka_lumi_task_orchestrator/config/tasks.json)；可用 `task_config_path:=/absolute/path/tasks.json` 替换。
- **位置与技能配置**：[mission_config/config](src/core/jaka_lumi_mission_config/config)。业务网关通过 `location_to_marker_map` 参数接收映射，不会自动加载这里的全部 YAML。
- **机器人模型与关节名**：[description](src/simulation/jaka_lumi_description)、[MoveIt config](src/simulation/jaka_lumi_moveit_config/config)。关节名、规划组、控制器映射必须一致。
- **本体控制器地址**：`body_node` / `body_server` 仍有硬编码 HTTP 地址，换设备需修改源码并重建。
- **机械臂后端**：默认构建 `joint_move`；需要 `servo_j` 时使用 `-DBUILD_JAKA_SERVO_J_SERVER=ON`，不要同时启动两个机械臂动作服务。
- **仿真模式**：`use_rviz_sim` 与 `use_isaac_sim` 只启用一个；真机与仿真不要同时占用相同动作接口。
- **Gazebo**：保留历史入口，配置混有不同代际后端，尚未整理为可直接复现的快速开始流程。
- **数据与模型**：采集数据、训练权重及本机运行环境未随源码发布；旧实验笔记中的机器路径、序列号、checkpoint 和 episode 编号不能直接当成通用配置。

## 详细文档

| 文档 | 内容 |
| --- | --- |
| [运行指南](docs/GETTING_STARTED.md) | 分场景构建、真机/仿真、常见问题 |
| [仓库维护说明](docs/REPOSITORY.md) | 文件归属、Git 清理、发布前核对 |
| [ROS 2 接口与设计笔记](ROS2_GRAPH.md) | 历史系统图；实际入口以本 README 和源码为准 |
| [ROS 2 学习指南](ROS2_STUDY_GUIDE.md) | 理解 topic、service、action 与项目关系 |
| [VLA 实验记录](VLA_DATA.md) | 原始采集、转换、训练及推理命令 |
| [GR00T 交接记录](docs/gr00t_vla_handoff.md) | 既有实验上下文与后续工作 |

## 来源与许可

本仓库包含 JAKA 相关代码/SDK、MoveIt 配置及 Orbbec 第三方驱动，保留原有版权和许可声明。Orbbec 许可见 [LICENSE](src/OrbbecSDK_ROS2/LICENSE) 与 [NOTICE](src/OrbbecSDK_ROS2/NOTICE)。

目前没有为整个仓库统一指定开源许可证，部分包的 `license` 仍为 `TODO`。公开分发前需确认自有代码许可及 SDK、模型资源的再分发条件；包内声明不自动覆盖整仓库。
