> 历史设计 / 学习笔记：部分包名、目录与后端描述已发生变化，当前运行入口以 [README](README.md) 和源码为准。

# JAKA Lumi ROS2 工程结构图

本文把这个 ROS2 工程里的节点、服务、话题、动作，以及它们对应的功能整理成图。

说明：
- 图中只画仓库里明确能确认的接口。
- 同一个控制器名在“真实硬件模式”和“仿真模式”下，后端实现不同。
- `move_group`、`rviz2` 等标准组件还会产生更多内部话题，这里优先画本工程直接相关、且能从代码和配置中确认的链路。

## 1. 总览图

```mermaid
flowchart LR
    User[用户 / 上位机 / RViz / MoveIt]

    subgraph Planning["规划与可视化层"]
        MG[move_group\nMoveIt 规划与执行调度]
        RVIZ[rviz2\n状态显示与交互]
        RSP[robot_state_publisher\n发布 TF]
        STF[static_transform_publisher*\n发布虚拟关节静态 TF]
    end

    subgraph RealHW["真实硬件执行层"]
        ARM[lumi_minicobo_arm_server\n机械臂动作执行]
        BODYA[lumi_body_server\n本体/外轴动作执行]
        BODYS[lumi_body_node\n本体服务控制]
    end

    subgraph Sim["仿真执行层"]
        CM[ros2_control_node\n控制器管理]
        JSB[joint_state_broadcaster]
        JTC1[jaka_lumi_body_controller]
        JTC2[jaka_lumi_minicobo_arm_controller]
        JTC3[jaka_lumi_full_robot_controller]
        GZ[ros_gz_sim / Gazebo]
        ISAAC[isaacsim_node / isaacsim_moveit.py]
    end

    User --> MG
    User --> RVIZ
    RVIZ --> MG
    RSP --> RVIZ
    STF --> RVIZ

    MG -->|动作目标| ARM
    MG -->|动作目标| BODYA
    MG -->|动作目标| JTC1
    MG -->|动作目标| JTC2
    MG -->|动作目标| JTC3

    ARM -->|发布 /joint_states| RSP
    BODYA -->|发布 /joint_states| RSP
    BODYS -->|发布 /joint_states| RSP
    JSB -->|发布 /joint_states| RSP

    CM --> JTC1
    CM --> JTC2
    CM --> JTC3
    CM --> JSB
    GZ --> CM
    ISAAC --> CM
```

## 2. 真实硬件模式图

```mermaid
flowchart TD
    MG[move_group\n功能: 规划机械臂/外轴轨迹并下发执行]
    RVIZ[rviz2\n功能: 交互、显示机器人状态与规划结果]
    RSP[robot_state_publisher\n功能: 根据 /joint_states 发布整机 TF]

    ARM[lumi_minicobo_arm_server\n功能: 使用 JAKA SDK 执行机械臂轨迹]
    BODYA[lumi_body_server\n功能: 通过 HTTP API 执行本体/外轴轨迹]
    BODYS[lumi_body_node\n功能: 通过服务直接控制本体/外轴]

    HTTP1[(JAKA SDK / 真实机械臂)]
    HTTP2[(Lumi HTTP API /api/extaxis/*)]

    MG -->|动作 /jaka_lumi_minicobo_arm_controller/follow_joint_trajectory| ARM
    MG -->|动作 /jaka_lumi_body_controller/follow_joint_trajectory| BODYA

    ARM -->|话题 /joint_states| RSP
    BODYA -->|话题 /joint_states| RSP
    BODYS -->|话题 /joint_states| RSP
    RSP -->|TF| RVIZ

    ARM -->|执行轨迹| HTTP1
    BODYA -->|POST /api/extaxis/enable\nPOST /api/extaxis/moveto\nPOST /api/extaxis/stop\nPOST /api/extaxis/reset\nGET /api/extaxis/status| HTTP2
    BODYS -->|POST /api/extaxis/enable\nPOST /api/extaxis/moveto\nPOST /api/extaxis/stop\nPOST /api/extaxis/reset\nGET /api/extaxis/status| HTTP2
```

## 3. 仿真模式图

```mermaid
flowchart TD
    MG[move_group\n功能: 规划并调度控制器执行]
    RVIZ[rviz2\n功能: 显示状态、触发规划]
    RSP[robot_state_publisher\n功能: 根据 /joint_states 发布 TF]
    STF[static_transform_publisher*\n功能: 发布 SRDF 虚拟关节静态 TF]

    CM[ros2_control_node\n功能: 加载 ros2_control 硬件与控制器]
    JSB[joint_state_broadcaster\n功能: 发布 /joint_states]
    C1[jaka_lumi_body_controller\n功能: 执行 4 轴本体/外轴轨迹]
    C2[jaka_lumi_minicobo_arm_controller\n功能: 执行 6 轴机械臂轨迹]
    C3[jaka_lumi_full_robot_controller\n功能: 执行 10 轴整机轨迹]

    GZ[ros_gz_sim / Gazebo\n功能: 仿真场景、生成模型实例]
    SPAWN[ros_gz_sim create\n功能: 从 robot_description 生成机器人]
    ISAAC[isaacsim_node / isaacsim_moveit.py\n功能: Isaac Sim 场景与 MoveIt 联动]

    MG -->|动作 /jaka_lumi_body_controller/follow_joint_trajectory| C1
    MG -->|动作 /jaka_lumi_minicobo_arm_controller/follow_joint_trajectory| C2
    MG -->|动作 /jaka_lumi_full_robot_controller/follow_joint_trajectory| C3

    CM --> C1
    CM --> C2
    CM --> C3
    CM --> JSB

    JSB -->|话题 /joint_states| RSP
    RSP -->|TF| RVIZ
    STF -->|静态 TF| RVIZ

    GZ --> SPAWN
    SPAWN --> RSP
    ISAAC --> CM
```

## 4. 本工程自研节点与接口

```mermaid
flowchart LR
    subgraph N1["lumi_body_server"]
        A1["动作:\n/jaka_lumi_body_controller/follow_joint_trajectory"]
        T1["话题:\n/joint_states"]
        S1["服务:\nlumi_body/stop\nlumi_body/reset"]
    end

    subgraph N2["lumi_body_node"]
        T2["话题:\n/joint_states"]
        S2["服务:\nlumi_body/stop\nlumi_body/reset\nlumi_body/enable\nlumi_body/move\nlumi_body/read_status"]
    end

    subgraph N3["lumi_minicobo_arm_server"]
        A2["动作:\n/jaka_lumi_minicobo_arm_controller/follow_joint_trajectory"]
        T3["话题:\n/joint_states"]
        P1["参数:\nip"]
    end
```

## 5. 动作接口图

```mermaid
flowchart LR
    MG[move_group / MoveIt]

    A1["/jaka_lumi_body_controller/follow_joint_trajectory"]
    A2["/jaka_lumi_minicobo_arm_controller/follow_joint_trajectory"]
    A3["/jaka_lumi_full_robot_controller/follow_joint_trajectory"]

    BODYA[lumi_body_server]
    ARM[lumi_minicobo_arm_server]
    SIM[ros2_control joint_trajectory_controller]

    MG --> A1 --> BODYA
    MG --> A2 --> ARM
    MG --> A1 --> SIM
    MG --> A2 --> SIM
    MG --> A3 --> SIM
```

动作功能说明：
- `/jaka_lumi_body_controller/follow_joint_trajectory`
  - 功能：执行 Lumi 本体/外轴 4 轴轨迹。
  - 真实硬件后端：`lumi_body_server`
  - 仿真后端：`jaka_lumi_body_controller`
- `/jaka_lumi_minicobo_arm_controller/follow_joint_trajectory`
  - 功能：执行 MiniCobo 机械臂 6 轴轨迹。
  - 真实硬件后端：`lumi_minicobo_arm_server`
  - 仿真后端：`jaka_lumi_minicobo_arm_controller`
- `/jaka_lumi_full_robot_controller/follow_joint_trajectory`
  - 功能：执行整机 10 轴联合轨迹。
  - 当前仓库里明确只在仿真控制器配置中提供。

## 6. 服务接口图

```mermaid
flowchart TD
    Client[客户端 / 调试脚本 / 上位机]

    S0["lumi_body/stop\n功能: 急停/停止当前外轴运动"]
    S1["lumi_body/reset\n功能: 复位本体/外轴"]
    S2["lumi_body/enable\n功能: 使能或去使能本体/外轴"]
    S3["lumi_body/move\n功能: 直接发送 4 轴目标位置"]
    S4["lumi_body/read_status\n功能: 读取当前 4 轴位置"]

    N1[lumi_body_server]
    N2[lumi_body_node]

    Client --> S0 --> N1
    Client --> S1 --> N1
    Client --> S0 --> N2
    Client --> S1 --> N2
    Client --> S2 --> N2
    Client --> S3 --> N2
    Client --> S4 --> N2
```

服务功能说明：
- `lumi_body/stop`
  - `lumi_body_server`：停止动作执行中的本体/外轴。
  - `lumi_body_node`：直接调用底层 HTTP 停止接口。
- `lumi_body/reset`
  - 功能：调用底层复位接口。
- `lumi_body/enable`
  - 功能：通过 `SetBool` 打开或关闭底层使能。
- `lumi_body/move`
  - 功能：通过自定义 `MoveService` 直接控制 4 轴目标值。
  - 单位：第 1 轴 `mm`，第 2-4 轴 `degree`。
- `lumi_body/read_status`
  - 功能：通过自定义 `ReadStatusService` 返回当前 4 轴位置。

## 7. 话题图

```mermaid
flowchart LR
    ARM[lumi_minicobo_arm_server]
    BODYA[lumi_body_server]
    BODYS[lumi_body_node]
    JSB[joint_state_broadcaster]

    TOPIC["/joint_states\n功能: 发布当前关节位置/部分速度状态"]

    RSP[robot_state_publisher]
    RVIZ[rviz2]
    MG[move_group]

    ARM --> TOPIC
    BODYA --> TOPIC
    BODYS --> TOPIC
    JSB --> TOPIC

    TOPIC --> RSP
    TOPIC --> RVIZ
    TOPIC --> MG
```

话题功能说明：
- `/joint_states`
  - 机械臂真实硬件：由 `lumi_minicobo_arm_server` 发布 6 轴关节状态。
  - 本体/外轴真实硬件：由 `lumi_body_server` 或 `lumi_body_node` 发布 4 轴状态。
  - 仿真模式：由 `joint_state_broadcaster` 发布仿真状态。
  - 下游用途：`robot_state_publisher` 依据它生成 TF，`rviz2` 和 `move_group` 用它感知当前机器人状态。

## 8. 各节点功能速查

| 节点 | 类型 | 主要功能 |
|---|---|---|
| `lumi_body_server` | 自研节点 | 提供本体/外轴 `FollowJointTrajectory` 动作接口，把 ROS 轨迹转换成 HTTP API 调用 |
| `lumi_body_node` | 自研节点 | 提供本体/外轴直接服务控制接口，支持使能、移动、停机、复位、读状态 |
| `lumi_minicobo_arm_server` | 自研节点 | 提供机械臂 `FollowJointTrajectory` 动作接口，把 MoveIt 轨迹转换成 JAKA SDK `servo_j` 执行 |
| `robot_state_publisher` | 标准节点 | 根据 `robot_description` 和 `/joint_states` 发布 TF |
| `move_group` | MoveIt 核心节点 | 规划、管理控制器、把轨迹发送到动作接口 |
| `rviz2` | 可视化节点 | 展示模型、TF、关节状态和规划结果 |
| `static_transform_publisher*` | 标准节点 | 为 SRDF 虚拟关节发布静态坐标变换 |
| `ros2_control_node` | 控制框架节点 | 加载控制器和硬件接口 |
| `joint_state_broadcaster` | 控制器 | 在仿真模式下发布 `/joint_states` |
| `jaka_lumi_body_controller` | 控制器 | 仿真模式下执行 4 轴本体/外轴轨迹 |
| `jaka_lumi_minicobo_arm_controller` | 控制器 | 仿真模式下执行 6 轴机械臂轨迹 |
| `jaka_lumi_full_robot_controller` | 控制器 | 仿真模式下执行整机联合轨迹 |
| `isaacsim_node` | 仿真节点 | 启动 Isaac Sim 运行环境 |
| `isaacsim_moveit.py` | 仿真脚本进程 | 组织 Isaac Sim 场景与 MoveIt 联动 |
| `ros_gz_sim create` | 仿真节点 | 在 Gazebo 中根据 `robot_description` 生成机器人 |
| `joint_state_publisher_gui` | 标准节点 | 在描述包演示入口中手动拖动关节做模型查看 |

## 9. 启动入口与对应作用

```mermaid
flowchart TD
    L0["launches.py\n主启动编排"] --> D1["demo.launch.py\nMoveIt + RViz + 可选 RViz/Isaac 仿真"]
    L0 --> D2["demo_gazebo.launch.py\nGazebo + MoveIt + RViz"]
    L0 --> D3["gazebo.launch.py\nGazebo + MoveIt"]
    L0 --> D4["move_group.launch.py\n仅 MoveIt 核心"]
    L0 --> D5["rsp.launch.py\n仅 robot_state_publisher"]
    L0 --> D6["moveit_rviz.launch.py\n仅 RViz"]
    L0 --> D7["spawn_controllers.launch.py\n仅控制器"]
    L0 --> D8["warehouse_db.launch.py\n数据库"]

    L1["lumi_body_server.launch.py"] --> N1["lumi_body_server"]
    L2["lumi_body_node.launch.py"] --> N2["lumi_body_node"]
    L3["lumi_minicobo_arm_server.launch.py"] --> N3["lumi_minicobo_arm_server"]
    L4["lumi_description.launch.py"] --> N4["joint_state_publisher_gui + robot_state_publisher + rviz2"]
    L5["run_isaacsim.launch.py"] --> N5["isaacsim_node"]
    L6["run_lumi_isaacsim.launch.py"] --> N6["python.sh + isaacsim_moveit.py"]
```

## 10. 结论

这个工程可以理解成三层：
- 规划层：`move_group + rviz2 + robot_state_publisher`
- 执行层：
  - 真实硬件时，用 `lumi_body_server` 和 `lumi_minicobo_arm_server`
  - 直接服务控制时，用 `lumi_body_node`
  - 仿真时，用 `ros2_control_node + joint_trajectory_controller`
- 仿真层：`Gazebo` 或 `Isaac Sim`

如果你愿意，我下一步可以继续帮你把这份图再细化成：
- 1. “只看真实机器人控制链路”的单页图
- 2. “只看 MoveIt 执行链路”的单页图
- 3. “可直接放论文/汇报 PPT 的中文版架构图”
