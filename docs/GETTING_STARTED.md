# 运行指南

[返回首页](../README.md)

所有命令从仓库根目录执行；每个新终端先加载：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

首次构建前只加载 ROS 环境。离线 AGV / 任务 dry-run 见首页。

## 按场景构建

### MoveIt / RViz

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths \
  src/simulation/jaka_lumi_description \
  src/simulation/jaka_lumi_moveit_config \
  --ignore-src --rosdistro humble -r -y
colcon build --symlink-install --packages-up-to jaka_lumi_moveit_config
source install/setup.bash
ros2 launch jaka_lumi_moveit_config demo.launch.py \
  use_rviz_sim:=true use_isaac_sim:=false
```

RViz 模式使用 `mock_components/GenericSystem`。根目录原有 `launches.py` 已移到
`src/simulation/jaka_lumi_moveit_config/jaka_lumi_moveit_config/launches.py`，
由 `ament_cmake_python` 安装，launch 文件直接导入本项目模块。无需覆盖 `/opt/ros/humble` 下的 MoveIt 文件。

### 硬件及完整工作空间

先准备 JAKA SDK，检查架构：

```bash
uname -m
file src/hardware/jaka_lumi_minicobo_arm_server/lib/libjakaAPI.so
```

二进制必须与运行机器匹配。随后安装包声明的依赖并构建：

```bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install
source install/setup.bash
```

如果 rosdep 报未解析的 key，应先处理对应依赖；不能把 `-r` 继续执行理解为依赖已全部安装。可先使用 `--packages-up-to <包名>` 只构建需要的模块。完整构建还涉及相机驱动、SDK、MoveIt 与数据处理依赖，当前未提供单一锁定环境。

`servo_j` 服务默认不编译。确实需要测试该实验后端时：

```bash
colcon build --symlink-install \
  --packages-select jaka_lumi_minicobo_arm_server \
  --cmake-args -DBUILD_JAKA_SERVO_J_SERVER=ON
```

## 真机运行

下面各服务在独立终端运行。机械臂节点可能执行登录、上电和使能，启动前确认设备可接受控制。示例 IP 是源码默认值，需按现场修改。

```bash
# 机械臂：末端增量运动和夹爪命令先关闭；轨迹 action 仍然可执行
ros2 launch jaka_lumi_minicobo_arm_server jaka_lumi_arm_joint_move_server.launch.py \
  ip:=192.168.10.90 eef_enable_motion:=false gripper_enable_motion:=false
```

```bash
# 本体：先核对源码中的 HTTP 地址
ros2 launch jaka_lumi_body_server lumi_body_server.launch.py
```

```bash
# 规划与显示：假设上述硬件动作服务已启动
ros2 launch jaka_lumi_moveit_config demo_real_hw.launch.py
```

AGV 独立连接：

```bash
ros2 launch jaka_lumi_agv_server jaka_lumi_agv_server.launch.py \
  use_mock_backend:=false tcp_host:=192.168.10.10 tcp_port:=31001
```

本体直接服务 `lumi_body_node` 和轨迹服务 `lumi_body_server` 不要同时启动；两者均可能发布同一组关节状态并提供重名服务。机械臂 `joint_move` / `servo_j` 同样二选一。

连接后先检查状态和接口：

```bash
ros2 node list
ros2 action list -t
ros2 service list -t
ros2 topic echo /joint_states --once
```

本体 ROS 轨迹关节 `l_1` 使用米，`l_2` 至 `l_4` 使用弧度；机械臂 `l_a1` 至 `l_a6` 使用弧度。本体直接 `MoveService` 的目标值使用毫米/角度。

## Isaac Sim 与 VLA

设置独立安装路径，再启动已有场景入口：

```bash
export ISAAC_SIM_PATH=/absolute/path/to/isaac-sim
ros2 launch jaka_lumi_isaacsim run_lumi_isaacsim.launch.py
```

默认 USD 为 description 包中的 `urdf/jaka_lumi/jaka_lumi_moveit.usd`，可通过 `usd_pkg` / `usd_rel` 参数替换。MoveIt 侧单独启动：

```bash
ros2 launch jaka_lumi_moveit_config demo.launch.py \
  use_rviz_sim:=false use_isaac_sim:=true use_sim_time:=true
```

真机和 RViz mock 默认使用系统时间；Isaac 模式启用 `use_sim_time` 时需要仿真发布 `/clock`。

需要可用的 `topic_based_ros2_control` 插件以及仿真中的 ROS 桥。检查 `/isaac_joint_states` 与 `/isaac_joint_commands` 是否存在并有正确数据。

真机 VLA 采集入口支持 `dataset_name`、`output_dir`、`rgb_topic`、`depth_topic` 等参数，先查看声明再配置：

```bash
ros2 launch jaka_lumi_isaacsim run_real_vla_collection.launch.py --show-args
ros2 launch jaka_lumi_isaacsim run_gr00t_policy_client.launch.py --show-args
```

流程和既有实验背景见 [VLA_DATA.md](../VLA_DATA.md) 与 [GR00T 记录](gr00t_vla_handoff.md)。这些记录使用了特定现场的设备和训练结果，不是全新环境的一键安装流程。

## 常见问题

| 现象 | 排查方向 |
| --- | --- |
| 找不到 ROS 包或 Python 模块 | 重新构建相关包，加载本次 `install/setup.bash`；确认没有使用其他工作空间的旧 overlay |
| CMake 指向另一台机器的路径 | 将旧构建目录移出工作空间，在当前机器重新构建 |
| SDK 架构错误 / 动态库找不到 | 检查 `file` / `ldd` 输出及 SDK 安装位置；仅在已确认库可信时运行 `ldd` |
| action 一直等待服务端 | 核对后端是否启动、动作名是否相同、ROS_DOMAIN_ID 是否一致 |
| RViz 有模型但没有关节反馈 | 查看 `/joint_states` 发布者，确认状态中的关节名与 URDF 相符 |
| 控制器资源冲突 | 整机控制器与本体/机械臂子控制器不能同时占用相同关节 |
| Isaac Sim 起不来 | 先核对 `ISAAC_SIM_PATH`、USD 路径和仿真器日志，再单独验证仿真器运行环境 |

问题反馈请附操作系统、CPU 架构、ROS 版本、启动命令与相关日志；说明运行的是 mock、仿真还是真机。
