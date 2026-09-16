> 历史设计 / 学习笔记：部分包名、目录与后端描述已发生变化，当前运行入口以 [README](README.md) 和源码为准。

# JAKA Lumi ROS2 学习指南

这份指南不是泛泛地讲 ROS2，而是把 `jaka_lumi_ros` 这个工程当成教材，带你从“看不懂工作区”走到“能自己改节点、配 MoveIt、排查联调问题”。

适合对象：
- 刚接触 ROS2
- 想结合真实机器人项目学习
- 希望最终能独立读懂、运行、修改 `jaka_lumi_ros`

---

## 1. 先建立全局地图

这个工作区最核心的几个包：

- `jaka_lumi_body_node`
  - 一个“服务型驱动节点”
  - 通过 HTTP API 直接控制 Lumi 本体 4 轴
  - 重点学习：`Node`、`Publisher`、`Service`、自定义 `.srv`
- `jaka_lumi_body_server`
  - 一个“动作型执行节点”
  - 把 MoveIt 发下来的 `FollowJointTrajectory` 目标翻译成 HTTP 请求
  - 重点学习：`Action`、轨迹执行、ROS 单位和设备单位转换
- `jaka_lumi_minicobo_arm_server`
  - 机械臂真实硬件动作服务端
  - 把轨迹拆成多段 `servo_j` 下发给 JAKA SDK
  - 重点学习：动作服务端、实时反馈、硬件联调
- `jaka_lumi_moveit_config`
  - MoveIt2 的配置包
  - 重点学习：`URDF`、`SRDF`、控制器映射、launch 组合

建议你把这 4 个包当成第一阶段主线，其余包先放一放。

---

## 2. 学习顺序

### 第 0 阶段：会用工作区

目标：
- 知道 ROS2 工作区是什么
- 知道 `src / build / install / log` 分别干什么
- 会构建、会 source、会看包

你先要熟悉的命令：

```bash
cd /home/sutai/work/JAKA/jaka_lumi_ros
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

建议顺手理解：
- `src` 放源码
- `build` 放中间构建产物
- `install` 放可运行结果
- `log` 放构建和运行日志

---

### 第 1 阶段：从 `Node + Topic + Service` 入门

主教材：
- `src/jaka_lumi_body_node/src/lumi_body_node.cpp`
- `src/jaka_lumi_body_node/srv/MoveService.srv`
- `src/jaka_lumi_body_node/srv/ReadStatusService.srv`
- `src/jaka_lumi_body_node/CMakeLists.txt`
- `src/jaka_lumi_body_node/package.xml`

这一阶段你要学会：
- 什么是节点 `Node`
- 什么是发布器 `Publisher`
- 什么是 `/joint_states`
- 什么是服务 `Service`
- 自定义接口 `.srv` 如何生成并被 C++ 使用

在这个工程里，你可以直接把 `lumi_body_node` 理解成：

1. 周期读取硬件 HTTP 状态
2. 发布 `/joint_states`
3. 暴露 `enable / move / stop / reset / read_status` 服务

也就是说，它是一个很典型的“ROS2 包装驱动”。

---

### 第 2 阶段：理解 `Action` 为什么比 `Service` 更适合轨迹执行

主教材：
- `src/jaka_lumi_body_server/src/lumi_body_server.cpp`
- `src/jaka_lumi_minicobo_arm_server/src/jaka_lumi_arm_servo_j_server.cpp`

这一阶段你要学会：
- 什么是 `FollowJointTrajectory`
- 为什么“执行一段轨迹”更适合用 Action 而不是 Service
- Goal、Feedback、Result 是什么
- MoveIt 为什么依赖动作接口

这个工程给了你两种很好的对照：

- `body_node`
  - 直接服务式控制
  - 更适合手工调试、简单命令、故障恢复
- `body_server` / `arm_server`
  - 标准轨迹动作接口
  - 更适合被 MoveIt、RViz、规划器调用

如果你把这个差别真正吃透，ROS2 的控制链路就入门了。

---

### 第 3 阶段：看懂 MoveIt 配置

主教材：
- `src/jaka_lumi_moveit_config/config/jaka_lumi.srdf`
- `src/jaka_lumi_moveit_config/config/moveit_controllers.yaml`
- `src/jaka_lumi_moveit_config/config/ros2_controllers.yaml`
- `src/jaka_lumi_moveit_config/launch/demo_real_hw.launch.py`
- `launches.py`

这一阶段你要学会：
- `URDF` 描述“长什么样”
- `SRDF` 描述“怎么规划”
- MoveIt 如何按规划组区分本体、机械臂、整机
- MoveIt 如何把规划结果映射给控制器
- launch 文件如何把多个节点拼起来

在这个工程里要重点记住 3 个规划组：

- `jaka_lumi_body`
- `jaka_lumi_minicobo_arm`
- `jaka_lumi_full_robot`

它们定义在 `jaka_lumi.srdf`，是后续你理解 RViz 里 Planning Group 下拉框的关键。

---

### 第 4 阶段：看懂“真实硬件模式”和“仿真模式”差别

主教材：
- `README.md`
- `ROS2_GRAPH.md`
- `src/jaka_lumi_moveit_config/launch/demo.launch.py`
- `src/jaka_lumi_moveit_config/launch/demo_real_hw.launch.py`

这一阶段你要学会：
- 哪些节点只在真实硬件模式启动
- 哪些控制器只在仿真模式由 `ros2_control_node` 托管
- `/joint_states` 在不同模式下是谁发布的

建议你先记一句最重要的话：

真实硬件模式里，`/joint_states` 常常来自你自己写的硬件节点；仿真模式里，`/joint_states` 常常来自 `joint_state_broadcaster`。

---

### 第 5 阶段：开始像工程师一样读代码

这个阶段不是再背概念，而是训练你看“工程里的细节约定”。

这个项目里最值得重点观察的地方：

- 单位转换
  - ROS 里常用米和弧度
  - 设备 API 里常用毫米和角度
- 关节命名
  - MoveIt / URDF 使用 `l_1`、`l_a1`
  - 如果 `/joint_states` 发布的名字不一致，TF 和规划就会出问题
- 接口分层
  - 规划层不应该直接知道底层 HTTP 细节
  - 执行层需要把标准 ROS 接口翻译成厂家接口

这几个点，比单纯会写 `create_publisher()` 更接近真实开发。

---

## 3. 这份工程里最适合做练习的 8 个任务

### 练习 1：认清一个 ROS2 包最小组成

目标：
- 看懂 `package.xml`
- 看懂 `CMakeLists.txt`
- 知道源码、接口、launch 怎么被安装

练习文件：
- `src/jaka_lumi_body_node/package.xml`
- `src/jaka_lumi_body_node/CMakeLists.txt`

### 练习 2：手动阅读一个服务节点

目标：
- 说清 `lumi_body_node` 对外提供了哪些服务
- 说清它从哪里拿状态，往哪里发状态

练习文件：
- `src/jaka_lumi_body_node/src/lumi_body_node.cpp`

### 练习 3：手动阅读一个动作节点

目标：
- 说清 `lumi_body_server` 为什么需要 `FollowJointTrajectory`
- 说清它为什么只取“最后一个轨迹点”

练习文件：
- `src/jaka_lumi_body_server/src/lumi_body_server.cpp`

### 练习 4：理解机械臂轨迹插补

目标：
- 看懂 `dt`
- 看懂 `step_num`
- 看懂为什么要循环发送 `servo_j`

练习文件：
- `src/jaka_lumi_minicobo_arm_server/src/jaka_lumi_arm_servo_j_server.cpp`

### 练习 5：理解规划组

目标：
- 知道 body、arm、full_robot 三个 group 分别包含哪些关节

练习文件：
- `src/jaka_lumi_moveit_config/config/jaka_lumi.srdf`

### 练习 6：理解 MoveIt 到控制器的映射

目标：
- 搞清楚 MoveIt 为什么知道该把轨迹发给哪个 action server

练习文件：
- `src/jaka_lumi_moveit_config/config/moveit_controllers.yaml`

### 练习 7：理解 ros2_control 控制器配置

目标：
- 明白控制器类型、joint 列表、接口类型分别是什么意思

练习文件：
- `src/jaka_lumi_moveit_config/config/ros2_controllers.yaml`

### 练习 8：手动画出节点图

目标：
- 你自己画出 `move_group -> action server -> hardware api -> /joint_states -> robot_state_publisher -> rviz`

参考文件：
- `ROS2_GRAPH.md`

---

## 4. 真实工程阅读时要特别警惕的地方

### 4.1 单位一定要分清

在这个工程里：
- 本体第 1 轴常用 `mm <-> m`
- 本体第 2 到第 4 轴常用 `deg <-> rad`
- 机械臂关节基本以弧度在 ROS 内部流动

只要单位没统一，机器人“看起来能跑”，结果也可能是错的。

### 4.2 `/joint_states` 名字必须和模型一致

URDF / MoveIt 里的关节名是：
- `l_1`
- `l_2`
- `l_3`
- `l_4`
- `l_a1` 到 `l_a6`

如果你发布成别的名字，`robot_state_publisher` 和 MoveIt 就无法正确匹配。

### 4.3 Service 适合“命令”，Action 适合“过程”

这个工程本身就是例子：
- `move / enable / stop / reset` 适合服务
- `follow_joint_trajectory` 适合动作

你以后设计接口时，先问自己一句：

“我要的是一次请求立刻返回，还是一个可能持续几秒并需要反馈/取消的过程？”

---

## 5. 推荐学习节奏

如果你是 ROS2 小白，我建议你按下面节奏推进：

第 1 周：
- 搞懂工作区、包、构建、source
- 能读懂 `body_node`

第 2 周：
- 搞懂 topic、service、自定义 `.srv`
- 能自己调用 `ros2 service` 做调试

第 3 周：
- 搞懂 action
- 能读懂 `body_server` 和 `arm_server`

第 4 周：
- 搞懂 URDF、SRDF、MoveIt 控制器映射
- 能看懂 launch 组合关系

第 5 周以后：
- 能自己改参数、改接口、改控制逻辑
- 能定位联调中的单位、命名、状态反馈问题

---

## 6. 我们后面怎么配合

后续最推荐的学习方式不是一次性灌太多，而是按“1 课 + 1 个小练习”的节奏推进。

建议顺序：

1. 第 1 课：ROS2 工作区和包是什么
2. 第 2 课：`lumi_body_node` 带你学 Topic 和 Service
3. 第 3 课：自定义 `.srv` 和构建链路
4. 第 4 课：`lumi_body_server` 带你学 Action
5. 第 5 课：`arm_server` 带你学真实机械臂执行
6. 第 6 课：MoveIt 配置和规划组
7. 第 7 课：launch 系统和整机启动链路
8. 第 8 课：联调与排错

如果你愿意，我们下一步就从第 1 课开始，只盯着这几个问题：

- 什么是工作区
- 什么是包
- 为什么 `package.xml` 和 `CMakeLists.txt` 都必须有
- `jaka_lumi_body_node` 是怎么被编译出来的

