# GR00T N1.7 + JAKA Lumi VLA 项目交接文档

更新时间：2026-06-29  
项目目标：在固定真实场景中，使用 GR00T N1.7 微调模型驱动 JAKA Lumi 机械臂完成简单 VLA 任务，例如 `put the eraser into the metal container`。

## 1. 当前阶段

当前项目处于：

```text
Phase 4 已完成，Phase 5 刚进入真机闭环验证
```

整体判断：

- 工程链路完成度：约 70%
- 能跑一次低速真机闭环 demo 的完成度：约 55%-65%
- 稳定可复现项目完成度：约 40%-50%

目前已经完成训练、部署链路搭建和 dry-run/shadow-run 基础能力；接下来重点是低速真机闭环验证、失败样本分析、补充数据集和二次微调。

## 2. 已完成内容

### 2.1 真机接口与安全底座

已完成：

- JAKA Lumi 真机控制链路切换到 `jaka_lumi_arm_joint_move_server.cpp`。
- 不再使用不可控的 `jaka_lumi_arm_servo_j_server.cpp` 作为主执行链路。
- 已支持 TCP 位姿发布：
  - `/jaka_lumi/tcp_pose`
- 已支持末端增量控制：
  - `/jaka_lumi/eef_delta_cmd`
  - 消息类型：`geometry_msgs/TwistStamped`
  - 动作含义：`dx, dy, dz, dRx, dRy, dRz`
- 已支持夹爪控制：
  - `/jaka_lumi/gripper/command`
  - 消息类型：`std_msgs/Bool`
  - `true` 表示闭合，`false` 表示打开
- 已按 `jaka.py::grab_action()` 思路改为键盘/ROS 直接控制夹爪，不再依赖示教器 IO 状态记录。
- 已加入安全限制：
  - 单步最大位移限制
  - 单步最大姿态增量限制
  - 工作空间限制
  - TCP 有效性检查
  - IK 检查
  - 关节限位检查
  - 低速 `joint_move` 执行

关键文件：

```text
src/hardware/jaka_lumi_minicobo_arm_server/src/jaka_lumi_arm_joint_move_server.cpp
src/hardware/jaka_lumi_minicobo_arm_server/launch/jaka_lumi_arm_joint_move_server.launch.py
```

### 2.2 相机接入

当前相机：

```text
Orbbec Gemini 2L
serial_number: CPA9B52000X
```

主 RGB 话题：

```text
/camera/color/image_raw
```

建议启动方式：

```bash
ros2 launch orbbec_camera gemini2L.launch.py \
  serial_number:=CPA9B52000X \
  color_width:=1280 \
  color_height:=800 \
  enable_colored_point_cloud:=false
```

检查方式：

```bash
ros2 topic hz /camera/color/image_raw
```

### 2.3 数据采集与格式转换

已完成：

- 示教器/自动点位数据采集流程。
- GR00T/LeRobot v2 兼容数据格式。
- 视频、metadata、parquet、stats 生成。
- episode 成功/失败字段记录。
- 支持从自动点位轨迹采集 episode。

曾经遇到并已处理的问题：

- `videos/chunk-000/...` 为空。
- `meta/episodes.jsonl` 为空。
- `data` 目录只有 jsonl、缺 parquet。
- `meta` 缺 `stats.json`。
- 夹爪状态话题一直为 false，后续改为记录命令状态。
- 删除失败 episode 后需要重新检查 dataset 元数据一致性。

当前主要数据集：

```text
jaka_data/eraser_into_container_001
/home/sutai/work/GR00T_Workspace/Isaac-GR00T/demo_data/eraser_into_container_001
```

当前任务描述：

```text
put the eraser into the metal container
```

数据集状态：

- 已经可以用于微调和链路验证。
- 数据量仍偏少，适合验证流程，不适合期待高成功率。
- 后续建议补充到约 100 条高质量 episode 后再做第二轮训练。
- 更稳定的固定场景效果通常需要 150-300 条质量较好的数据。

### 2.4 GR00T N1.7 微调

训练机器：

```text
RTX 5090 32GB
```

基础模型：

```text
nvidia/GR00T-N1.7-3B
```

由于官方推荐显存约 40GB，当前使用了低显存配置完成训练，例如：

- bf16
- gradient checkpointing
- 小 batch
- 梯度累积
- 降低训练步数/保存策略

当前已完成正式训练。

当前模型输出目录：

```text
/home/sutai/work/GR00T_Workspace/Isaac-GR00T/outputs/jaka_lumi_eraser_n1d7
```

推荐部署 checkpoint：

```text
/home/sutai/work/GR00T_Workspace/Isaac-GR00T/outputs/jaka_lumi_eraser_n1d7/checkpoint-10000
```

已知评估结果：

- 平均 MSE：约 0.00516
- 平均 MAE：约 0.02084
- 首步方向正确率：
  - dx：约 64.6%
  - dy：约 69.3%
  - dz：约 50.7%
  - dRx：约 80.3%
  - dRy：约 68.0%
  - dRz：约 64.9%
- 夹爪首步准确率：约 99.3%

结论：

```text
可以进入 dry-run、shadow-run 和毫米级真机试动。
不建议直接全速连续闭环完成任务。
```

最大风险是 `dz` 方向不稳定，真实闭环时可能出现错误上下运动。

## 3. 当前部署链路

实际运行架构：

```text
RTX 5090:
  GR00T policy server

Jetson AGX Orin:
  Orbbec ROS driver
  JAKA arm joint_move server
  GR00T ZMQ policy adapter
  ROS policy client
```

链路：

```text
camera/joint/tcp/gripper observation
  -> gr00t_zmq_policy_adapter.py
  -> 5090 GR00T policy server
  -> /jaka_lumi/gr00t/action
  -> gr00t_policy_client.py
  -> /jaka_lumi/eef_delta_cmd
  -> JAKA joint_move server
```

关键文件：

```text
src/simulation/jaka_lumi_isaacsim/scripts/gr00t_zmq_policy_adapter.py
src/simulation/jaka_lumi_isaacsim/launch/run_gr00t_zmq_policy_adapter.launch.py
src/simulation/jaka_lumi_isaacsim/scripts/gr00t_policy_client.py
src/simulation/jaka_lumi_isaacsim/launch/run_gr00t_policy_client.launch.py
```

其中：

- `gr00t_zmq_policy_adapter.py` 不在 Jetson 上加载 GR00T 模型，只负责发送 ROS observation 到 5090。
- `gr00t_policy_client.py` 负责 dry-run 或将 action 转发给真实机械臂。
- `max_actions` 已加入执行客户端，首次真机测试建议设为 `1`。

## 4. 真机运行推荐流程

### 4.1 Jetson 编译

```bash
cd ~/work/JAKA/jaka_lumi_ros
source /opt/ros/humble/setup.bash

sudo apt install python3-zmq python3-msgpack

colcon build --packages-select \
  jaka_lumi_minicobo_arm_server \
  jaka_lumi_isaacsim \
  --symlink-install

source install/setup.bash
```

### 4.2 5090 启动 GR00T policy server

```bash
cd /home/sutai/work/GR00T_Workspace/Isaac-GR00T

uv run python gr00t/eval/run_gr00t_server.py \
  --model-path outputs/jaka_lumi_eraser_n1d7/checkpoint-10000 \
  --embodiment-tag new_embodiment \
  --device cuda \
  --host 0.0.0.0 \
  --port 5555
```

正常现象：

```text
Server ready — listening on 0.0.0.0:5555
```

### 4.3 Jetson 启动相机

```bash
cd ~/work/JAKA/jaka_lumi_ros
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch orbbec_camera gemini2L.launch.py \
  serial_number:=CPA9B52000X \
  color_width:=1280 \
  color_height:=800 \
  enable_colored_point_cloud:=false
```

### 4.4 先启动机械臂但禁止运动

```bash
ros2 launch jaka_lumi_minicobo_arm_server \
  jaka_lumi_arm_joint_move_server.launch.py \
  eef_enable_motion:=false \
  gripper_enable_motion:=false
```

检查 TCP：

```bash
ros2 topic echo --once /jaka_lumi/tcp_pose
```

要求：

- TCP 不能是全 0。
- 不能持续出现 `tcp_res=-3 actual_res=-3 joint_res=-3`。
- 如果 TCP 读不到，不能进入真机执行。

### 4.5 用当前 TCP 设置小工作空间

例如当前 TCP 为：

```text
x = 0.120
y = 0.400
z = 0.250
```

首次测试工作空间可以设为：

```text
x=[0.090, 0.150]
y=[0.370, 0.430]
z=[0.230, 0.280]
```

必须根据实际 TCP 替换，不要直接照抄示例。

### 4.6 启用毫米级真机运动

停止上一个机械臂节点后，重新启动：

```bash
ros2 launch jaka_lumi_minicobo_arm_server \
  jaka_lumi_arm_joint_move_server.launch.py \
  eef_enable_motion:=true \
  gripper_enable_motion:=false \
  eef_enforce_workspace:=true \
  eef_max_delta_translation_m:=0.001 \
  eef_max_delta_rotation_rad:=0.00872665 \
  eef_joint_move_speed:=0.02 \
  eef_joint_move_acc:=0.05 \
  workspace_x_min:=0.090 workspace_x_max:=0.150 \
  workspace_y_min:=0.370 workspace_y_max:=0.430 \
  workspace_z_min:=0.230 workspace_z_max:=0.280
```

### 4.7 启动 ZMQ policy adapter

```bash
ros2 launch jaka_lumi_isaacsim \
  run_gr00t_zmq_policy_adapter.launch.py \
  server_host:=你的5090_IP \
  server_port:=5555 \
  inference_hz:=0.2 \
  task_description:="put the eraser into the metal container" \
  action_scale:=0.05 \
  max_translation_m:=0.001 \
  max_rotation_rad:=0.00872665
```

正常现象：

```text
latency=...
raw_eef=...
raw_gripper=...
safe_action=...
```

含义：

- `raw_eef`：GR00T 原始预测的末端动作。
- `raw_gripper`：GR00T 原始夹爪预测。
- `safe_action`：经过缩放和限幅后的 7 维动作。

### 4.8 先 dry-run

```bash
ros2 launch jaka_lumi_isaacsim \
  run_gr00t_policy_client.launch.py \
  dry_run:=true
```

要求：

- 机械臂不动。
- 终端打印 `dry-run action=[...]`。
- 观察 30-60 秒，动作不能长期明显指向危险方向。

### 4.9 首次真机只执行一个动作

停止 dry-run 客户端，保持急停按钮在手边，确保机械臂周围清空，然后：

```bash
ros2 launch jaka_lumi_isaacsim \
  run_gr00t_policy_client.launch.py \
  dry_run:=false \
  max_actions:=1
```

合格现象：

- 机械臂只执行一个动作。
- 位移约 1 mm 以内。
- 姿态变化约 0.5 度以内。
- 执行客户端提示 `max_actions=1 reached` 后退出。
- `/jaka_lumi/safety/status` 出现：

```text
executed:eef_delta_joint_move
```

异常现象：

- 出现 `reject:*`。
- TCP 读不到。
- 机械臂运动方向明显不对。
- 机械臂运动幅度超过预期。

出现异常应立即停止，不进入连续闭环。

## 5. 当前风险点

### 5.1 模型动作还不够稳定

尤其是 `dz` 方向，目前离线评估接近随机水平。真机闭环时可能出现错误上下运动。

建议：

- 先做毫米级单步验证。
- 再做 `max_actions:=3`、`max_actions:=5` 的短闭环。
- 不要一开始让它完整执行任务。

### 5.2 数据量不足

当前数据集可以用于验证 pipeline，但不够支撑稳定策略。

建议补充：

- 至少补到 100 条高质量 episode 后做第二轮训练。
- 固定场景想要更稳，建议 150-300 条。
- 不建议靠复制 episode 扩充数据量，容易过拟合，不能提升真实泛化能力。

### 5.3 场景视觉质量会影响模型

要求：

- 相机固定。
- 容器和橡皮尽量清楚。
- 背景杂物少。
- 光照稳定。
- 机械臂、夹爪、目标物在关键阶段尽量可见。

机械臂不需要从头到尾完整出现在视频中，但夹爪和目标物在接近、抓取、放置阶段必须可见。

### 5.4 真机安全

注意：

- `Ctrl+C` 只能停止后续 ROS 命令，不能保证立即停止当前 SDK 已发出的动作。
- 真实异常运动应使用示教器/控制柜急停。
- 首次闭环必须低速、小步、窄工作空间。
- `gripper_enable_motion` 首次建议保持 `false`，确认末端运动正常后再开启。

## 6. 后续建议路线

### Step 1：完成安全 dry-run

目标：

- 相机正常。
- TCP 正常。
- policy server 正常。
- adapter 正常输出 `safe_action`。
- client dry-run 正常打印动作。

验收：

```text
连续 1-2 分钟无 timeout、无异常大动作。
```

### Step 2：毫米级单步真机动作

目标：

- `max_actions:=1`
- `max_translation_m:=0.001`
- `action_scale:=0.05`

验收：

```text
至少 5 次单步动作无安全违规。
```

### Step 3：短闭环

目标：

- `max_actions:=3`
- `max_actions:=5`
- 仍保持夹爪关闭执行禁用。

验收：

```text
机械臂运动趋势合理，无持续错误下压/上抬。
```

### Step 4：开启夹爪测试

目标：

- 先单独测试夹爪开合。
- 再让 policy client 转发夹爪动作。

验收：

```text
夹爪动作与 safe_action[6] 一致。
```

### Step 5：固定场景低速任务评估

目标：

- 每次最多执行固定动作数，例如 30-80。
- 人在旁边随时急停。
- 记录成功/失败原因。

建议统计：

```text
30 次测试
成功率
失败阶段：接近失败 / 抓取失败 / 提升失败 / 放置失败 / 误触碰
```

### Step 6：补数据与二次训练

优先补充失败最多的阶段：

- 如果接近不准，补接近阶段多样性。
- 如果抓取不稳，补不同初始位置和夹爪姿态。
- 如果放置不准，补容器附近的放置轨迹。
- 如果上下运动错误，重点补 z 方向动作清晰、连续的数据。

## 7. 交接给下一位工程师时的重点

下一位接手者应先确认：

1. Jetson 上 ROS2 工作空间能编译。
2. Orbbec Gemini 2L 能发布 `/camera/color/image_raw`。
3. JAKA `joint_move` server 能发布 `/jaka_lumi/tcp_pose`。
4. 5090 上 GR00T policy server 能启动 checkpoint。
5. Jetson adapter 能收到 server 返回并发布 `/jaka_lumi/gr00t/action`。
6. policy client dry-run 能打印动作。
7. 真机测试必须从 `max_actions:=1` 开始。

不要跳过 dry-run 和毫米级单步测试。

## 8. 关键命令速查

查看图像频率：

```bash
ros2 topic hz /camera/color/image_raw
```

查看 TCP：

```bash
ros2 topic echo --once /jaka_lumi/tcp_pose
```

查看模型输出动作：

```bash
ros2 topic echo /jaka_lumi/gr00t/action
```

查看安全状态：

```bash
ros2 topic echo /jaka_lumi/safety/status
```

dry-run：

```bash
ros2 launch jaka_lumi_isaacsim run_gr00t_policy_client.launch.py dry_run:=true
```

单动作真机测试：

```bash
ros2 launch jaka_lumi_isaacsim run_gr00t_policy_client.launch.py \
  dry_run:=false \
  max_actions:=1
```

## 9. 当前一句话总结

项目已经完成了从数据采集、GR00T 微调到 ROS 真机部署的主体工程闭环；现在距离一个可展示的固定场景 VLA demo 主要差低速真机闭环验证和第二轮数据迭代，距离稳定可靠项目还需要更多高质量数据和多轮实机调参。
