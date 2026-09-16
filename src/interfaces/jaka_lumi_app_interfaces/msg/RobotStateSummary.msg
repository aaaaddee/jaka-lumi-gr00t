# 中文注释说明：
# 1. 本消息给“状态中枢 / 业务网关 / Web / Agent”提供统一的机器人状态摘要。
# 2. 它是业务层视角下的状态，不追求覆盖全部底层细节，而强调“当前能不能做事、正在做什么、有没有风险”。
# 3. 字段尽量保持稳定，便于后续跨包复用和外部系统对接。

# 状态快照的生成时间。
builtin_interfaces/Time stamp

# 当前机器人模式，例如：
# - idle
# - teleop
# - mission
# - charging
# - emergency_stop
string robot_mode

# 当前真正响应外部请求的入口节点或服务名。
# 例如：
# - jaka_lumi_business_gateway
# - jaka_lumi_task_orchestrator
string active_entrypoint

# 当前命名任务名称，例如 station_demo / safe_return。
string active_task_name

# 当前命名技能名称，例如 navigate_to / inspect_station。
string active_skill_name

# 当前步骤名称，用于更细粒度反馈。
string active_step_name

# 导航子系统状态，例如 idle / running / succeeded / failed。
string navigation_status

# 操作子系统状态，用于汇总机械臂和外轴的执行态。
string manipulation_status

# 感知子系统状态，例如 idle / tracking / degraded。
string perception_status

# 安全子系统状态，例如 normal / warning / estop。
string safety_status

# 当前业务位置名，例如 工位A / 充电桩 / 待机点。
string location_name

# 当前底层 marker 名称。
string marker_name

# 是否存在正在运行的任务。
bool task_running

# 是否存在正在运行的导航动作。
bool navigation_running

# 机械臂是否处于忙碌状态。
bool arm_busy

# 外轴是否处于忙碌状态。
bool body_busy

# 是否触发急停。
bool estop

# 是否处于低电量告警状态。
bool low_battery

# 电量百分比。
# 如果当前暂时没有接入电池管理，可以填负数表示未知。
float32 battery_percent

# 告警列表，给 UI / Agent 直接展示用。
string[] warnings

# 错误列表，给 UI / Agent 直接展示用。
string[] errors
