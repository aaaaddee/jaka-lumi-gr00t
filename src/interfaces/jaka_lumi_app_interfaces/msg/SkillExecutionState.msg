# 中文注释说明：
# 1. 本消息用于统一描述一个业务技能或任务步骤的执行反馈。
# 2. 后续 RunNamedSkill / NavigateToLocation 等 action 都可以复用它作为 feedback 载体。
# 3. 与底层 FollowJointTrajectory 的反馈不同，这里关注的是“业务执行状态”。

# 反馈时间戳。
builtin_interfaces/Time stamp

# 本次请求的业务请求 ID。
# 由业务网关或上层入口生成，用于串联日志与外部系统。
string request_id

# 当前正在执行的技能名称，例如 navigate_to / run_named_task。
string skill_name

# 当前技能的目标名，例如 工位A / 充电桩 / station_demo。
string target_name

# 当前执行阶段，例如 accepted / planning / executing / waiting / finished。
string phase

# 当前步骤序号。
int32 step_index

# 总步骤数。
int32 total_steps

# 是否已经被系统接受。
bool accepted

# 是否仍在运行中。
bool running

# 如果已经结束，是否成功。
bool success

# 对当前阶段的补充说明。
string message
