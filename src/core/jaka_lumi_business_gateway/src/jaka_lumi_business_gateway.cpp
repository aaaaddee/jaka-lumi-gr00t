// 中文注释说明：
// 1. 本节点是 JAKA Lumi 当前阶段的“业务层统一入口”。
// 2. 它对外暴露 application-layer 接口：
//    - RunNamedSkill.action
//    - NavigateToLocation.action
//    - QueryRobotState.srv
//    - CancelCurrentTask.srv
// 3. 它内部不直接控制底层硬件，而是把请求转发到已经存在的执行层：
//    - /jaka_lumi_task_orchestrator/run_task
//    - /jaka_lumi_agv/move_to_marker
//    - /jaka_lumi_agv/cancel_task
// 4. 第一版故意把并发策略收紧为“同一时间只允许一个业务请求执行”，
//    这样更容易确保行为可预测，后续接 state_hub / mission_config 时再逐步扩展。

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "jaka_lumi_app_interfaces/action/navigate_to_location.hpp"
#include "jaka_lumi_app_interfaces/action/run_named_skill.hpp"
#include "jaka_lumi_app_interfaces/msg/robot_state_summary.hpp"
#include "jaka_lumi_app_interfaces/msg/skill_execution_state.hpp"
#include "jaka_lumi_app_interfaces/srv/cancel_current_task.hpp"
#include "jaka_lumi_app_interfaces/srv/query_robot_state.hpp"

#include "jaka_lumi_agv_server/action/move_to_marker.hpp"
#include "jaka_lumi_task_orchestrator/action/run_task.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cctype>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace
{

// 去掉字符串首尾空白，方便解析参数和状态文本。
std::string trimCopy(const std::string & input)
{
  auto begin = input.begin();
  while (begin != input.end() && std::isspace(static_cast<unsigned char>(*begin))) {
    ++begin;
  }

  auto end = input.end();
  while (end != begin && std::isspace(static_cast<unsigned char>(*(end - 1)))) {
    --end;
  }

  return std::string(begin, end);
}

// 判断一个业务技能名是否属于“命名任务执行”类。
bool isTaskSkillAlias(const std::string & skill_name)
{
  return skill_name == "run_named_task" ||
         skill_name == "run_task" ||
         skill_name == "run_mission" ||
         skill_name == "mission";
}

// 判断一个业务技能名是否属于“按位置导航”类。
bool isNavigationSkillAlias(const std::string & skill_name)
{
  return skill_name == "navigate_to" ||
         skill_name == "go_to" ||
         skill_name == "move_to_location";
}

// 从 `key=value, key2=value2` 风格的状态串里提取指定 key 的 value。
std::optional<std::string> extractKeyValue(const std::string & input, const std::string & key)
{
  const std::string token = key + "=";
  const auto start = input.find(token);
  if (start == std::string::npos) {
    return std::nullopt;
  }

  const auto value_start = start + token.size();
  auto value_end = input.find(',', value_start);
  if (value_end == std::string::npos) {
    value_end = input.size();
  }
  return trimCopy(input.substr(value_start, value_end - value_start));
}

// 用统一的轮询等待 future，避免长时间阻塞时无法处理取消。
template<typename FutureT>
bool waitFutureReady(FutureT & future, const std::chrono::milliseconds timeout)
{
  return future.wait_for(timeout) == std::future_status::ready;
}

}  // namespace

class JakaLumiBusinessGateway : public rclcpp::Node
{
public:
  using RunNamedSkill = jaka_lumi_app_interfaces::action::RunNamedSkill;
  using GoalHandleRunNamedSkill = rclcpp_action::ServerGoalHandle<RunNamedSkill>;
  using NavigateToLocation = jaka_lumi_app_interfaces::action::NavigateToLocation;
  using GoalHandleNavigateToLocation = rclcpp_action::ServerGoalHandle<NavigateToLocation>;
  using QueryRobotState = jaka_lumi_app_interfaces::srv::QueryRobotState;
  using CancelCurrentTask = jaka_lumi_app_interfaces::srv::CancelCurrentTask;

  using TaskAction = jaka_lumi_task_orchestrator::action::RunTask;
  using TaskClientGoalHandle = rclcpp_action::ClientGoalHandle<TaskAction>;
  using AgvAction = jaka_lumi_agv_server::action::MoveToMarker;
  using AgvClientGoalHandle = rclcpp_action::ClientGoalHandle<AgvAction>;

  JakaLumiBusinessGateway()
  : Node("jaka_lumi_business_gateway")
  {
    // 这些参数属于“路由配置”。
    // 它们让业务网关不用把下游 action/service 名称硬编码死。
    run_task_action_name_ = declare_parameter<std::string>(
      "run_task_action_name",
      "/jaka_lumi_task_orchestrator/run_task");
    move_to_marker_action_name_ = declare_parameter<std::string>(
      "move_to_marker_action_name",
      "/jaka_lumi_agv/move_to_marker");
    cancel_agv_service_name_ = declare_parameter<std::string>(
      "cancel_agv_service_name",
      "/jaka_lumi_agv/cancel_task");

    // 位置映射先通过 string array 参数输入，格式为：
    // ["工位A:dyp", "充电桩:充电桩"]
    // 这样在 mission_config 包落地之前，先保留一个轻量可用的配置入口。
    const auto location_items = declare_parameter<std::vector<std::string>>(
      "location_to_marker_map",
      std::vector<std::string>{});
    loadLocationMap(location_items);

    // 初始化统一状态摘要的默认值。
    resetStateToIdle();

    // 创建下游 action / service client。
    task_client_ = rclcpp_action::create_client<TaskAction>(this, run_task_action_name_);
    agv_client_ = rclcpp_action::create_client<AgvAction>(this, move_to_marker_action_name_);
    agv_cancel_client_ = create_client<std_srvs::srv::Trigger>(cancel_agv_service_name_);

    // 订阅 AGV 字符串状态，作为当前版本最基础的“外部状态输入”。
    agv_state_sub_ = create_subscription<std_msgs::msg::String>(
      "/jaka_lumi_agv/state", 10,
      std::bind(&JakaLumiBusinessGateway::agvStateCallback, this, std::placeholders::_1));

    // 对外暴露业务层 action。
    run_named_skill_server_ = rclcpp_action::create_server<RunNamedSkill>(
      this,
      "/jaka_lumi_business_gateway/run_named_skill",
      std::bind(&JakaLumiBusinessGateway::handleRunNamedSkillGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&JakaLumiBusinessGateway::handleRunNamedSkillCancel, this, std::placeholders::_1),
      std::bind(&JakaLumiBusinessGateway::handleRunNamedSkillAccepted, this, std::placeholders::_1));

    navigate_to_location_server_ = rclcpp_action::create_server<NavigateToLocation>(
      this,
      "/jaka_lumi_business_gateway/navigate_to_location",
      std::bind(&JakaLumiBusinessGateway::handleNavigateGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&JakaLumiBusinessGateway::handleNavigateCancel, this, std::placeholders::_1),
      std::bind(&JakaLumiBusinessGateway::handleNavigateAccepted, this, std::placeholders::_1));

    // 对外暴露业务层 service。
    query_robot_state_srv_ = create_service<QueryRobotState>(
      "/jaka_lumi_business_gateway/query_robot_state",
      std::bind(&JakaLumiBusinessGateway::queryRobotStateCallback, this, std::placeholders::_1, std::placeholders::_2));

    cancel_current_task_srv_ = create_service<CancelCurrentTask>(
      "/jaka_lumi_business_gateway/cancel_current_task",
      std::bind(&JakaLumiBusinessGateway::cancelCurrentTaskCallback, this, std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(
      get_logger(),
      "JAKA Lumi business gateway ready. run_task_action=%s, move_to_marker_action=%s, locations=%zu",
      run_task_action_name_.c_str(), move_to_marker_action_name_.c_str(), location_to_marker_map_.size());
  }

private:
  // 统一把状态重置到“空闲”。
  void resetStateToIdle()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_summary_.stamp = now();
    state_summary_.robot_mode = "idle";
    state_summary_.active_entrypoint = "/jaka_lumi_business_gateway";
    state_summary_.active_task_name.clear();
    state_summary_.active_skill_name.clear();
    state_summary_.active_step_name.clear();
    state_summary_.navigation_status = "idle";
    state_summary_.manipulation_status = "unknown";
    state_summary_.perception_status = "not_connected";
    state_summary_.safety_status = "normal";
    state_summary_.location_name.clear();
    state_summary_.marker_name.clear();
    state_summary_.task_running = false;
    state_summary_.navigation_running = false;
    state_summary_.arm_busy = false;
    state_summary_.body_busy = false;
    state_summary_.estop = false;
    state_summary_.low_battery = false;
    state_summary_.battery_percent = -1.0F;
    state_summary_.warnings.clear();
    state_summary_.errors.clear();
    active_request_id_.clear();
    active_request_origin_.clear();
    service_cancel_request_id_.clear();
    service_cancel_reason_.clear();
    command_in_progress_ = false;
  }

  // 加载业务位置名到 marker 的映射。
  void loadLocationMap(const std::vector<std::string> & items)
  {
    location_to_marker_map_.clear();
    for (const auto & item : items) {
      const auto split_pos = item.find(':');
      if (split_pos == std::string::npos) {
        RCLCPP_WARN(get_logger(),
                    "Skip invalid location mapping '%s'. Expected format 'location:marker'.",
                    item.c_str());
        continue;
      }

      const auto location_name = trimCopy(item.substr(0, split_pos));
      const auto marker_name = trimCopy(item.substr(split_pos + 1));
      if (location_name.empty() || marker_name.empty()) {
        RCLCPP_WARN(get_logger(),
                    "Skip invalid location mapping '%s' because location or marker is empty.",
                    item.c_str());
        continue;
      }

      location_to_marker_map_[location_name] = marker_name;
    }
  }

  // 生成统一 request_id，方便日志、Web 和后续 Agent 串联链路。
  std::string generateRequestId()
  {
    const auto count = request_counter_.fetch_add(1, std::memory_order_relaxed) + 1;
    std::stringstream ss;
    ss << "req-" << now().nanoseconds() << "-" << count;
    return ss.str();
  }

  // 从位置名解析到底层 marker。
  std::optional<std::string> resolveLocationToMarker(
    const std::string & location_name,
    const bool allow_fallback_to_marker)
  {
    const auto iter = location_to_marker_map_.find(location_name);
    if (iter != location_to_marker_map_.end()) {
      return iter->second;
    }
    if (allow_fallback_to_marker) {
      return location_name;
    }
    return std::nullopt;
  }

  // 判断当前是否已有业务请求在执行。
  bool isCommandInProgress()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return command_in_progress_;
  }

  // 开始一个新的业务请求时刷新统一状态。
  void markCommandStarted(
    const std::string & request_id,
    const std::string & skill_name,
    const std::string & target_name,
    const std::string & entrypoint)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    command_in_progress_ = true;
    active_request_id_ = request_id;
    active_request_origin_ = entrypoint;
    service_cancel_request_id_.clear();
    service_cancel_reason_.clear();
    state_summary_.stamp = now();
    state_summary_.robot_mode = "mission";
    state_summary_.active_entrypoint = entrypoint;
    state_summary_.active_skill_name = skill_name;
    state_summary_.active_step_name.clear();
    state_summary_.task_running = true;
    state_summary_.warnings.clear();
    state_summary_.errors.clear();

    // 对“任务技能”和“导航技能”分别填充更具体的状态。
    if (isTaskSkillAlias(skill_name) || (!isNavigationSkillAlias(skill_name) && target_name.empty())) {
      state_summary_.active_task_name = skill_name;
    } else {
      state_summary_.active_task_name.clear();
    }
  }

  // 结束当前请求后更新状态。
  void markCommandFinished(
    const bool success,
    const std::string & message,
    const bool keep_navigation_fields)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    command_in_progress_ = false;
    active_request_id_.clear();
    active_request_origin_.clear();
    service_cancel_request_id_.clear();
    service_cancel_reason_.clear();
    state_summary_.stamp = now();
    state_summary_.robot_mode = "idle";
    state_summary_.active_entrypoint = "/jaka_lumi_business_gateway";
    state_summary_.active_task_name.clear();
    state_summary_.active_skill_name.clear();
    state_summary_.active_step_name.clear();
    state_summary_.task_running = false;
    state_summary_.arm_busy = false;
    state_summary_.body_busy = false;

    if (!keep_navigation_fields) {
      state_summary_.navigation_status = "idle";
      state_summary_.navigation_running = false;
      state_summary_.location_name.clear();
      state_summary_.marker_name.clear();
    }

    if (success) {
      state_summary_.errors.clear();
      state_summary_.warnings.clear();
    } else {
      state_summary_.errors = {message};
    }
  }

  // 在统一状态里更新导航相关字段。
  void updateNavigationState(
    const std::string & location_name,
    const std::string & marker_name,
    const std::string & navigation_status)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_summary_.stamp = now();
    state_summary_.location_name = location_name;
    state_summary_.marker_name = marker_name;
    state_summary_.navigation_status = navigation_status;
    state_summary_.navigation_running = (navigation_status == "running");
    state_summary_.robot_mode = state_summary_.task_running ? "mission" : "idle";
  }

  // 更新当前步骤名，方便对外做细粒度展示。
  void updateActiveStepName(const std::string & step_name)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_summary_.stamp = now();
    state_summary_.active_step_name = step_name;
  }

  // 把状态字符串 `/jaka_lumi_agv/state` 解析回统一状态摘要。
  void agvStateCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    const auto move_status = extractKeyValue(msg->data, "move_status");
    const auto move_target = extractKeyValue(msg->data, "move_target");
    const auto estop = extractKeyValue(msg->data, "estop");

    std::lock_guard<std::mutex> lock(state_mutex_);
    state_summary_.stamp = now();

    if (move_status.has_value()) {
      state_summary_.navigation_status = *move_status;
      state_summary_.navigation_running = (*move_status == "running");
    }
    if (move_target.has_value()) {
      state_summary_.marker_name = *move_target;
    }
    if (estop.has_value()) {
      state_summary_.estop = (*estop == "1" || *estop == "true");
      state_summary_.safety_status = state_summary_.estop ? "estop" : "normal";
    }
  }

  // 构造统一业务反馈。
  jaka_lumi_app_interfaces::msg::SkillExecutionState makeFeedback(
    const std::string & request_id,
    const std::string & skill_name,
    const std::string & target_name,
    const std::string & phase,
    const int32_t step_index,
    const int32_t total_steps,
    const bool accepted,
    const bool running,
    const bool success,
    const std::string & message) const
  {
    jaka_lumi_app_interfaces::msg::SkillExecutionState feedback;
    feedback.stamp = now();
    feedback.request_id = request_id;
    feedback.skill_name = skill_name;
    feedback.target_name = target_name;
    feedback.phase = phase;
    feedback.step_index = step_index;
    feedback.total_steps = total_steps;
    feedback.accepted = accepted;
    feedback.running = running;
    feedback.success = success;
    feedback.message = message;
    return feedback;
  }

  // RunNamedSkill 的接收前校验。
  rclcpp_action::GoalResponse handleRunNamedSkillGoal(
    const rclcpp_action::GoalUUID & /*uuid*/,
    std::shared_ptr<const RunNamedSkill::Goal> goal)
  {
    if (goal->skill_name.empty()) {
      RCLCPP_WARN(get_logger(), "Rejected RunNamedSkill because skill_name is empty");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (isCommandInProgress()) {
      RCLCPP_WARN(get_logger(), "Rejected RunNamedSkill because another business command is running");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // RunNamedSkill 的取消回调，只表示业务网关愿意接收取消请求。
  rclcpp_action::CancelResponse handleRunNamedSkillCancel(
    const std::shared_ptr<GoalHandleRunNamedSkill> /*goal_handle*/)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  // RunNamedSkill 被接受后放到独立线程执行，避免阻塞 executor。
  void handleRunNamedSkillAccepted(const std::shared_ptr<GoalHandleRunNamedSkill> goal_handle)
  {
    std::thread{std::bind(&JakaLumiBusinessGateway::executeRunNamedSkill, this, std::placeholders::_1), goal_handle}.detach();
  }

  // NavigateToLocation 的接收前校验。
  rclcpp_action::GoalResponse handleNavigateGoal(
    const rclcpp_action::GoalUUID & /*uuid*/,
    std::shared_ptr<const NavigateToLocation::Goal> goal)
  {
    if (goal->location_name.empty()) {
      RCLCPP_WARN(get_logger(), "Rejected NavigateToLocation because location_name is empty");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (isCommandInProgress()) {
      RCLCPP_WARN(get_logger(), "Rejected NavigateToLocation because another business command is running");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // NavigateToLocation 的取消回调。
  rclcpp_action::CancelResponse handleNavigateCancel(
    const std::shared_ptr<GoalHandleNavigateToLocation> /*goal_handle*/)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  // NavigateToLocation 被接受后放到独立线程执行。
  void handleNavigateAccepted(const std::shared_ptr<GoalHandleNavigateToLocation> goal_handle)
  {
    std::thread{std::bind(&JakaLumiBusinessGateway::executeNavigateToLocation, this, std::placeholders::_1), goal_handle}.detach();
  }

  // QueryRobotState 服务：返回当前缓存的统一状态摘要。
  void queryRobotStateCallback(
    const std::shared_ptr<QueryRobotState::Request> request,
    std::shared_ptr<QueryRobotState::Response> response)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    response->success = true;
    response->message = "state summary ready";
    response->state = state_summary_;
    response->state.stamp = now();
    if (!request->include_warnings) {
      response->state.warnings.clear();
    }
  }

  // CancelCurrentTask 服务：统一取消当前业务请求。
  void cancelCurrentTaskCallback(
    const std::shared_ptr<CancelCurrentTask::Request> request,
    std::shared_ptr<CancelCurrentTask::Response> response)
  {
    std::shared_ptr<TaskClientGoalHandle> task_goal_handle;
    std::shared_ptr<AgvClientGoalHandle> agv_goal_handle;
    std::string canceled_entrypoint;
    std::string active_request_id;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!command_in_progress_) {
        response->accepted = false;
        response->canceled_entrypoint = "/jaka_lumi_business_gateway";
        response->message = "no active business command";
        return;
      }

      active_request_id = active_request_id_;
      canceled_entrypoint = active_request_origin_;
      service_cancel_request_id_ = active_request_id_;
      service_cancel_reason_ = request->reason.empty() ? "cancel_current_task service called" : request->reason;
      task_goal_handle = active_task_goal_handle_;
      agv_goal_handle = active_agv_goal_handle_;
    }

    // 先尝试取消当前激活的下游 action goal。
    if (task_goal_handle) {
      task_client_->async_cancel_goal(task_goal_handle);
    }
    if (agv_goal_handle) {
      agv_client_->async_cancel_goal(agv_goal_handle);
    }

    // 如果要求停运动，再额外转发到底盘 cancel_task 服务。
    if (request->stop_motion && agv_cancel_client_->wait_for_service(std::chrono::milliseconds(500))) {
      auto trigger_request = std::make_shared<std_srvs::srv::Trigger::Request>();
      agv_cancel_client_->async_send_request(trigger_request);
    }

    response->accepted = true;
    response->canceled_entrypoint = canceled_entrypoint;
    response->message = "cancel request forwarded";
  }

  // 执行 RunNamedSkill：根据 skill_name 把请求路由到任务或导航。
  void executeRunNamedSkill(const std::shared_ptr<GoalHandleRunNamedSkill> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    const auto request_id = generateRequestId();
    auto result = std::make_shared<RunNamedSkill::Result>();

    // 先根据 skill_name 判断路由目标。
    if (goal->dry_run) {
      result->success = true;
      result->request_id = request_id;
      result->executed_entrypoint = "/jaka_lumi_business_gateway";
      result->message = "dry-run accepted by business gateway";
      result->failed_stage.clear();
      goal_handle->succeed(result);
      return;
    }

    // 导航类技能直接复用内部导航执行函数。
    if (isNavigationSkillAlias(goal->skill_name)) {
      executeBusinessNavigation(
        goal_handle,
        request_id,
        goal->skill_name,
        goal->target_name,
        goal->target_name,
        true,
        goal->timeout_sec,
        result);
      return;
    }

    // 任务类技能有两种常见输入：
    // 1. skill_name 是别名，如 run_task，target_name 才是真正任务名
    // 2. skill_name 本身就是业务任务名，target_name 为空
    const std::string task_name =
      isTaskSkillAlias(goal->skill_name) ? goal->target_name : goal->skill_name;

    if (task_name.empty()) {
      result->success = false;
      result->request_id = request_id;
      result->executed_entrypoint = "/jaka_lumi_business_gateway";
      result->message = "task skill requires a non-empty task name";
      result->failed_stage = "validation";
      goal_handle->abort(result);
      return;
    }

    executeBusinessTask(goal_handle, request_id, goal->skill_name, task_name, goal->timeout_sec, result);
  }

  // 执行独立的 NavigateToLocation action。
  void executeNavigateToLocation(const std::shared_ptr<GoalHandleNavigateToLocation> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    const auto request_id = generateRequestId();
    auto result = std::make_shared<NavigateToLocation::Result>();

    if (goal->dry_run) {
      const auto resolved_marker = resolveLocationToMarker(goal->location_name, goal->allow_fallback_to_marker);
      if (!resolved_marker.has_value()) {
        result->success = false;
        result->resolved_location_name = goal->location_name;
        result->resolved_marker_name.clear();
        result->message = "location could not be resolved in dry-run";
        goal_handle->abort(result);
        return;
      }

      result->success = true;
      result->resolved_location_name = goal->location_name;
      result->resolved_marker_name = *resolved_marker;
      result->message = "dry-run accepted by business gateway";
      goal_handle->succeed(result);
      return;
    }

    executeBusinessNavigation(
      goal_handle,
      request_id,
      "navigate_to",
      goal->location_name,
      goal->location_name,
      goal->allow_fallback_to_marker,
      goal->timeout_sec,
      result);
  }

  // RunNamedSkill -> TaskOrchestrator 的桥接实现。
  void executeBusinessTask(
    const std::shared_ptr<GoalHandleRunNamedSkill> & goal_handle,
    const std::string & request_id,
    const std::string & skill_name,
    const std::string & task_name,
    const float timeout_sec,
    const std::shared_ptr<RunNamedSkill::Result> & result)
  {
    markCommandStarted(request_id, skill_name, task_name, run_task_action_name_);
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_summary_.active_task_name = task_name;
    }

    if (!task_client_->wait_for_action_server(std::chrono::seconds(2))) {
      result->success = false;
      result->request_id = request_id;
      result->executed_entrypoint = run_task_action_name_;
      result->message = "task orchestrator action server is unavailable";
      result->failed_stage = "wait_for_server";
      markCommandFinished(false, result->message, true);
      goal_handle->abort(result);
      return;
    }

    TaskAction::Goal task_goal;
    task_goal.task_name = task_name;
    task_goal.dry_run = false;

    rclcpp_action::Client<TaskAction>::SendGoalOptions options;
    options.feedback_callback =
      [this, goal_handle, request_id, skill_name, task_name](
      TaskClientGoalHandle::SharedPtr /*unused*/,
      const std::shared_ptr<const TaskAction::Feedback> feedback) {
        updateActiveStepName(feedback->step_name);
        auto gateway_feedback = std::make_shared<RunNamedSkill::Feedback>();
        gateway_feedback->state = makeFeedback(
          request_id,
          skill_name,
          task_name,
          feedback->status,
          feedback->step_index,
          feedback->total_steps,
          true,
          true,
          false,
          feedback->step_name + " [" + feedback->step_type + "]");
        goal_handle->publish_feedback(gateway_feedback);
      };

    auto goal_future = task_client_->async_send_goal(task_goal, options);
    if (!waitFutureReady(goal_future, std::chrono::seconds(2))) {
      result->success = false;
      result->request_id = request_id;
      result->executed_entrypoint = run_task_action_name_;
      result->message = "timed out while sending task goal";
      result->failed_stage = "send_goal";
      markCommandFinished(false, result->message, true);
      goal_handle->abort(result);
      return;
    }

    const auto task_goal_handle = goal_future.get();
    if (!task_goal_handle) {
      result->success = false;
      result->request_id = request_id;
      result->executed_entrypoint = run_task_action_name_;
      result->message = "task goal was rejected by orchestrator";
      result->failed_stage = "goal_rejected";
      markCommandFinished(false, result->message, true);
      goal_handle->abort(result);
      return;
    }

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      active_task_goal_handle_ = task_goal_handle;
    }

    auto result_future = task_client_->async_get_result(task_goal_handle);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(
      timeout_sec > 0.0F ? static_cast<int>(timeout_sec * 1000.0F) : 300000);
    bool canceled_by_service = false;

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        task_client_->async_cancel_goal(task_goal_handle);
      }

      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!service_cancel_request_id_.empty() && service_cancel_request_id_ == request_id) {
          task_client_->async_cancel_goal(task_goal_handle);
          canceled_by_service = true;
        }
      }

      if (waitFutureReady(result_future, std::chrono::milliseconds(200))) {
        break;
      }

      if (std::chrono::steady_clock::now() > deadline) {
        task_client_->async_cancel_goal(task_goal_handle);
        result->success = false;
        result->request_id = request_id;
        result->executed_entrypoint = run_task_action_name_;
        result->message = "task execution timed out";
        result->failed_stage = "timeout";
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          active_task_goal_handle_.reset();
        }
        markCommandFinished(false, result->message, true);
        goal_handle->abort(result);
        return;
      }
    }

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      active_task_goal_handle_.reset();
    }

    const auto wrapped_result = result_future.get();
    result->request_id = request_id;
    result->executed_entrypoint = run_task_action_name_;

    if (wrapped_result.code == rclcpp_action::ResultCode::SUCCEEDED && wrapped_result.result->success) {
      result->success = true;
      result->message = wrapped_result.result->message;
      result->failed_stage.clear();
      markCommandFinished(true, result->message, true);
      goal_handle->succeed(result);
      return;
    }

    result->success = false;
    result->message = wrapped_result.result ? wrapped_result.result->message : "task failed";
    result->failed_stage = wrapped_result.result ? wrapped_result.result->failed_step : "unknown";

    if (canceled_by_service) {
      result->message = "task canceled by cancel_current_task service";
    }

    markCommandFinished(false, result->message, true);

    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
    } else {
      goal_handle->abort(result);
    }
  }

  // 统一封装导航桥接逻辑。
  template<typename GoalHandleT, typename ResultT>
  void executeBusinessNavigation(
    const std::shared_ptr<GoalHandleT> & goal_handle,
    const std::string & request_id,
    const std::string & skill_name,
    const std::string & location_name,
    const std::string & target_name,
    const bool allow_fallback_to_marker,
    const float timeout_sec,
    const std::shared_ptr<ResultT> & result)
  {
    const auto resolved_marker = resolveLocationToMarker(location_name, allow_fallback_to_marker);
    if (!resolved_marker.has_value()) {
      result->success = false;
      if constexpr (std::is_same_v<ResultT, NavigateToLocation::Result>) {
        result->resolved_location_name = location_name;
        result->resolved_marker_name.clear();
      } else {
        result->request_id = request_id;
        result->executed_entrypoint = move_to_marker_action_name_;
        result->failed_stage = "location_resolution";
      }
      result->message = "location name could not be resolved to marker";
      goal_handle->abort(result);
      return;
    }

    markCommandStarted(request_id, skill_name, target_name, move_to_marker_action_name_);
    updateNavigationState(location_name, *resolved_marker, "running");

    if (!agv_client_->wait_for_action_server(std::chrono::seconds(2))) {
      result->success = false;
      result->message = "AGV move_to_marker action server is unavailable";
      if constexpr (std::is_same_v<ResultT, NavigateToLocation::Result>) {
        result->resolved_location_name = location_name;
        result->resolved_marker_name = *resolved_marker;
      } else {
        result->request_id = request_id;
        result->executed_entrypoint = move_to_marker_action_name_;
        result->failed_stage = "wait_for_server";
      }
      markCommandFinished(false, result->message, true);
      goal_handle->abort(result);
      return;
    }

    AgvAction::Goal agv_goal;
    agv_goal.marker_name = *resolved_marker;

    rclcpp_action::Client<AgvAction>::SendGoalOptions options;
    options.feedback_callback =
      [this, goal_handle, request_id, skill_name, target_name, location_name](
      AgvClientGoalHandle::SharedPtr /*unused*/,
      const std::shared_ptr<const AgvAction::Feedback> feedback) {
        updateActiveStepName("navigate");
        updateNavigationState(location_name, feedback->move_target, feedback->move_status);

        if constexpr (std::is_same_v<GoalHandleT, GoalHandleRunNamedSkill>) {
          auto gateway_feedback = std::make_shared<RunNamedSkill::Feedback>();
          gateway_feedback->state = makeFeedback(
            request_id,
            skill_name,
            target_name,
            feedback->move_status,
            1,
            1,
            true,
            true,
            false,
            "move_target=" + feedback->move_target);
          goal_handle->publish_feedback(gateway_feedback);
        } else {
          auto gateway_feedback = std::make_shared<NavigateToLocation::Feedback>();
          gateway_feedback->state = makeFeedback(
            request_id,
            "navigate_to",
            target_name,
            feedback->move_status,
            1,
            1,
            true,
            true,
            false,
            "move_target=" + feedback->move_target);
          goal_handle->publish_feedback(gateway_feedback);
        }
      };

    auto goal_future = agv_client_->async_send_goal(agv_goal, options);
    if (!waitFutureReady(goal_future, std::chrono::seconds(2))) {
      result->success = false;
      result->message = "timed out while sending AGV goal";
      if constexpr (std::is_same_v<ResultT, NavigateToLocation::Result>) {
        result->resolved_location_name = location_name;
        result->resolved_marker_name = *resolved_marker;
      } else {
        result->request_id = request_id;
        result->executed_entrypoint = move_to_marker_action_name_;
        result->failed_stage = "send_goal";
      }
      markCommandFinished(false, result->message, true);
      goal_handle->abort(result);
      return;
    }

    const auto agv_goal_handle = goal_future.get();
    if (!agv_goal_handle) {
      result->success = false;
      result->message = "AGV goal was rejected";
      if constexpr (std::is_same_v<ResultT, NavigateToLocation::Result>) {
        result->resolved_location_name = location_name;
        result->resolved_marker_name = *resolved_marker;
      } else {
        result->request_id = request_id;
        result->executed_entrypoint = move_to_marker_action_name_;
        result->failed_stage = "goal_rejected";
      }
      markCommandFinished(false, result->message, true);
      goal_handle->abort(result);
      return;
    }

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      active_agv_goal_handle_ = agv_goal_handle;
    }

    auto result_future = agv_client_->async_get_result(agv_goal_handle);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(
      timeout_sec > 0.0F ? static_cast<int>(timeout_sec * 1000.0F) : 300000);
    bool canceled_by_service = false;

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        agv_client_->async_cancel_goal(agv_goal_handle);
      }

      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!service_cancel_request_id_.empty() && service_cancel_request_id_ == request_id) {
          agv_client_->async_cancel_goal(agv_goal_handle);
          canceled_by_service = true;
        }
      }

      if (waitFutureReady(result_future, std::chrono::milliseconds(200))) {
        break;
      }

      if (std::chrono::steady_clock::now() > deadline) {
        agv_client_->async_cancel_goal(agv_goal_handle);
        result->success = false;
        result->message = "navigation timed out";
        if constexpr (std::is_same_v<ResultT, NavigateToLocation::Result>) {
          result->resolved_location_name = location_name;
          result->resolved_marker_name = *resolved_marker;
        } else {
          result->request_id = request_id;
          result->executed_entrypoint = move_to_marker_action_name_;
          result->failed_stage = "timeout";
        }
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          active_agv_goal_handle_.reset();
        }
        updateNavigationState(location_name, *resolved_marker, "failed");
        markCommandFinished(false, result->message, true);
        goal_handle->abort(result);
        return;
      }
    }

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      active_agv_goal_handle_.reset();
    }

    const auto wrapped_result = result_future.get();

    if constexpr (std::is_same_v<ResultT, NavigateToLocation::Result>) {
      result->resolved_location_name = location_name;
      result->resolved_marker_name = *resolved_marker;
    } else {
      result->request_id = request_id;
      result->executed_entrypoint = move_to_marker_action_name_;
      result->failed_stage.clear();
    }

    if (wrapped_result.code == rclcpp_action::ResultCode::SUCCEEDED &&
        wrapped_result.result && wrapped_result.result->success)
    {
      result->success = true;
      result->message = wrapped_result.result->message;
      updateNavigationState(location_name, *resolved_marker, "succeeded");
      markCommandFinished(true, result->message, true);
      goal_handle->succeed(result);
      return;
    }

    result->success = false;
    result->message = wrapped_result.result ? wrapped_result.result->message : "navigation failed";
    if constexpr (!std::is_same_v<ResultT, NavigateToLocation::Result>) {
      result->failed_stage = "navigation";
    }

    if (canceled_by_service) {
      result->message = "navigation canceled by cancel_current_task service";
      updateNavigationState(location_name, *resolved_marker, "canceled");
    } else if (goal_handle->is_canceling()) {
      updateNavigationState(location_name, *resolved_marker, "canceled");
    } else {
      updateNavigationState(location_name, *resolved_marker, "failed");
    }

    markCommandFinished(false, result->message, true);

    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
    } else {
      goal_handle->abort(result);
    }
  }

  // 路由配置。
  std::string run_task_action_name_;
  std::string move_to_marker_action_name_;
  std::string cancel_agv_service_name_;

  // 业务位置映射表。
  std::unordered_map<std::string, std::string> location_to_marker_map_;

  // 对外业务层 action/service。
  rclcpp_action::Server<RunNamedSkill>::SharedPtr run_named_skill_server_;
  rclcpp_action::Server<NavigateToLocation>::SharedPtr navigate_to_location_server_;
  rclcpp::Service<QueryRobotState>::SharedPtr query_robot_state_srv_;
  rclcpp::Service<CancelCurrentTask>::SharedPtr cancel_current_task_srv_;

  // 对内执行层 action/service client。
  rclcpp_action::Client<TaskAction>::SharedPtr task_client_;
  rclcpp_action::Client<AgvAction>::SharedPtr agv_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr agv_cancel_client_;

  // 外部状态输入。
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr agv_state_sub_;

  // 当前正在执行的下游 goal handle。
  std::shared_ptr<TaskClientGoalHandle> active_task_goal_handle_;
  std::shared_ptr<AgvClientGoalHandle> active_agv_goal_handle_;

  // 统一状态缓存与并发控制。
  std::mutex state_mutex_;
  jaka_lumi_app_interfaces::msg::RobotStateSummary state_summary_;
  bool command_in_progress_{false};
  std::string active_request_id_;
  std::string active_request_origin_;
  std::string service_cancel_request_id_;
  std::string service_cancel_reason_;

  // 用原子计数器帮助生成 request_id。
  std::atomic<uint64_t> request_counter_{0};
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<JakaLumiBusinessGateway>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
