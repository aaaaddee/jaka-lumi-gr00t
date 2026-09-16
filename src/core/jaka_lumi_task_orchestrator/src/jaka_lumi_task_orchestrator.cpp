// 中文注释说明：
// 1. 本节点是 JAKA Lumi 的上层任务编排器。
// 2. 它不直接控制底层硬件，而是顺序调用已经跑通的 AGV / 外部轴 / 机械臂 action。
// 3. 当前版本先支持用 JSON 配置定义一个“命名任务”，并通过 RunTask action 触发执行。

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "builtin_interfaces/msg/duration.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "moveit_msgs/action/move_group.hpp"
#include "moveit_msgs/msg/constraints.hpp"
#include "moveit_msgs/msg/joint_constraint.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

#include "jaka_lumi_agv_server/action/move_to_marker.hpp"
#include "jaka_lumi_task_orchestrator/action/run_task.hpp"

#include <nlohmann/json.hpp>

#include <chrono>
#include <cmath>
#include <fstream>
#include <future>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

using json = nlohmann::json;

namespace
{

struct TaskStep
{
  std::string name;
  std::string type;
  std::string group;
  std::string marker;
  std::vector<std::string> joint_names;
  std::vector<double> positions;
  double planning_time_sec{5.0};
  double duration_sec{5.0};
  double timeout_sec{30.0};
};

builtin_interfaces::msg::Duration secondsToDurationMsg(double seconds)
{
  builtin_interfaces::msg::Duration duration_msg;
  const auto sec_part = static_cast<int32_t>(std::floor(seconds));
  const auto nanosec_part = static_cast<uint32_t>((seconds - sec_part) * 1e9);
  duration_msg.sec = sec_part;
  duration_msg.nanosec = nanosec_part;
  return duration_msg;
}

template<typename FutureT>
bool waitForFuture(FutureT & future, const std::chrono::milliseconds timeout)
{
  return future.wait_for(timeout) == std::future_status::ready;
}

}  // namespace

class JakaLumiTaskOrchestrator : public rclcpp::Node
{
public:
  using RunTask = jaka_lumi_task_orchestrator::action::RunTask;
  using GoalHandleRunTask = rclcpp_action::ServerGoalHandle<RunTask>;
  using MoveToMarker = jaka_lumi_agv_server::action::MoveToMarker;
  using GoalHandleMoveToMarker = rclcpp_action::ClientGoalHandle<MoveToMarker>;
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandleFollowJointTrajectory = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;
  using MoveGroup = moveit_msgs::action::MoveGroup;
  using GoalHandleMoveGroup = rclcpp_action::ClientGoalHandle<MoveGroup>;

  JakaLumiTaskOrchestrator()
  : Node("jaka_lumi_task_orchestrator")
  {
    task_config_path_ = declare_parameter<std::string>(
      "task_config_path",
      "/tmp/jaka_lumi_task_orchestrator_tasks.json");

    loadTasks(task_config_path_);

    agv_client_ = rclcpp_action::create_client<MoveToMarker>(this, "/jaka_lumi_agv/move_to_marker");
    body_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
      this, "/jaka_lumi_body_controller/follow_joint_trajectory");
    arm_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
      this, "/jaka_lumi_minicobo_arm_controller/follow_joint_trajectory");
    move_group_client_ = rclcpp_action::create_client<MoveGroup>(this, "/move_action");

    action_server_ = rclcpp_action::create_server<RunTask>(
      this,
      "/jaka_lumi_task_orchestrator/run_task",
      std::bind(&JakaLumiTaskOrchestrator::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&JakaLumiTaskOrchestrator::handleCancel, this, std::placeholders::_1),
      std::bind(&JakaLumiTaskOrchestrator::handleAccepted, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "JAKA Lumi task orchestrator ready, task_config_path=%s, loaded_tasks=%zu",
      task_config_path_.c_str(),
      tasks_.size());
  }

private:
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & /*uuid*/,
    std::shared_ptr<const RunTask::Goal> goal)
  {
    if (goal->task_name.empty()) {
      RCLCPP_WARN(get_logger(), "Rejected RunTask goal because task_name is empty");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (tasks_.find(goal->task_name) == tasks_.end()) {
      RCLCPP_WARN(get_logger(), "Rejected RunTask goal because task '%s' is not defined", goal->task_name.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandleRunTask> /*goal_handle*/)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandleRunTask> goal_handle)
  {
    std::thread{std::bind(&JakaLumiTaskOrchestrator::executeTask, this, std::placeholders::_1), goal_handle}.detach();
  }

  void executeTask(const std::shared_ptr<GoalHandleRunTask> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    const auto task_iter = tasks_.find(goal->task_name);
    auto result = std::make_shared<RunTask::Result>();

    if (task_iter == tasks_.end()) {
      result->success = false;
      result->message = "task not found";
      goal_handle->abort(result);
      return;
    }

    const auto & steps = task_iter->second;
    for (std::size_t index = 0; index < steps.size(); ++index) {
      if (goal_handle->is_canceling()) {
        result->success = false;
        result->message = "task canceled by client";
        result->failed_step = steps[index].name;
        goal_handle->canceled(result);
        return;
      }

      const auto & step = steps[index];
      publishFeedback(goal_handle, index, steps.size(), step, "started");

      bool success = false;
      std::string message;
      if (goal->dry_run) {
        success = true;
        message = "dry-run step";
      } else if (step.type == "agv_move") {
        success = executeAgvMove(step, message);
      } else if (step.type == "body_move") {
        success = executeFollowJointTrajectory(step, body_client_, body_joint_names_, message);
      } else if (step.type == "arm_move") {
        success = executeFollowJointTrajectory(step, arm_client_, arm_joint_names_, message);
      } else if (step.type == "moveit_joint_move") {
        success = executeMoveItJointMove(step, message);
      } else if (step.type == "sleep") {
        std::this_thread::sleep_for(std::chrono::duration<double>(step.duration_sec));
        success = true;
        message = "sleep finished";
      } else {
        success = false;
        message = "unsupported step type: " + step.type;
      }

      publishFeedback(goal_handle, index, steps.size(), step, success ? "succeeded" : "failed");

      if (!success) {
        result->success = false;
        result->message = message;
        result->failed_step = step.name;
        goal_handle->abort(result);
        return;
      }
    }

    result->success = true;
    result->message = "task completed";
    result->failed_step = "";
    goal_handle->succeed(result);
  }

  void publishFeedback(
    const std::shared_ptr<GoalHandleRunTask> & goal_handle,
    const std::size_t index,
    const std::size_t total_steps,
    const TaskStep & step,
    const std::string & status)
  {
    auto feedback = std::make_shared<RunTask::Feedback>();
    feedback->step_index = static_cast<int32_t>(index + 1);
    feedback->total_steps = static_cast<int32_t>(total_steps);
    feedback->step_name = step.name;
    feedback->step_type = step.type;
    feedback->status = status;
    goal_handle->publish_feedback(feedback);
  }

  bool executeAgvMove(const TaskStep & step, std::string & message)
  {
    if (!agv_client_->wait_for_action_server(std::chrono::seconds(2))) {
      message = "AGV action server is unavailable";
      return false;
    }

    MoveToMarker::Goal goal_msg;
    goal_msg.marker_name = step.marker;

    auto goal_future = agv_client_->async_send_goal(goal_msg);
    if (!waitForFuture(goal_future, std::chrono::seconds(2))) {
      message = "Timed out while sending AGV goal";
      return false;
    }

    auto goal_handle = goal_future.get();
    if (!goal_handle) {
      message = "AGV goal was rejected";
      return false;
    }

    auto result_future = agv_client_->async_get_result(goal_handle);
    const auto timeout = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(step.timeout_sec));
    if (!waitForFuture(result_future, timeout)) {
      agv_client_->async_cancel_goal(goal_handle);
      message = "Timed out while waiting AGV result";
      return false;
    }

    const auto wrapped_result = result_future.get();
    if (wrapped_result.code != rclcpp_action::ResultCode::SUCCEEDED) {
      message = "AGV result code is not SUCCEEDED";
      return false;
    }
    if (!wrapped_result.result->success) {
      message = wrapped_result.result->message;
      return false;
    }

    message = wrapped_result.result->message;
    return true;
  }

  bool executeFollowJointTrajectory(
    const TaskStep & step,
    const rclcpp_action::Client<FollowJointTrajectory>::SharedPtr & client,
    const std::vector<std::string> & joint_names,
    std::string & message)
  {
    if (step.positions.size() != joint_names.size()) {
      message = "step positions size does not match joint count";
      return false;
    }

    if (!client->wait_for_action_server(std::chrono::seconds(2))) {
      message = "trajectory action server is unavailable";
      return false;
    }

    FollowJointTrajectory::Goal goal_msg;
    goal_msg.trajectory.joint_names = joint_names;
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = step.positions;
    point.time_from_start = secondsToDurationMsg(step.duration_sec);
    goal_msg.trajectory.points.push_back(point);

    auto goal_future = client->async_send_goal(goal_msg);
    if (!waitForFuture(goal_future, std::chrono::seconds(2))) {
      message = "Timed out while sending trajectory goal";
      return false;
    }

    auto goal_handle = goal_future.get();
    if (!goal_handle) {
      message = "trajectory goal was rejected";
      return false;
    }

    auto result_future = client->async_get_result(goal_handle);
    const auto timeout = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(step.timeout_sec));
    if (!waitForFuture(result_future, timeout)) {
      client->async_cancel_goal(goal_handle);
      message = "Timed out while waiting trajectory result";
      return false;
    }

    const auto wrapped_result = result_future.get();
    if (wrapped_result.code != rclcpp_action::ResultCode::SUCCEEDED) {
      message = "trajectory result code is not SUCCEEDED";
      return false;
    }
    if (wrapped_result.result->error_code != 0) {
      message = wrapped_result.result->error_string.empty() ?
        "trajectory action returned non-zero error_code" :
        wrapped_result.result->error_string;
      return false;
    }

    message = "trajectory step finished";
    return true;
  }

  bool executeMoveItJointMove(const TaskStep & step, std::string & message)
  {
    if (step.group.empty()) {
      message = "moveit_joint_move step requires group";
      return false;
    }
    if (step.joint_names.empty()) {
      message = "moveit_joint_move step requires joint_names";
      return false;
    }
    if (step.positions.size() != step.joint_names.size()) {
      message = "moveit_joint_move positions size does not match joint_names size";
      return false;
    }

    if (!move_group_client_->wait_for_action_server(std::chrono::seconds(5))) {
      message = "MoveIt /move_action server is unavailable";
      return false;
    }

    MoveGroup::Goal goal_msg;
    auto & request = goal_msg.request;
    request.group_name = step.group;
    request.num_planning_attempts = 10;
    request.allowed_planning_time = step.planning_time_sec;
    request.max_velocity_scaling_factor = 0.1;
    request.max_acceleration_scaling_factor = 0.1;

    moveit_msgs::msg::Constraints goal_constraints;
    goal_constraints.name = step.name;
    for (std::size_t i = 0; i < step.joint_names.size(); ++i) {
      moveit_msgs::msg::JointConstraint joint_constraint;
      joint_constraint.joint_name = step.joint_names[i];
      joint_constraint.position = step.positions[i];
      joint_constraint.tolerance_above = 0.001;
      joint_constraint.tolerance_below = 0.001;
      joint_constraint.weight = 1.0;
      goal_constraints.joint_constraints.push_back(joint_constraint);
    }
    request.goal_constraints.push_back(goal_constraints);

    goal_msg.planning_options.plan_only = false;
    goal_msg.planning_options.look_around = false;
    goal_msg.planning_options.replan = false;

    auto goal_future = move_group_client_->async_send_goal(goal_msg);
    if (!waitForFuture(goal_future, std::chrono::seconds(5))) {
      message = "Timed out while sending MoveIt goal";
      return false;
    }

    auto goal_handle = goal_future.get();
    if (!goal_handle) {
      message = "MoveIt goal was rejected";
      return false;
    }

    auto result_future = move_group_client_->async_get_result(goal_handle);
    const auto timeout = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(step.timeout_sec));
    if (!waitForFuture(result_future, timeout)) {
      move_group_client_->async_cancel_goal(goal_handle);
      message = "Timed out while waiting MoveIt result";
      return false;
    }

    const auto wrapped_result = result_future.get();
    if (wrapped_result.code != rclcpp_action::ResultCode::SUCCEEDED) {
      message = "MoveIt result code is not SUCCEEDED";
      return false;
    }
    if (wrapped_result.result->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      message = "MoveIt returned error_code " + std::to_string(wrapped_result.result->error_code.val);
      return false;
    }

    message = "MoveIt joint move finished";
    return true;
  }

  void loadTasks(const std::string & task_config_path)
  {
    std::ifstream file(task_config_path);
    if (!file.is_open()) {
      throw std::runtime_error("failed to open task config: " + task_config_path);
    }

    json root;
    file >> root;
    if (!root.contains("tasks") || !root["tasks"].is_object()) {
      throw std::runtime_error("task config must contain an object field named 'tasks'");
    }

    tasks_.clear();
    for (const auto & [task_name, steps_json] : root["tasks"].items()) {
      if (!steps_json.is_array()) {
        throw std::runtime_error("task '" + task_name + "' must be an array");
      }

      std::vector<TaskStep> steps;
      for (const auto & step_json : steps_json) {
        TaskStep step;
        step.name = step_json.value("name", "");
        step.type = step_json.value("type", "");
        step.group = step_json.value("group", "");
        step.marker = step_json.value("marker", "");
        step.planning_time_sec = step_json.value("planning_time_sec", 5.0);
        step.duration_sec = step_json.value("duration_sec", 5.0);
        step.timeout_sec = step_json.value("timeout_sec", 30.0);

        if (step.name.empty() || step.type.empty()) {
          throw std::runtime_error("each task step must contain non-empty 'name' and 'type'");
        }

        if (step_json.contains("positions")) {
          if (!step_json["positions"].is_array()) {
            throw std::runtime_error("step positions must be an array");
          }
          for (const auto & value : step_json["positions"]) {
            step.positions.push_back(value.get<double>());
          }
        }

        if (step_json.contains("joint_names")) {
          if (!step_json["joint_names"].is_array()) {
            throw std::runtime_error("step joint_names must be an array");
          }
          for (const auto & value : step_json["joint_names"]) {
            step.joint_names.push_back(value.get<std::string>());
          }
        }

        steps.push_back(std::move(step));
      }

      tasks_[task_name] = std::move(steps);
    }
  }

  std::string task_config_path_;
  std::unordered_map<std::string, std::vector<TaskStep>> tasks_;

  rclcpp_action::Server<RunTask>::SharedPtr action_server_;
  rclcpp_action::Client<MoveToMarker>::SharedPtr agv_client_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr body_client_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr arm_client_;
  rclcpp_action::Client<MoveGroup>::SharedPtr move_group_client_;

  const std::vector<std::string> body_joint_names_{"l_1", "l_2", "l_3", "l_4"};
  const std::vector<std::string> arm_joint_names_{"l_a1", "l_a2", "l_a3", "l_a4", "l_a5", "l_a6"};
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<JakaLumiTaskOrchestrator>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
