// 中文注释说明：
// 1. 本文件实现 JAKA MiniCobo 机械臂的 FollowJointTrajectory 动作服务端，并通过 JAKA SDK 与真实机械臂通信。
// 2. MoveIt 产生的轨迹会被拆成多个 servo_j 指令逐段下发，节点同时发布 /joint_states 反馈真实关节状态。
// 3. 联调时应重点关注 dt、step_num 与 SDK 返回码，它们直接影响轨迹平滑度和执行成功率。

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_srvs/srv/empty.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "jaka_lumi_minicobo_arm_server/JAKAZuRobot.h"
#include "jaka_lumi_minicobo_arm_server/jkerr.h"
#include "jaka_lumi_minicobo_arm_server/jktypes.h"

#include <action_msgs/msg/goal_status_array.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include "rclcpp_action/rclcpp_action.hpp"

#include <string>
#include <map>
#include <thread>
using namespace std;

JAKAZuRobot robot;
const double PI = 3.1415926;
// bool in_pos;
// int ret_preempt;
// int ret_inPos;

typedef rclcpp_action::Server<control_msgs::action::FollowJointTrajectory> Server;
rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_states_pub;

// Map error codes to messages
map<int, string> mapErr = {
    {2,   "ERR_FUCTION_CALL_ERROR"},
    {-1,  "ERR_INVALID_HANDLER"},
    {-2,  "ERR_INVALID_PARAMETER"},
    {-3,  "ERR_COMMUNICATION_ERR"},
    {-4,  "ERR_KINE_INVERSE_ERR"},
    {-5,  "ERR_EMERGENCY_PRESSED"},
    {-6,  "ERR_NOT_POWERED"},
    {-7,  "ERR_NOT_ENABLED"},
    {-8,  "ERR_DISABLE_SERVOMODE"},
    {-9,  "ERR_NOT_OFF_ENABLE"},
    {-10, "ERR_PROGRAM_IS_RUNNING"},
    {-11, "ERR_CANNOT_OPEN_FILE"},
    {-12, "ERR_MOTION_ABNORMAL"}
};

// SDK 返回码转可读文本：
// 便于在日志里快速判断失败阶段，而不是只看到一个裸数字。
string sdkStatusToString(int code)
{
    auto it = mapErr.find(code);
    if (it != mapErr.end()) {
        return it->second;
    }
    if (code == 0) {
        return "SUCCESS";
    }
    return "UNKNOWN_ERROR";
}

// 到位判断函数：
// 1. 通过 JAKA SDK 读取当前真实关节角。
// 2. 逐轴比较当前角度与目标角度是否落在容差内。
// 3. 返回整个 6 轴是否全部到位的综合结果。
bool jointStates(const JointValue &joint_pose)
{
    // 读取真实关节角，并与目标姿态逐轴比较判断是否已经到位。
    // RobotStatus robotstatus;
    JointValue joint_position;
    // robot.get_robot_status(&robotstatus);
    robot.get_joint_position(&joint_position);

    bool joint_state = true;
    for (int i = 0; i < 6; i++)
    {
        // double actual_deg = robotstatus.joint_position[i] * 180.0 / PI;
        double actual_deg = joint_position.jVal[i] * 180.0 / PI;
        double target_deg = joint_pose.jVal[i] * 180.0 / PI;
        // 这里使用 +/-0.2 度作为到位容差，适用于演示场景。
        bool ret = (target_deg - 0.2 < actual_deg) && (actual_deg < target_deg + 0.2);
        joint_state = joint_state && ret;
    }

    RCLCPP_INFO(rclcpp::get_logger("jointStates"), 
                "Whether the robot has reached the target position: %d", joint_state);
    return joint_state;
}

// 轨迹目标执行回调：
// 1. 打开 servo 模式，准备接收连续 servo_j 指令。
// 2. 遍历 MoveIt 下发的轨迹点，将相邻时间差换算为 step_num。
// 3. 逐点调用 SDK 的 servo_j，并在最后持续查询是否到达最终目标。
// 4. 到位后关闭 servo 模式并向动作客户端返回成功。
void goalCb(const shared_ptr<rclcpp_action::ServerGoalHandle<control_msgs::action::FollowJointTrajectory>> goal_handle)
{
    // 进入伺服模式后，后续 servo_j 指令才会被控制器接受。
    int servo_enable_res = robot.servo_move_enable(true);
    RCLCPP_INFO(rclcpp::get_logger("goalCb"),
                "servo_move_enable(true) -> %d (%s)",
                servo_enable_res, sdkStatusToString(servo_enable_res).c_str());
    if (servo_enable_res != 0) {
        goal_handle->abort(make_shared<control_msgs::action::FollowJointTrajectory::Result>());
        return;
    }

    // Retrieve the trajectory from the goal
    auto goal = goal_handle->get_goal();
    const auto &traj = goal->trajectory;
    int point_num = traj.points.size();
    RCLCPP_INFO(rclcpp::get_logger("goalCb"), "number of points: %d", point_num);

    if (point_num == 0)
    {
        RCLCPP_ERROR(rclcpp::get_logger("goalCb"), "Trajectory has no points. Aborting goal.");
        goal_handle->abort(make_shared<control_msgs::action::FollowJointTrajectory::Result>());
        return;
    }

    float lastDuration = 0.0;
    JointValue joint_pose;
    bool command_sent = false;

    // 逐点发送轨迹。这里必须从第 0 个点开始，否则单点轨迹会被直接跳过，
    // 动作层看起来成功，但底层实际上没有收到任何 servo_j 指令。
    for (int i = 0; i < point_num; i++)
    {
        if (traj.points[i].positions.size() < 6) {
            RCLCPP_ERROR(rclcpp::get_logger("goalCb"),
                         "Trajectory point %d has fewer than 6 joints. Aborting goal.", i);
            robot.servo_move_enable(false);
            goal_handle->abort(make_shared<control_msgs::action::FollowJointTrajectory::Result>());
            return;
        }

        // Grab the positions from the i-th trajectory point
        for (int j = 0; j < 6; j++) {
            joint_pose.jVal[j] = traj.points[i].positions[j];
        }

        // 把轨迹点累计时间转换成秒，并计算相邻点之间的时间差。
        float Duration = static_cast<float>(traj.points[i].time_from_start.sec) +
                         static_cast<float>(traj.points[i].time_from_start.nanosec) * 1e-9;

        // Calculate time delta relative to previous point
        float dt = Duration - lastDuration;
        lastDuration = Duration;

        // step_num 延续 ROS1 版本经验值，按 8ms 控制周期估算插补步数。
        int step_num = static_cast<int>(dt / 0.008f);
        step_num = max(step_num, 1);

        int sdk_res = robot.servo_j(&joint_pose, MoveMode::ABS, step_num);
        if (sdk_res != 0)
        {
            RCLCPP_ERROR(rclcpp::get_logger("goalCb"), "Servo_j Motion Failed, sdk_res=%d", sdk_res);
            RCLCPP_ERROR(rclcpp::get_logger("goalCb"),
                         "servo_j failed detail: %s",
                         sdkStatusToString(sdk_res).c_str());
            robot.servo_move_enable(false);
            goal_handle->abort(make_shared<control_msgs::action::FollowJointTrajectory::Result>());
            return;
        }

        command_sent = true;

        RCLCPP_INFO(rclcpp::get_logger("goalCb"), "The return status of servo_j: %d", sdk_res);
        RCLCPP_INFO(rclcpp::get_logger("goalCb"), 
                    "For point no.: %d, Accepted joint angle: %f %f %f %f %f %f, dt=%f, step_num=%d", i,
                    joint_pose.jVal[0], joint_pose.jVal[1], joint_pose.jVal[2],
                    joint_pose.jVal[3], joint_pose.jVal[4], joint_pose.jVal[5],
                    dt, step_num);

        // // Check if the action was canceled in the middle
        // if (goal_handle->is_canceling())
        // {
        //     // stop motion
        //     robot.motion_abort();
        //     robot.servo_move_enable(false);
        //     RCLCPP_INFO(rclcpp::get_logger("goalCb"), "Servo Mode Disable, motion canceled");
        //     auto result = make_shared<control_msgs::action::FollowJointTrajectory::Result>();
        //     goal_handle->canceled(result);
        //     return;
        // }
    }

    if (!command_sent) {
        RCLCPP_ERROR(rclcpp::get_logger("goalCb"), "No servo_j command was sent. Aborting goal.");
        robot.servo_move_enable(false);
        goal_handle->abort(make_shared<control_msgs::action::FollowJointTrajectory::Result>());
        return;
    }

    // 所有轨迹点发送完毕后，再持续轮询真实关节角直到最终到位。
    while (rclcpp::ok())
    {
        if (jointStates(joint_pose))
        {
            robot.servo_move_enable(false);
            RCLCPP_INFO(rclcpp::get_logger("goalCb"), "Servo Mode Disable: Target Reached");
            RCLCPP_INFO(rclcpp::get_logger("goalCb"), 
                        "==============Motion stops or reaches the target position==============");
            break;
        }

        // if (goal_handle->is_canceling())
        // {
        //     robot.motion_abort();
        //     robot.servo_move_enable(false);
        //     RCLCPP_INFO(rclcpp::get_logger("goalCb"), "Servo Mode Disable");
        //     RCLCPP_INFO(rclcpp::get_logger("goalCb"), 
        //                 "==============Motion stops or was canceled==============");
        //     auto result = make_shared<control_msgs::action::FollowJointTrajectory::Result>();
        //     goal_handle->canceled(result);
        //     return;
        // }

        rclcpp::sleep_for(chrono::milliseconds(500));
    }

    // // After processing all points, check if the goal was canceled
    // if (goal_handle->is_canceling()) {
    //     robot.motion_abort();
    //     robot.servo_move_enable(false);
    //     RCLCPP_INFO(rclcpp::get_logger("goalCb"), "Servo Mode Disabled, Motion Canceled");
    //     auto result = make_shared<control_msgs::action::FollowJointTrajectory::Result>();
    //     goal_handle->canceled(result);
    //     return;
    // }

    // If we get here, it succeeded
    auto result = make_shared<control_msgs::action::FollowJointTrajectory::Result>();
    goal_handle->succeed(result);
    rclcpp::sleep_for(chrono::milliseconds(500));
}

// 关节状态发布函数：
// 读取机械臂当前 6 轴角度并发布到 /joint_states，供 RViz / MoveIt 作为反馈源。
void joint_states_callback(rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr &joint_states_pub)
{
    // 周期发布真实机械臂关节角，供 RViz 和 MoveIt 读取反馈。
    sensor_msgs::msg::JointState joint_msg;
    // RobotStatus robotstatus;
    JointValue joint_position;
    // robot.get_robot_status(&robotstatus);
    robot.get_joint_position(&joint_position);

    for (int i = 0; i < 6; i++)
    {
        // joint_msg.position.push_back(robotstatus.joint_position[i]);
        joint_msg.position.push_back(joint_position.jVal[i]);
        joint_msg.name.push_back("l_a" + to_string(i+1));
    }
    joint_msg.header.stamp = rclcpp::Clock().now();
    joint_states_pub->publish(joint_msg);
}

void sigintHandler(int /*sig*/) {
    // Ctrl+C 处理函数：
    // 这里选择直接触发 ROS shutdown，由主循环自然结束。
    rclcpp::shutdown();
}

int main(int argc, char *argv[])
{
    // 主函数：
    // 1. 初始化 ROS 与 SIGINT 处理。
    // 2. 登录 JAKA 控制器并完成上电/使能/滤波初始化。
    // 3. 启动 FollowJointTrajectory 服务端与 joint_states 周期发布循环。
    setlocale(LC_ALL, "");
    rclcpp::init(argc, argv);
    signal(SIGINT, sigintHandler);
    auto node = rclcpp::Node::make_shared("jaka_lumi_arm_servo_j_server");

    // Read parameters
    // 机械臂控制器 IP 与本体 HTTP 服务 IP 不一定相同。
    // 结合当前仓库中的独立 arm_driver 配置，默认优先使用 192.168.10.91。
    string default_ip = "192.168.10.90";
    string robot_ip = node->declare_parameter("ip", default_ip);

    // 现场已验证当前控制器在 grpc=false 模式下可以成功登录，
    // grpc=true 会因 SDK 与机器人版本不匹配而失败，因此这里固定使用普通登录。
    int login_res = robot.login_in(robot_ip.c_str(), false);
    RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_servo_j_server"),
                "login_in(%s, grpc=false) -> %d (%s)",
                robot_ip.c_str(), login_res, sdkStatusToString(login_res).c_str());
    rclcpp::Rate rate(125);

    // 启动时先关闭伺服，再执行滤波、上电和使能流程，减少初始状态不一致问题。
    int servo_disable_res = robot.servo_move_enable(false);
    RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_servo_j_server"),
                "servo_move_enable(false) -> %d (%s)",
                servo_disable_res, sdkStatusToString(servo_disable_res).c_str());
    rclcpp::sleep_for(chrono::milliseconds(500));

    // Filter param
    int lpf_res = robot.servo_move_use_joint_LPF(0.5);
    RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_servo_j_server"),
                "servo_move_use_joint_LPF(0.5) -> %d (%s)",
                lpf_res, sdkStatusToString(lpf_res).c_str());

    // Power on + enable
    int power_on_res = robot.power_on();
    RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_servo_j_server"),
                "power_on() -> %d (%s)",
                power_on_res, sdkStatusToString(power_on_res).c_str());
    rclcpp::sleep_for(chrono::seconds(8));
    int enable_res = robot.enable_robot();
    RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_servo_j_server"),
                "enable_robot() -> %d (%s)",
                enable_res, sdkStatusToString(enable_res).c_str());
    rclcpp::sleep_for(chrono::seconds(4));

    // Publisher for /joint_states
    joint_states_pub = node->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

    // Create Action Server for FollowJointTrajectory
    auto jaka_lumi_arm_servo_j_server = rclcpp_action::create_server<control_msgs::action::FollowJointTrajectory>(
        node,
        "/jaka_lumi_minicobo_arm_controller/follow_joint_trajectory",
        // Goal callback
        [](const rclcpp_action::GoalUUID &uuid,
           shared_ptr<const control_msgs::action::FollowJointTrajectory::Goal> goal) {
            RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_servo_j_server"), "Received goal request");
            (void)uuid; // Avoid unused parameter warning
            (void)goal; // Avoid unused parameter warning
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        // // Cancel callback
        // [](const shared_ptr<rclcpp_action::ServerGoalHandle<control_msgs::action::FollowJointTrajectory>> goal_handle) {
        //     (void)goal_handle;  // Avoid unused parameter warning
        //     RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_servo_j_server"), "Received cancel request");
        //     return rclcpp_action::CancelResponse::ACCEPT;
        // },
        nullptr,  // Cancel callback removed
        // Execute callback
        [](const shared_ptr<rclcpp_action::ServerGoalHandle<control_msgs::action::FollowJointTrajectory>> goal_handle) {
            RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_servo_j_server"), "Executing goal");
            goalCb(goal_handle); 
        }
    );

    (void)jaka_lumi_arm_servo_j_server;

    RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_servo_j_server"), "==================ServoJ Experiment Start==================");

    // Main spin loop
    while (rclcpp::ok())
    {
        // Publish joint states at ~125Hz
        joint_states_callback(joint_states_pub);
        rate.sleep();
        rclcpp::spin_some(node);
    }

    rclcpp::shutdown();
    return 0;
}
