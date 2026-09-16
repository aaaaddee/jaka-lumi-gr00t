// 中文注释说明：
// 1. 这是机械臂动作服务端的 joint_move 实验版实现。
// 2. 它不再使用 servo_j 做轨迹执行，而是先验证 joint_move 是否能稳定驱动真机。

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "jaka_lumi_minicobo_arm_server/JAKAZuRobot.h"
#include "jaka_lumi_minicobo_arm_server/jkerr.h"
#include "jaka_lumi_minicobo_arm_server/jktypes.h"

#include <csignal>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <array>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using namespace std;

JAKAZuRobot robot_joint_move;
const double JOINT_MOVE_PI = 3.1415926;
const auto JOINT_MOVE_TIMEOUT = chrono::seconds(30);
const auto JOINT_MOVE_TIMEOUT_MARGIN = chrono::seconds(10);
rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_move_joint_states_pub;
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr joint_move_tcp_pose_pub;
rclcpp::Publisher<std_msgs::msg::String>::SharedPtr joint_move_safety_status_pub;

bool eef_delta_enable_motion = false;
bool eef_delta_enforce_workspace = true;
bool eef_delta_allow_zero_tcp = false;
bool eef_delta_last_gripper_closed = false;
bool eef_delta_gripper_enable_motion = true;
int eef_delta_gripper_tool_do_channel = 0;
bool eef_delta_gripper_use_dual_do = true;
double eef_delta_sdk_to_m = 0.001;
double eef_delta_m_to_sdk = 1000.0;
double eef_delta_max_translation_m = 0.02;
double eef_delta_max_rotation_rad = 0.0872665;
double eef_delta_tcp_zero_epsilon_m = 0.001;
double eef_delta_joint_move_speed = 0.1;
double eef_delta_joint_move_acc = 0.3;
double trajectory_joint_move_speed = 0.2;
double trajectory_joint_move_acc = 0.5;
std::vector<double> eef_delta_ik_translation_retry_scales{1.0, 0.5, 0.25, 0.1};
std::vector<double> eef_delta_ik_rotation_retry_scales{1.0, 0.5, 0.25, 0.1, 0.0};
std::array<double, 2> eef_delta_workspace_x{-0.5, 0.5};
std::array<double, 2> eef_delta_workspace_y{-0.5, 0.5};
std::array<double, 2> eef_delta_workspace_z{0.02, 1.5};

// 机械臂关节运动的工具函数和回调：
struct JointLimit
{
    const char *name;
    double lower;
    double upper;
};

bool jointMoveValidateTarget(const trajectory_msgs::msg::JointTrajectoryPoint &point,
                             std::string &error_message);

std::vector<int> jointMoveGripperDoChannels()
{
    if (eef_delta_gripper_use_dual_do) {
        // Match jaka.py::grab_action(): open/close drives both tool DO -1 and 1.
        return {-1, 1};
    }
    return {eef_delta_gripper_tool_do_channel};
}

// 机械臂每个关节的运动范围限制，单位是弧度。这个数据可以从机械臂的规格书或者官方文档中获取。
const std::array<JointLimit, 6> JOINT_MOVE_LIMITS = {{
    {"l_a1", -6.2831, 6.2831},
    {"l_a2", -2.1816, 2.1816},
    {"l_a3", -2.2689, 2.2689},
    {"l_a4", -6.2831, 6.2831},
    {"l_a5", -2.0943, 2.0943},
    {"l_a6", -6.2831, 6.2831},
}};

// 机械臂动作执行过程中可能遇到的错误码及其对应的字符串描述。这个映射可以根据 SDK 的文档进行补充和修改。
map<int, string> joint_move_err_map = {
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

// 将 SDK 返回的错误码转换成可读的字符串，方便日志输出和调试。
string jointMoveStatusToString(int code)
{
    auto it = joint_move_err_map.find(code);
    if (it != joint_move_err_map.end()) {
        return it->second;
    }
    if (code == 0) {
        return "SUCCESS";
    }
    return "UNKNOWN_ERROR";
}

geometry_msgs::msg::Quaternion jointMoveQuaternionFromRpy(double roll, double pitch, double yaw)
{
    const double cy = std::cos(yaw * 0.5);
    const double sy = std::sin(yaw * 0.5);
    const double cp = std::cos(pitch * 0.5);
    const double sp = std::sin(pitch * 0.5);
    const double cr = std::cos(roll * 0.5);
    const double sr = std::sin(roll * 0.5);

    geometry_msgs::msg::Quaternion q;
    q.w = cr * cp * cy + sr * sp * sy;
    q.x = sr * cp * cy - cr * sp * sy;
    q.y = cr * sp * cy + sr * cp * sy;
    q.z = cr * cp * sy - sr * sp * cy;
    return q;
}

geometry_msgs::msg::Quaternion jointMoveNormalizeQuaternion(
    const geometry_msgs::msg::Quaternion &input)
{
    const double norm = std::sqrt(
        input.x * input.x + input.y * input.y + input.z * input.z + input.w * input.w);
    if (norm < 1e-12) {
        geometry_msgs::msg::Quaternion identity;
        identity.w = 1.0;
        return identity;
    }
    geometry_msgs::msg::Quaternion result;
    result.x = input.x / norm;
    result.y = input.y / norm;
    result.z = input.z / norm;
    result.w = input.w / norm;
    return result;
}

geometry_msgs::msg::Quaternion jointMoveMultiplyQuaternions(
    const geometry_msgs::msg::Quaternion &left,
    const geometry_msgs::msg::Quaternion &right)
{
    geometry_msgs::msg::Quaternion result;
    result.x = left.w * right.x + left.x * right.w + left.y * right.z - left.z * right.y;
    result.y = left.w * right.y - left.x * right.z + left.y * right.w + left.z * right.x;
    result.z = left.w * right.z + left.x * right.y - left.y * right.x + left.z * right.w;
    result.w = left.w * right.w - left.x * right.x - left.y * right.y - left.z * right.z;
    return jointMoveNormalizeQuaternion(result);
}

geometry_msgs::msg::Quaternion jointMoveQuaternionFromRotationVector(
    double x, double y, double z)
{
    const double angle = std::sqrt(x * x + y * y + z * z);
    geometry_msgs::msg::Quaternion result;
    if (angle < 1e-12) {
        result.x = 0.5 * x;
        result.y = 0.5 * y;
        result.z = 0.5 * z;
        result.w = 1.0;
        return jointMoveNormalizeQuaternion(result);
    }
    const double scale = std::sin(0.5 * angle) / angle;
    result.x = x * scale;
    result.y = y * scale;
    result.z = z * scale;
    result.w = std::cos(0.5 * angle);
    return result;
}

std::array<double, 3> jointMoveRpyFromQuaternion(
    const geometry_msgs::msg::Quaternion &input)
{
    const auto q = jointMoveNormalizeQuaternion(input);
    const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
    const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    const double sinp = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return {
        std::atan2(sinr_cosp, cosr_cosp),
        std::asin(sinp),
        std::atan2(siny_cosp, cosy_cosp),
    };
}

void jointMovePublishSafetyStatus(const string &status)
{
    if (!joint_move_safety_status_pub) {
        return;
    }
    std_msgs::msg::String msg;
    msg.data = status;
    joint_move_safety_status_pub->publish(msg);
}

double jointMoveNorm3(double a, double b, double c)
{
    return std::sqrt(a * a + b * b + c * c);
}

bool jointMoveFinite6(const std::array<double, 6> &values)
{
    for (double value : values) {
        if (!std::isfinite(value)) {
            return false;
        }
    }
    return true;
}

bool jointMoveTcpValid(const CartesianPose &tcp)
{
    const std::array<double, 6> values = {
        tcp.tran.x * eef_delta_sdk_to_m,
        tcp.tran.y * eef_delta_sdk_to_m,
        tcp.tran.z * eef_delta_sdk_to_m,
        tcp.rpy.rx,
        tcp.rpy.ry,
        tcp.rpy.rz,
    };
    if (!jointMoveFinite6(values)) {
        return false;
    }
    if (eef_delta_allow_zero_tcp) {
        return true;
    }
    return jointMoveNorm3(values[0], values[1], values[2]) >= eef_delta_tcp_zero_epsilon_m;
}

bool jointMoveReadTcp(CartesianPose &tcp)
{
    int res = robot_joint_move.get_tcp_position(&tcp);
    if (res == 0 && jointMoveTcpValid(tcp)) {
        return true;
    }

    CartesianPose actual_tcp;
    int actual_res = robot_joint_move.get_actual_tcp_position(&actual_tcp);
    if (actual_res == 0 && jointMoveTcpValid(actual_tcp)) {
        tcp = actual_tcp;
        RCLCPP_WARN(
            rclcpp::get_logger("jointMoveReadTcp"),
            "get_tcp_position invalid; using get_actual_tcp_position fallback");
        return true;
    }

    JointValue current_joint;
    int joint_res = robot_joint_move.get_joint_position(&current_joint);
    if (joint_res == 0) {
        CartesianPose fk_tcp;
        int fk_res = robot_joint_move.kine_forward(&current_joint, &fk_tcp);
        if (fk_res == 0 && jointMoveTcpValid(fk_tcp)) {
            tcp = fk_tcp;
            RCLCPP_WARN(
                rclcpp::get_logger("jointMoveReadTcp"),
                "TCP SDK read invalid; using kine_forward(current_joint) fallback");
            return true;
        }
    }

    RCLCPP_WARN(
        rclcpp::get_logger("jointMoveReadTcp"),
        "TCP read invalid: tcp_res=%d actual_res=%d joint_res=%d tcp(m)=[%.4f %.4f %.4f]",
        res, actual_res, joint_res,
        tcp.tran.x * eef_delta_sdk_to_m,
        tcp.tran.y * eef_delta_sdk_to_m,
        tcp.tran.z * eef_delta_sdk_to_m);
    return false;
}

bool jointMoveInsideWorkspace(const CartesianPose &target)
{
    const double x = target.tran.x * eef_delta_sdk_to_m;
    const double y = target.tran.y * eef_delta_sdk_to_m;
    const double z = target.tran.z * eef_delta_sdk_to_m;
    return x >= eef_delta_workspace_x[0] && x <= eef_delta_workspace_x[1] &&
           y >= eef_delta_workspace_y[0] && y <= eef_delta_workspace_y[1] &&
           z >= eef_delta_workspace_z[0] && z <= eef_delta_workspace_z[1];
}

bool jointMoveValidateJointTarget(const JointValue &joint_pose, string &error_message)
{
    trajectory_msgs::msg::JointTrajectoryPoint point;
    for (int i = 0; i < 6; ++i) {
        point.positions.push_back(joint_pose.jVal[i]);
    }
    return jointMoveValidateTarget(point, error_message);
}

// 验证轨迹的最终点是否合法，包括是否在机械臂的运动范围内，以及是否是一个有效的数值。
bool jointMoveValidateTarget(const trajectory_msgs::msg::JointTrajectoryPoint &point,
                             std::string &error_message)
{
    for (int i = 0; i < 6; ++i)
    {
        const double value = point.positions[i];
        const auto &limit = JOINT_MOVE_LIMITS[i];

        if (!std::isfinite(value))
        {
            std::stringstream ss;
            ss << "Joint " << limit.name << " has non-finite target value: " << value;
            error_message = ss.str();
            return false;
        }

        if (value < limit.lower || value > limit.upper)
        {
            std::stringstream ss;
            ss << "Joint " << limit.name << " target " << value
               << " rad is out of range [" << limit.lower << ", " << limit.upper << "] rad";
            error_message = ss.str();
            return false;
        }
    }

    return true;
}

// 判断机械臂是否已经到达目标位置。这里我们简单地比较当前关节位置和目标位置的误差是否在一个小范围内。
bool jointMoveReached(const JointValue &joint_pose)
{
    JointValue joint_position;
    robot_joint_move.get_joint_position(&joint_position);

    bool joint_state = true;
    std::stringstream ss;
    ss << "joint errors(deg): ";
    for (int i = 0; i < 6; i++)
    {
        double actual_deg = joint_position.jVal[i] * 180.0 / JOINT_MOVE_PI;
        double target_deg = joint_pose.jVal[i] * 180.0 / JOINT_MOVE_PI;
        double error_deg = std::abs(target_deg - actual_deg);
        bool ret = (target_deg - 0.2 < actual_deg) && (actual_deg < target_deg + 0.2);
        joint_state = joint_state && ret;
        ss << "[J" << (i + 1)
           << " target=" << target_deg
           << ", actual=" << actual_deg
           << ", err=" << error_deg
           << ", ok=" << ret << "] ";
    }

    RCLCPP_INFO(rclcpp::get_logger("jointMoveReached"), "%s", ss.str().c_str());
    RCLCPP_INFO(rclcpp::get_logger("jointMoveReached"),
                "Whether the robot has reached the target position: %d", joint_state);
    return joint_state;
}

// 定时发布当前关节状态的回调函数，供外部监控和调试使用。
// 这个函数会定期查询机械臂的当前关节位置，并发布到一个 ROS 话题上。
void joint_move_joint_states_callback(
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr &publisher)
{
    sensor_msgs::msg::JointState joint_msg;
    JointValue joint_position;
    robot_joint_move.get_joint_position(&joint_position);

    for (int i = 0; i < 6; i++)
    {
        joint_msg.position.push_back(joint_position.jVal[i]);
        joint_msg.name.push_back("l_a" + to_string(i + 1));
    }
    joint_msg.header.stamp = rclcpp::Clock().now();
    publisher->publish(joint_msg);
}

void joint_move_tcp_pose_callback(
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr &publisher)
{
    if (!publisher) {
        return;
    }
    CartesianPose tcp;
    if (!jointMoveReadTcp(tcp)) {
        return;
    }

    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = rclcpp::Clock().now();
    msg.header.frame_id = "base_link";
    msg.pose.position.x = tcp.tran.x * eef_delta_sdk_to_m;
    msg.pose.position.y = tcp.tran.y * eef_delta_sdk_to_m;
    msg.pose.position.z = tcp.tran.z * eef_delta_sdk_to_m;
    msg.pose.orientation = jointMoveQuaternionFromRpy(tcp.rpy.rx, tcp.rpy.ry, tcp.rpy.rz);
    publisher->publish(msg);

}

void jointMoveEefDeltaCb(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
    const std::array<double, 6> delta = {
        msg->twist.linear.x,
        msg->twist.linear.y,
        msg->twist.linear.z,
        msg->twist.angular.x,
        msg->twist.angular.y,
        msg->twist.angular.z,
    };

    if (!jointMoveFinite6(delta)) {
        jointMovePublishSafetyStatus("reject:non_finite");
        return;
    }
    if (jointMoveNorm3(delta[0], delta[1], delta[2]) > eef_delta_max_translation_m) {
        jointMovePublishSafetyStatus("reject:delta_translation");
        RCLCPP_WARN(rclcpp::get_logger("jointMoveEefDeltaCb"), "Reject EEF delta: translation too large");
        return;
    }
    if (jointMoveNorm3(delta[3], delta[4], delta[5]) > eef_delta_max_rotation_rad) {
        jointMovePublishSafetyStatus("reject:delta_rotation");
        RCLCPP_WARN(rclcpp::get_logger("jointMoveEefDeltaCb"), "Reject EEF delta: rotation too large");
        return;
    }

    CartesianPose current_tcp;
    if (!jointMoveReadTcp(current_tcp)) {
        jointMovePublishSafetyStatus("reject:no_tcp");
        RCLCPP_WARN(rclcpp::get_logger("jointMoveEefDeltaCb"), "Reject EEF delta: no valid TCP pose");
        return;
    }

    const auto current_orientation = jointMoveQuaternionFromRpy(
        current_tcp.rpy.rx, current_tcp.rpy.ry, current_tcp.rpy.rz);

    auto make_target_tcp = [&](double translation_scale, double rotation_scale) {
        CartesianPose target = current_tcp;
        target.tran.x += delta[0] * translation_scale * eef_delta_m_to_sdk;
        target.tran.y += delta[1] * translation_scale * eef_delta_m_to_sdk;
        target.tran.z += delta[2] * translation_scale * eef_delta_m_to_sdk;
        const auto delta_orientation = jointMoveQuaternionFromRotationVector(
            delta[3] * rotation_scale,
            delta[4] * rotation_scale,
            delta[5] * rotation_scale);
        const auto target_orientation = jointMoveMultiplyQuaternions(
            delta_orientation, current_orientation);
        const auto target_rpy = jointMoveRpyFromQuaternion(target_orientation);
        target.rpy.rx = target_rpy[0];
        target.rpy.ry = target_rpy[1];
        target.rpy.rz = target_rpy[2];
        return target;
    };

    CartesianPose full_target_tcp = make_target_tcp(1.0, 1.0);
    if (eef_delta_enforce_workspace && !jointMoveInsideWorkspace(full_target_tcp)) {
        jointMovePublishSafetyStatus("reject:workspace");
        RCLCPP_WARN(
            rclcpp::get_logger("jointMoveEefDeltaCb"),
            "Reject EEF delta: target outside workspace [%.4f %.4f %.4f]",
            full_target_tcp.tran.x * eef_delta_sdk_to_m,
            full_target_tcp.tran.y * eef_delta_sdk_to_m,
            full_target_tcp.tran.z * eef_delta_sdk_to_m);
        return;
    }

    JointValue current_joint;
    int joint_res = robot_joint_move.get_joint_position(&current_joint);
    if (joint_res != 0) {
        jointMovePublishSafetyStatus("reject:no_joint_state");
        RCLCPP_WARN(rclcpp::get_logger("jointMoveEefDeltaCb"), "get_joint_position failed: %d", joint_res);
        return;
    }

    JointValue target_joint;
    int ik_res = -4;
    double selected_translation_scale = -1.0;
    double selected_rotation_scale = -1.0;
    string validation_error;
    for (double translation_scale : eef_delta_ik_translation_retry_scales) {
        translation_scale = std::clamp(translation_scale, 0.0, 1.0);
        for (double rotation_scale : eef_delta_ik_rotation_retry_scales) {
            rotation_scale = std::clamp(rotation_scale, 0.0, 1.0);
            CartesianPose target_tcp = make_target_tcp(translation_scale, rotation_scale);
            ik_res = robot_joint_move.kine_inverse(&current_joint, &target_tcp, &target_joint);
            if (ik_res != 0) {
                continue;
            }
            validation_error.clear();
            if (!jointMoveValidateJointTarget(target_joint, validation_error)) {
                ik_res = -1000;
                continue;
            }
            selected_translation_scale = translation_scale;
            selected_rotation_scale = rotation_scale;
            break;
        }
        if (selected_translation_scale >= 0.0) {
            break;
        }
    }

    if (selected_translation_scale < 0.0 || selected_rotation_scale < 0.0) {
        jointMovePublishSafetyStatus("reject:ik_failed");
        if (!validation_error.empty()) {
            RCLCPP_WARN(
                rclcpp::get_logger("jointMoveEefDeltaCb"),
                "kine_inverse/joint validation failed after rotation retries: last=%d, %s",
                ik_res, validation_error.c_str());
        } else {
            RCLCPP_WARN(
                rclcpp::get_logger("jointMoveEefDeltaCb"),
                "kine_inverse failed after rotation retries: %d", ik_res);
        }
        return;
    }
    if (selected_translation_scale < 0.999 || selected_rotation_scale < 0.999) {
        RCLCPP_WARN(
            rclcpp::get_logger("jointMoveEefDeltaCb"),
            "IK accepted with reduced scales translation=%.2f rotation=%.2f",
            selected_translation_scale, selected_rotation_scale);
    }

    if (!eef_delta_enable_motion) {
        jointMovePublishSafetyStatus("dry_run:eef_delta_ok");
        RCLCPP_INFO(
            rclcpp::get_logger("jointMoveEefDeltaCb"),
            "dry-run target joints(rad): [%.4f %.4f %.4f %.4f %.4f %.4f]",
            target_joint.jVal[0], target_joint.jVal[1], target_joint.jVal[2],
            target_joint.jVal[3], target_joint.jVal[4], target_joint.jVal[5]);
        return;
    }

    int move_res = robot_joint_move.joint_move(
        &target_joint, MoveMode::ABS, false, eef_delta_joint_move_speed,
        eef_delta_joint_move_acc, 0, nullptr);
    if (move_res != 0) {
        jointMovePublishSafetyStatus("reject:joint_move_failed");
        RCLCPP_ERROR(
            rclcpp::get_logger("jointMoveEefDeltaCb"),
            "joint_move for EEF delta failed: %d (%s)",
            move_res, jointMoveStatusToString(move_res).c_str());
        return;
    }
    jointMovePublishSafetyStatus("executed:eef_delta_joint_move");
}

void jointMoveGripperCb(const std_msgs::msg::Bool::SharedPtr msg)
{
    eef_delta_last_gripper_closed = msg->data;

    if (!eef_delta_gripper_enable_motion) {
        jointMovePublishSafetyStatus(eef_delta_last_gripper_closed ? "dry_run:gripper_close" : "dry_run:gripper_open");
        return;
    }

    const auto channels = jointMoveGripperDoChannels();
    for (size_t i = 0; i < channels.size(); ++i) {
        const int channel = channels[i];
        const int res = robot_joint_move.set_digital_output(
            IO_TOOL,
            channel,
            eef_delta_last_gripper_closed ? TRUE : FALSE);
        if (res != 0) {
            jointMovePublishSafetyStatus("reject:gripper_io_failed");
            RCLCPP_ERROR(
                rclcpp::get_logger("jointMoveGripperCb"),
                "set_digital_output(IO_TOOL,%d) failed: %d",
                channel, res);
            return;
        }
        if (i + 1 < channels.size()) {
            rclcpp::sleep_for(std::chrono::milliseconds(100));
        }
    }
    rclcpp::sleep_for(std::chrono::milliseconds(500));
    jointMovePublishSafetyStatus(eef_delta_last_gripper_closed ? "executed:gripper_close" : "executed:gripper_open");
}

// 机械臂关节运动的动作服务器回调函数：
void jointMoveGoalCb(
    const shared_ptr<rclcpp_action::ServerGoalHandle<control_msgs::action::FollowJointTrajectory>> goal_handle)
{
    auto goal = goal_handle->get_goal();
    const auto &traj = goal->trajectory;
    int point_num = traj.points.size();
    RCLCPP_INFO(rclcpp::get_logger("jointMoveGoalCb"), "number of points: %d", point_num);

    if (point_num == 0)
    {
        RCLCPP_ERROR(rclcpp::get_logger("jointMoveGoalCb"),
                     "Trajectory has no points. Aborting goal.");
        goal_handle->abort(make_shared<control_msgs::action::FollowJointTrajectory::Result>());
        return;
    }

    const auto &final_point = traj.points.back();
    if (final_point.positions.size() < 6) {
        RCLCPP_ERROR(rclcpp::get_logger("jointMoveGoalCb"),
                     "Final trajectory point has fewer than 6 joints. Aborting goal.");
        goal_handle->abort(make_shared<control_msgs::action::FollowJointTrajectory::Result>());
        return;
    }

    std::string validation_error;
    if (!jointMoveValidateTarget(final_point, validation_error)) {
        RCLCPP_ERROR(rclcpp::get_logger("jointMoveGoalCb"),
                     "Illegal final trajectory point: %s", validation_error.c_str());
        goal_handle->abort(make_shared<control_msgs::action::FollowJointTrajectory::Result>());
        return;
    }

    JointValue joint_pose;
    std::stringstream target_ss;
    target_ss << "final target(rad): ";
    for (int j = 0; j < 6; j++) {
        joint_pose.jVal[j] = final_point.positions[j];
        target_ss << "[" << JOINT_MOVE_LIMITS[j].name << "=" << joint_pose.jVal[j] << "] ";
    }
    RCLCPP_INFO(rclcpp::get_logger("jointMoveGoalCb"), "%s", target_ss.str().c_str());

    // 第一版实验策略：
    // 不复现完整轨迹，而是直接把最终点作为一次关节运动目标发送给控制器。
    int sdk_res = robot_joint_move.joint_move(
        &joint_pose, MoveMode::ABS, false,
        trajectory_joint_move_speed, trajectory_joint_move_acc, 0, nullptr);
    RCLCPP_INFO(rclcpp::get_logger("jointMoveGoalCb"),
                "joint_move(...) -> %d (%s)",
                sdk_res, jointMoveStatusToString(sdk_res).c_str());

    if (sdk_res != 0) {
        goal_handle->abort(make_shared<control_msgs::action::FollowJointTrajectory::Result>());
        return;
    }

    const auto requested_duration =
        chrono::seconds(final_point.time_from_start.sec) +
        chrono::nanoseconds(final_point.time_from_start.nanosec);
    const auto requested_timeout = requested_duration + JOINT_MOVE_TIMEOUT_MARGIN;
    const auto wait_timeout =
        requested_timeout > JOINT_MOVE_TIMEOUT ? requested_timeout : JOINT_MOVE_TIMEOUT;

    RCLCPP_INFO(
        rclcpp::get_logger("jointMoveGoalCb"),
        "joint_move wait timeout set to %.3f s (goal time %.3f s + margin %.3f s, base %.3f s)",
        chrono::duration<double>(wait_timeout).count(),
        chrono::duration<double>(requested_duration).count(),
        chrono::duration<double>(JOINT_MOVE_TIMEOUT_MARGIN).count(),
        chrono::duration<double>(JOINT_MOVE_TIMEOUT).count());

    const auto start_time = std::chrono::steady_clock::now();

    while (rclcpp::ok())
    {
        if (goal_handle->is_canceling())
        {
            const int abort_res = robot_joint_move.motion_abort();
            RCLCPP_WARN(rclcpp::get_logger("jointMoveGoalCb"),
                        "Goal canceled by client, motion_abort() -> %d (%s)",
                        abort_res, jointMoveStatusToString(abort_res).c_str());
            goal_handle->canceled(make_shared<control_msgs::action::FollowJointTrajectory::Result>());
            return;
        }

        if (jointMoveReached(joint_pose))
        {
            RCLCPP_INFO(rclcpp::get_logger("jointMoveGoalCb"),
                        "==============joint_move target reached==============");
            auto result = make_shared<control_msgs::action::FollowJointTrajectory::Result>();
            goal_handle->succeed(result);
            return;
        }

        if (std::chrono::steady_clock::now() - start_time > wait_timeout)
        {
            const int abort_res = robot_joint_move.motion_abort();
            RCLCPP_ERROR(rclcpp::get_logger("jointMoveGoalCb"),
                         "joint_move wait timeout after %.3f seconds, motion_abort() -> %d (%s)",
                         chrono::duration<double>(wait_timeout).count(),
                         abort_res,
                         jointMoveStatusToString(abort_res).c_str());
            goal_handle->abort(make_shared<control_msgs::action::FollowJointTrajectory::Result>());
            return;
        }

        rclcpp::sleep_for(chrono::milliseconds(200));
    }

    RCLCPP_ERROR(rclcpp::get_logger("jointMoveGoalCb"),
                 "ROS shutdown happened before goal finished.");
    goal_handle->abort(make_shared<control_msgs::action::FollowJointTrajectory::Result>());
}

// ROS 信号处理函数，确保在接收到 SIGINT（如 Ctrl+C）时能够优雅地关闭 ROS 节点和相关资源。
void jointMoveSigintHandler(int /*sig*/)
{
    rclcpp::shutdown();
}

int main(int argc, char *argv[])
{
    setlocale(LC_ALL, "");
    rclcpp::init(argc, argv);
    signal(SIGINT, jointMoveSigintHandler);
    auto node = rclcpp::Node::make_shared("jaka_lumi_arm_joint_move_server");
    
    string default_ip = "192.168.10.90";
    string robot_ip = node->declare_parameter("ip", default_ip);
    eef_delta_enable_motion = node->declare_parameter("eef_enable_motion", false);
    eef_delta_enforce_workspace = node->declare_parameter("eef_enforce_workspace", true);
    eef_delta_allow_zero_tcp = node->declare_parameter("eef_allow_zero_tcp", false);
    eef_delta_gripper_enable_motion = node->declare_parameter("gripper_enable_motion", true);
    eef_delta_gripper_tool_do_channel = node->declare_parameter("gripper_tool_do_channel", 0);
    eef_delta_gripper_use_dual_do = node->declare_parameter("gripper_use_dual_do", true);
    eef_delta_max_translation_m = node->declare_parameter("eef_max_delta_translation_m", 0.02);
    eef_delta_max_rotation_rad = node->declare_parameter("eef_max_delta_rotation_rad", 0.0872665);
    eef_delta_tcp_zero_epsilon_m = node->declare_parameter("eef_tcp_zero_epsilon_m", 0.001);
    eef_delta_joint_move_speed = node->declare_parameter("eef_joint_move_speed", 0.1);
    eef_delta_joint_move_acc = node->declare_parameter("eef_joint_move_acc", 0.3);
    eef_delta_ik_translation_retry_scales = node->declare_parameter<vector<double>>(
        "eef_ik_translation_retry_scales", {1.0, 0.5, 0.25, 0.1});
    if (eef_delta_ik_translation_retry_scales.empty()) {
        eef_delta_ik_translation_retry_scales = {1.0};
    }
    eef_delta_ik_rotation_retry_scales = node->declare_parameter<vector<double>>(
        "eef_ik_rotation_retry_scales", {1.0, 0.5, 0.25, 0.1, 0.0});
    if (eef_delta_ik_rotation_retry_scales.empty()) {
        eef_delta_ik_rotation_retry_scales = {1.0};
    }
    trajectory_joint_move_speed = node->declare_parameter("trajectory_joint_move_speed", 0.2);
    trajectory_joint_move_acc = node->declare_parameter("trajectory_joint_move_acc", 0.5);
    const string sdk_position_unit = node->declare_parameter("sdk_position_unit", "mm");
    eef_delta_sdk_to_m = (sdk_position_unit == "m") ? 1.0 : 0.001;
    eef_delta_m_to_sdk = 1.0 / eef_delta_sdk_to_m;
    const auto workspace_x = node->declare_parameter<vector<double>>("workspace_x", {-0.5, 0.5});
    const auto workspace_y = node->declare_parameter<vector<double>>("workspace_y", {-0.5, 0.5});
    const auto workspace_z = node->declare_parameter<vector<double>>("workspace_z", {0.02, 1.5});
    if (workspace_x.size() == 2) {
        eef_delta_workspace_x = {workspace_x[0], workspace_x[1]};
    }
    if (workspace_y.size() == 2) {
        eef_delta_workspace_y = {workspace_y[0], workspace_y[1]};
    }
    if (workspace_z.size() == 2) {
        eef_delta_workspace_z = {workspace_z[0], workspace_z[1]};
    }
    eef_delta_workspace_x[0] = node->declare_parameter(
        "workspace_x_min", eef_delta_workspace_x[0]);
    eef_delta_workspace_x[1] = node->declare_parameter(
        "workspace_x_max", eef_delta_workspace_x[1]);
    eef_delta_workspace_y[0] = node->declare_parameter(
        "workspace_y_min", eef_delta_workspace_y[0]);
    eef_delta_workspace_y[1] = node->declare_parameter(
        "workspace_y_max", eef_delta_workspace_y[1]);
    eef_delta_workspace_z[0] = node->declare_parameter(
        "workspace_z_min", eef_delta_workspace_z[0]);
    eef_delta_workspace_z[1] = node->declare_parameter(
        "workspace_z_max", eef_delta_workspace_z[1]);

    const bool workspace_valid =
        eef_delta_workspace_x[0] <= eef_delta_workspace_x[1] &&
        eef_delta_workspace_y[0] <= eef_delta_workspace_y[1] &&
        eef_delta_workspace_z[0] <= eef_delta_workspace_z[1];
    if (!workspace_valid) {
        RCLCPP_FATAL(
            node->get_logger(),
            "Invalid workspace bounds: x=[%.4f, %.4f] y=[%.4f, %.4f] z=[%.4f, %.4f]",
            eef_delta_workspace_x[0], eef_delta_workspace_x[1],
            eef_delta_workspace_y[0], eef_delta_workspace_y[1],
            eef_delta_workspace_z[0], eef_delta_workspace_z[1]);
        return 2;
    }
    RCLCPP_INFO(
        node->get_logger(),
        "EEF safety: enable=%d gripper=%d max_delta=[%.4f m, %.4f rad] "
        "joint_move=[speed %.3f, acc %.3f] workspace x=[%.4f, %.4f] "
        "y=[%.4f, %.4f] z=[%.4f, %.4f]",
        eef_delta_enable_motion, eef_delta_gripper_enable_motion,
        eef_delta_max_translation_m, eef_delta_max_rotation_rad,
        eef_delta_joint_move_speed, eef_delta_joint_move_acc,
        eef_delta_workspace_x[0], eef_delta_workspace_x[1],
        eef_delta_workspace_y[0], eef_delta_workspace_y[1],
        eef_delta_workspace_z[0], eef_delta_workspace_z[1]);

    int login_res = robot_joint_move.login_in(robot_ip.c_str(), false);
    RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_joint_move_server"),
                "login_in(%s, grpc=false) -> %d (%s)",
                robot_ip.c_str(), login_res, jointMoveStatusToString(login_res).c_str());

    int power_on_res = robot_joint_move.power_on();
    RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_joint_move_server"),
                "power_on() -> %d (%s)",
                power_on_res, jointMoveStatusToString(power_on_res).c_str());
    rclcpp::sleep_for(chrono::seconds(8));

    int enable_res = robot_joint_move.enable_robot();
    RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_joint_move_server"),
                "enable_robot() -> %d (%s)",
                enable_res, jointMoveStatusToString(enable_res).c_str());
    rclcpp::sleep_for(chrono::seconds(4));

    joint_move_joint_states_pub = node->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    joint_move_tcp_pose_pub = node->create_publisher<geometry_msgs::msg::PoseStamped>("/jaka_lumi/tcp_pose", 10);
    joint_move_safety_status_pub = node->create_publisher<std_msgs::msg::String>("/jaka_lumi/safety/status", 10);

    auto eef_delta_sub = node->create_subscription<geometry_msgs::msg::TwistStamped>(
        "/jaka_lumi/eef_delta_cmd", 10, jointMoveEefDeltaCb);
    auto gripper_sub = node->create_subscription<std_msgs::msg::Bool>(
        "/jaka_lumi/gripper/command", 10, jointMoveGripperCb);

    auto server = rclcpp_action::create_server<control_msgs::action::FollowJointTrajectory>(
        node,
        "/jaka_lumi_minicobo_arm_controller/follow_joint_trajectory",
        [](const rclcpp_action::GoalUUID &uuid,
           shared_ptr<const control_msgs::action::FollowJointTrajectory::Goal> goal) {
            (void)uuid;
            (void)goal;
            RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_joint_move_server"), "Received goal request");
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const shared_ptr<rclcpp_action::ServerGoalHandle<control_msgs::action::FollowJointTrajectory>> goal_handle) {
            (void)goal_handle;
            RCLCPP_WARN(rclcpp::get_logger("jaka_lumi_arm_joint_move_server"), "Received cancel request");
            return rclcpp_action::CancelResponse::ACCEPT;
        },
        [](const shared_ptr<rclcpp_action::ServerGoalHandle<control_msgs::action::FollowJointTrajectory>> goal_handle) {
            RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_joint_move_server"), "Executing goal");
            // Keep the main spin/state-publishing loop responsive while joint_move waits for arrival.
            std::thread{jointMoveGoalCb, goal_handle}.detach();
        }
    );

    (void)server;
    (void)eef_delta_sub;
    (void)gripper_sub;

    RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_joint_move_server"),
                "==================JointMove Experiment Start==================");
    RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_joint_move_server"),
                "VLA EEF delta bridge active. eef_enable_motion=%d, eef_enforce_workspace=%d",
                eef_delta_enable_motion, eef_delta_enforce_workspace);
    RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_joint_move_server"),
                "Gripper IO mode: %s",
                eef_delta_gripper_use_dual_do ? "dual tool DO [-1, 1]" : "single configured tool DO channel");
    RCLCPP_INFO(rclcpp::get_logger("jaka_lumi_arm_joint_move_server"),
                "Gripper motion enabled=%d", eef_delta_gripper_enable_motion);
    rclcpp::Rate rate(50);
    while (rclcpp::ok())
    {
        joint_move_joint_states_callback(joint_move_joint_states_pub);
        joint_move_tcp_pose_callback(joint_move_tcp_pose_pub);
        rate.sleep();
        rclcpp::spin_some(node);
    }

    rclcpp::shutdown();
    return 0;
}
