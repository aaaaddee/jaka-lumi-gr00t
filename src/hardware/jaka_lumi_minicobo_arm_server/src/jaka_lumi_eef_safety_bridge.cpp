// Phase-1 VLA safety bridge for JAKA Lumi.
//
// Publishes the current TCP pose, accepts bounded end-effector delta commands,
// and maps gripper open/close requests to JAKA tool digital output.

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

#include "jaka_lumi_minicobo_arm_server/JAKAZuRobot.h"
#include "jaka_lumi_minicobo_arm_server/jktypes.h"

#include <array>
#include <chrono>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

using namespace std::chrono_literals;

namespace
{
geometry_msgs::msg::Quaternion quaternionFromRpy(double roll, double pitch, double yaw)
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

bool finite6(const std::array<double, 6> &values)
{
    for (double value : values) {
        if (!std::isfinite(value)) {
            return false;
        }
    }
    return true;
}

double norm3(double a, double b, double c)
{
    return std::sqrt(a * a + b * b + c * c);
}
}  // namespace

class JakaLumiEefSafetyBridge : public rclcpp::Node
{
public:
    JakaLumiEefSafetyBridge()
    : Node("jaka_lumi_eef_safety_bridge")
    {
        ip_ = declare_parameter<std::string>("ip", "192.168.10.90");
        tcp_frame_id_ = declare_parameter<std::string>("tcp_frame_id", "base_link");
        tcp_pose_topic_ = declare_parameter<std::string>("tcp_pose_topic", "/jaka_lumi/tcp_pose");
        eef_delta_topic_ = declare_parameter<std::string>("eef_delta_topic", "/jaka_lumi/eef_delta_cmd");
        gripper_command_topic_ =
            declare_parameter<std::string>("gripper_command_topic", "/jaka_lumi/gripper/command");
        gripper_state_topic_ =
            declare_parameter<std::string>("gripper_state_topic", "/jaka_lumi/gripper/state");
        safety_status_topic_ =
            declare_parameter<std::string>("safety_status_topic", "/jaka_lumi/safety/status");

        enable_motion_ = declare_parameter<bool>("enable_motion", false);
        auto_power_on_ = declare_parameter<bool>("auto_power_on", true);
        auto_enable_robot_ = declare_parameter<bool>("auto_enable_robot", true);
        use_actual_tcp_ = declare_parameter<bool>("use_actual_tcp", true);
        enforce_workspace_ = declare_parameter<bool>("enforce_workspace", true);
        allow_zero_tcp_ = declare_parameter<bool>("allow_zero_tcp", false);
        enable_servo_mode_ = declare_parameter<bool>("enable_servo_mode", true);
        publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 30.0);
        command_timeout_sec_ = declare_parameter<double>("command_timeout_sec", 0.5);
        max_delta_translation_m_ = declare_parameter<double>("max_delta_translation_m", 0.02);
        max_delta_rotation_rad_ = declare_parameter<double>("max_delta_rotation_rad", 0.0872665);
        tcp_zero_epsilon_m_ = declare_parameter<double>("tcp_zero_epsilon_m", 0.001);
        servo_step_num_ = declare_parameter<int>("servo_step_num", 12);
        gripper_tool_do_channel_ = declare_parameter<int>("gripper_tool_do_channel", 0);
        sdk_position_unit_ = declare_parameter<std::string>("sdk_position_unit", "mm");
        workspace_x_ = declare_parameter<std::vector<double>>("workspace_x", {-0.5, 0.5});
        workspace_y_ = declare_parameter<std::vector<double>>("workspace_y", {-0.5, 0.5});
        workspace_z_ = declare_parameter<std::vector<double>>("workspace_z", {0.02, 1.5});

        sdk_to_m_ = (sdk_position_unit_ == "m") ? 1.0 : 0.001;
        m_to_sdk_ = 1.0 / sdk_to_m_;

        tcp_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(tcp_pose_topic_, 10);
        gripper_state_pub_ = create_publisher<std_msgs::msg::Bool>(gripper_state_topic_, 10);
        safety_status_pub_ = create_publisher<std_msgs::msg::String>(safety_status_topic_, 10);
        eef_delta_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
            eef_delta_topic_, 10,
            std::bind(&JakaLumiEefSafetyBridge::onEefDelta, this, std::placeholders::_1));
        gripper_sub_ = create_subscription<std_msgs::msg::Bool>(
            gripper_command_topic_, 10,
            std::bind(&JakaLumiEefSafetyBridge::onGripperCommand, this, std::placeholders::_1));

        connectRobot();

        const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_hz_));
        tcp_timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(period),
            std::bind(&JakaLumiEefSafetyBridge::publishTcpPose, this));
        watchdog_timer_ = create_wall_timer(100ms, std::bind(&JakaLumiEefSafetyBridge::watchdog, this));

        last_command_time_ = now();
        publishStatus("ready");
    }

    ~JakaLumiEefSafetyBridge() override
    {
        if (connected_ && enable_servo_mode_) {
            robot_.servo_move_enable(FALSE, true);
        }
    }

private:
    void connectRobot()
    {
        const int login_res = robot_.login_in(ip_.c_str(), false);
        connected_ = login_res == 0;
        RCLCPP_INFO(get_logger(), "login_in(%s) -> %d", ip_.c_str(), login_res);
        if (!connected_) {
            publishStatus("robot_login_failed");
            return;
        }

        if (auto_power_on_) {
            const int power_res = robot_.power_on();
            RCLCPP_INFO(get_logger(), "power_on() -> %d", power_res);
            rclcpp::sleep_for(2s);
        }
        if (auto_enable_robot_) {
            const int enable_res = robot_.enable_robot();
            RCLCPP_INFO(get_logger(), "enable_robot() -> %d", enable_res);
            rclcpp::sleep_for(1s);
        }
        if (enable_servo_mode_) {
            const int servo_res = robot_.servo_move_enable(TRUE, true);
            RCLCPP_INFO(get_logger(), "servo_move_enable(true) -> %d", servo_res);
        }
    }

    bool readTcp(CartesianPose &tcp)
    {
        if (!connected_) {
            return false;
        }

        int res = use_actual_tcp_ ? robot_.get_actual_tcp_position(&tcp) : robot_.get_tcp_position(&tcp);
        if (res == 0 && isTcpValid(tcp)) {
            return true;
        }

        if (use_actual_tcp_) {
            CartesianPose fallback_tcp;
            const int fallback_res = robot_.get_tcp_position(&fallback_tcp);
            if (fallback_res == 0 && isTcpValid(fallback_tcp)) {
                tcp = fallback_tcp;
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 3000,
                    "get_actual_tcp_position returned invalid data; using get_tcp_position fallback");
                return true;
            }
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "TCP read invalid: actual_res=%d fallback_res=%d actual=[%.4f %.4f %.4f]",
                res, fallback_res, tcp.tran.x * sdk_to_m_, tcp.tran.y * sdk_to_m_, tcp.tran.z * sdk_to_m_);
            return false;
        }

        if (res != 0) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "get_tcp_position failed: %d", res);
            return false;
        }
        if (!isTcpValid(tcp)) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "TCP read invalid or all-zero: [%.4f %.4f %.4f]",
                tcp.tran.x * sdk_to_m_, tcp.tran.y * sdk_to_m_, tcp.tran.z * sdk_to_m_);
            return false;
        }
        return true;
    }

    bool isTcpValid(const CartesianPose &tcp) const
    {
        const std::array<double, 6> values = {
            tcp.tran.x * sdk_to_m_,
            tcp.tran.y * sdk_to_m_,
            tcp.tran.z * sdk_to_m_,
            tcp.rpy.rx,
            tcp.rpy.ry,
            tcp.rpy.rz,
        };
        if (!finite6(values)) {
            return false;
        }
        if (allow_zero_tcp_) {
            return true;
        }
        return norm3(values[0], values[1], values[2]) >= tcp_zero_epsilon_m_;
    }

    void publishTcpPose()
    {
        CartesianPose tcp;
        if (!readTcp(tcp)) {
            return;
        }

        last_tcp_xyz_m_ = {
            tcp.tran.x * sdk_to_m_,
            tcp.tran.y * sdk_to_m_,
            tcp.tran.z * sdk_to_m_,
        };
        last_tcp_rpy_ = {tcp.rpy.rx, tcp.rpy.ry, tcp.rpy.rz};
        have_tcp_ = true;

        geometry_msgs::msg::PoseStamped msg;
        msg.header.stamp = now();
        msg.header.frame_id = tcp_frame_id_;
        msg.pose.position.x = last_tcp_xyz_m_[0];
        msg.pose.position.y = last_tcp_xyz_m_[1];
        msg.pose.position.z = last_tcp_xyz_m_[2];
        msg.pose.orientation = quaternionFromRpy(last_tcp_rpy_[0], last_tcp_rpy_[1], last_tcp_rpy_[2]);
        tcp_pub_->publish(msg);

        std_msgs::msg::Bool gripper_state;
        gripper_state.data = last_gripper_closed_;
        gripper_state_pub_->publish(gripper_state);
    }

    void onEefDelta(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        const std::array<double, 6> delta = {
            msg->twist.linear.x,
            msg->twist.linear.y,
            msg->twist.linear.z,
            msg->twist.angular.x,
            msg->twist.angular.y,
            msg->twist.angular.z,
        };

        if (!validateDelta(delta)) {
            return;
        }

        if (enforce_workspace_ && !have_tcp_) {
            CartesianPose tcp;
            if (!readTcp(tcp)) {
                publishStatus("reject:no_tcp");
                RCLCPP_WARN(get_logger(), "Reject EEF delta: no valid TCP pose for workspace check");
                return;
            }
            last_tcp_xyz_m_ = {tcp.tran.x * sdk_to_m_, tcp.tran.y * sdk_to_m_, tcp.tran.z * sdk_to_m_};
            last_tcp_rpy_ = {tcp.rpy.rx, tcp.rpy.ry, tcp.rpy.rz};
            have_tcp_ = true;
        }

        if (enforce_workspace_) {
            const std::array<double, 3> target = {
                last_tcp_xyz_m_[0] + delta[0],
                last_tcp_xyz_m_[1] + delta[1],
                last_tcp_xyz_m_[2] + delta[2],
            };
            if (!insideWorkspace(target)) {
                publishStatus("reject:workspace");
                RCLCPP_WARN(
                    get_logger(), "Reject EEF delta: target outside workspace [%.4f %.4f %.4f]",
                    target[0], target[1], target[2]);
                return;
            }
        } else {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 3000,
                "Workspace check disabled; only per-step delta limits are active");
        }

        last_command_time_ = now();

        if (!enable_motion_) {
            publishStatus("dry_run:eef_delta_ok");
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "EEF delta accepted in dry-run mode");
            return;
        }

        CartesianPose delta_pose{};
        delta_pose.tran.x = delta[0] * m_to_sdk_;
        delta_pose.tran.y = delta[1] * m_to_sdk_;
        delta_pose.tran.z = delta[2] * m_to_sdk_;
        delta_pose.rpy.rx = delta[3];
        delta_pose.rpy.ry = delta[4];
        delta_pose.rpy.rz = delta[5];

        int queue_num = 0;
        const int res = robot_.servo_p(&delta_pose, INCR, static_cast<unsigned int>(servo_step_num_), &queue_num, nullptr);
        if (res != 0) {
            publishStatus("reject:servo_p_failed");
            RCLCPP_ERROR(get_logger(), "servo_p(INCR) failed: %d", res);
            return;
        }
        publishStatus("executed:eef_delta");
    }

    bool validateDelta(const std::array<double, 6> &delta)
    {
        if (!finite6(delta)) {
            publishStatus("reject:non_finite");
            return false;
        }
        if (norm3(delta[0], delta[1], delta[2]) > max_delta_translation_m_) {
            publishStatus("reject:delta_translation");
            return false;
        }
        if (norm3(delta[3], delta[4], delta[5]) > max_delta_rotation_rad_) {
            publishStatus("reject:delta_rotation");
            return false;
        }
        return true;
    }

    bool insideWorkspace(const std::array<double, 3> &target) const
    {
        return inRange(target[0], workspace_x_) &&
               inRange(target[1], workspace_y_) &&
               inRange(target[2], workspace_z_);
    }

    bool inRange(double value, const std::vector<double> &range) const
    {
        return range.size() == 2 && value >= range[0] && value <= range[1];
    }

    void onGripperCommand(const std_msgs::msg::Bool::SharedPtr msg)
    {
        last_gripper_closed_ = msg->data;
        last_command_time_ = now();

        if (!enable_motion_) {
            publishStatus(last_gripper_closed_ ? "dry_run:gripper_close" : "dry_run:gripper_open");
            publishTcpPose();
            return;
        }
        const int res = robot_.set_digital_output(
            IO_TOOL, gripper_tool_do_channel_, last_gripper_closed_ ? TRUE : FALSE);
        if (res != 0) {
            publishStatus("reject:gripper_io_failed");
            RCLCPP_ERROR(get_logger(), "set_digital_output(IO_TOOL,%d) failed: %d", gripper_tool_do_channel_, res);
            return;
        }
        publishStatus(last_gripper_closed_ ? "executed:gripper_close" : "executed:gripper_open");
        publishTcpPose();
    }

    void watchdog()
    {
        if (!connected_ || !enable_motion_) {
            return;
        }
        const double idle_sec = (now() - last_command_time_).seconds();
        if (idle_sec > command_timeout_sec_ && !watchdog_tripped_) {
            const int abort_res = robot_.motion_abort();
            watchdog_tripped_ = true;
            publishStatus("watchdog:motion_abort");
            RCLCPP_WARN(get_logger(), "Command watchdog timeout %.3fs, motion_abort() -> %d", idle_sec, abort_res);
        } else if (idle_sec <= command_timeout_sec_) {
            watchdog_tripped_ = false;
        }
    }

    void publishStatus(const std::string &status)
    {
        std_msgs::msg::String msg;
        msg.data = status;
        safety_status_pub_->publish(msg);
    }

    JAKAZuRobot robot_;
    bool connected_{false};
    bool have_tcp_{false};
    bool enable_motion_{false};
    bool auto_power_on_{true};
    bool auto_enable_robot_{true};
    bool use_actual_tcp_{true};
    bool enforce_workspace_{true};
    bool allow_zero_tcp_{false};
    bool enable_servo_mode_{true};
    bool last_gripper_closed_{false};
    bool watchdog_tripped_{false};
    int servo_step_num_{12};
    int gripper_tool_do_channel_{0};
    double publish_rate_hz_{30.0};
    double command_timeout_sec_{0.5};
    double max_delta_translation_m_{0.02};
    double max_delta_rotation_rad_{0.0872665};
    double tcp_zero_epsilon_m_{0.001};
    double sdk_to_m_{0.001};
    double m_to_sdk_{1000.0};
    std::string ip_;
    std::string tcp_frame_id_;
    std::string tcp_pose_topic_;
    std::string eef_delta_topic_;
    std::string gripper_command_topic_;
    std::string gripper_state_topic_;
    std::string safety_status_topic_;
    std::string sdk_position_unit_;
    std::vector<double> workspace_x_;
    std::vector<double> workspace_y_;
    std::vector<double> workspace_z_;
    std::array<double, 3> last_tcp_xyz_m_{0.0, 0.0, 0.0};
    std::array<double, 3> last_tcp_rpy_{0.0, 0.0, 0.0};
    rclcpp::Time last_command_time_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr tcp_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gripper_state_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr safety_status_pub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr eef_delta_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gripper_sub_;
    rclcpp::TimerBase::SharedPtr tcp_timer_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<JakaLumiEefSafetyBridge>());
    rclcpp::shutdown();
    return 0;
}
