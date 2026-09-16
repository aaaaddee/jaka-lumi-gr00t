// 中文注释说明：
// 1. 本节点把 MoveIt/ROS 的 FollowJointTrajectory 动作请求转换成 Lumi 外轴控制器的 HTTP API 调用。
// 2. 文件内部同时承担状态轮询、单位换算、停止/复位服务和 SIGINT 兜底停机逻辑。
// 3. 设备侧第 1 轴使用毫米，其余轴使用角度；ROS 侧则分别使用米和弧度，因此这里的换算非常关键。

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include <std_srvs/srv/empty.hpp>
#include <nlohmann/json.hpp>
#include <curl/curl.h>

// #include <memory>
#include <mutex>
#include <thread>
#include <chrono>
#include <string>

using namespace std::chrono_literals;
using json = nlohmann::json;
using std::placeholders::_1;
using std::placeholders::_2;

class LumiBodyServer : public rclcpp::Node
{
public:
    using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
    using GoalHandleFollowJointTrajectory = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;
    
    // 对外声明 stop API 包装函数：
    // 之所以放到 public，是为了让全局 SIGINT 处理逻辑在节点外部也能安全调用。
    // 就是如果我们在 main() 函数里捕获到 SIGINT 信号，我们也可以创建 LumiBodyServer 实例并调用 call_stop_api() 来确保设备安全停机。
    void call_stop_api();

    // 构造函数：
    // 1. 创建 FollowJointTrajectory 动作服务端，供 MoveIt 发送底盘轨迹。
    // 2. 创建 /joint_states 发布器以及 stop/reset 服务。
    // 3. 启动后台轮询线程，把设备状态持续同步为 ROS 关节状态。
    LumiBodyServer()
        : Node("lumi_body_server")
    {
        // 向上层暴露标准 FollowJointTrajectory 动作接口，供 MoveIt 直接下发轨迹目标。
        action_server_ = rclcpp_action::create_server<FollowJointTrajectory>(
            this,
            "/jaka_lumi_body_controller/follow_joint_trajectory",
            std::bind(&LumiBodyServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&LumiBodyServer::handle_cancel, this, std ::placeholders::_1),
            std::bind(&LumiBodyServer::handle_accepted, this, std::placeholders::_1));

        joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
            "/joint_states", 10);

        // 额外暴露 stop/reset 服务，方便调试和异常恢复。
        stop_srv_ = this->create_service<std_srvs::srv::Empty>(
            "lumi_body/stop",
            std::bind(&LumiBodyServer::stopService, this, _1, _2)
        );

        reset_srv_ = this->create_service<std_srvs::srv::Empty>(
            "lumi_body/reset",
            std::bind(&LumiBodyServer::resetService, this, _1, _2)
        );

        // 独立线程周期轮询设备状态，并把结果同步到 /joint_states。
        poll_thread_ = std::thread([this](){
            rclcpp::Rate rate(5); // 5 Hz
            while (rclcpp::ok() && running_) {
                this->pollStatus();
                rate.sleep();
            }
        });

        RCLCPP_INFO(this->get_logger(), "Lumi body FollowJointTrajectory action server ready!");
    }

    // 析构函数：
    // 负责停止轮询线程，确保节点退出时不会残留并发访问。
    ~LumiBodyServer()
    {
        running_ = false;
        if (poll_thread_.joinable())
            poll_thread_.join();
    }

private:
    rclcpp_action::Server<FollowJointTrajectory>::SharedPtr action_server_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr stop_srv_;
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_srv_;

    std::thread poll_thread_;
    std::mutex mtx_;
    bool running_{true};

    // 动作目标接收回调：收到新目标怎么处理，这里我们简单接受并执行，不做复杂的预处理或拒绝逻辑。
    // 当前实现对所有传入目标一律接受，并在后续 execute 中做真正的执行与异常处理。
    rclcpp_action::GoalResponse handle_goal(
        // 接收目标时的回调，参数包括目标 UUID 和目标内容。
        const rclcpp_action::GoalUUID &uuid,
        std::shared_ptr<const FollowJointTrajectory::Goal> goal)
    {
        (void)uuid;     // 当前实现不使用 UUID，但在更复杂的逻辑中可以用来区分不同目标。
        RCLCPP_INFO(this->get_logger(), "Received new trajectory goal.");     
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE; // 当前实现直接接受并执行，后续 execute() 会处理具体的执行逻辑和异常情况。
    }

    // 动作取消回调：收到取消请求时怎么处理，这里我们选择立即调用 stop API 停止底层设备，并返回 ACCEPT 允许上层取消。
    // 收到取消请求时立即发送 stop 指令到底层设备，并返回 ACCEPT 允许上层取消。
    rclcpp_action::CancelResponse handle_cancel(
        // 接收取消请求时的回调，参数是一个指向当前目标句柄的共享指针。
        const std::shared_ptr<GoalHandleFollowJointTrajectory> goal_handle)
    {
        RCLCPP_WARN(this->get_logger(), "Received request to cancel goal.");
        {
            // 加锁调用 stop API，确保在取消过程中不会有并发访问底层设备的情况。
            std::lock_guard<std::mutex> lock(mtx_);
            call_stop_api();
        }
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    // 动作接收完成回调：目标被接受后，真正怎么开始执行，这里我们选择在一个新的线程中调用 execute()，以避免阻塞 ROS executor 的回调线程。
    // 为避免阻塞 ROS executor，这里把真正执行逻辑放到分离线程中处理。
    void handle_accepted(const std::shared_ptr<GoalHandleFollowJointTrajectory> goal_handle)
    {
        // 直接在新线程中调用 execute()，并传入目标句柄。execute() 内部会处理具体的轨迹执行逻辑和异常情况。
        std::thread{std::bind(&LumiBodyServer::execute, this, goal_handle)}.detach();
    }

    // 具体的轨迹执行主体：
    // 1. 使能底盘外轴。
    // 2. 取轨迹最后一个点作为点到点目标，并把 ROS 单位转换成设备单位。
    // 3. 调用 HTTP moveto 接口并轮询等待到位。
    // 4. 发布一次反馈并向 MoveIt 返回 succeed/abort 结果。
    void execute(const std::shared_ptr<GoalHandleFollowJointTrajectory> goal_handle)
    {
        // 获取目标内容，这里是 FollowJointTrajectory::Goal 类型，包含了轨迹信息。
        const auto goal = goal_handle->get_goal();  
        // 创建结果对象，准备在执行完成后返回给 MoveIt。初始状态下 error_code 默认为 0，表示成功，我们会在执行过程中根据情况修改这个值。
        auto result = std::make_shared<FollowJointTrajectory::Result>();    
        // 执行期间持有互斥锁，避免 stop/reset 与轨迹执行并发访问底层接口。
        std::lock_guard<std::mutex> lock(mtx_);

        if (!enable_robot(true)) {
            RCLCPP_ERROR(this->get_logger(), "Lumi not enabled.");
            result->error_code = -10;
            goal_handle->abort(result);
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Lumi enabled.");

        RCLCPP_DEBUG(this->get_logger(), "Received trajectory with %ld points:", goal->trajectory.points.size());
        for (size_t i = 0; i < goal->trajectory.points.size(); ++i) {
            const auto &pt = goal->trajectory.points[i];
            std::stringstream ss;
            ss << "Point " << i << ": ";
            for (const auto &pos : pt.positions) {
                ss << pos << ", ";
            }
            RCLCPP_DEBUG(this->get_logger(), "%s", ss.str().c_str());
        }

        // 当前实现只使用最后一个轨迹点作为目标位姿，属于点到点控制。
        const auto& pt = goal->trajectory.points.back();
        RCLCPP_INFO(this->get_logger(), "Final target trajectory points: %.3f %.3f %.3f %.3f", 
                    pt.positions[0], pt.positions[1], pt.positions[2], pt.positions[3]);

        if (pt.positions.size() < 4) {
            RCLCPP_ERROR(this->get_logger(), "Trajectory point has fewer than 4 joints.");
            result->error_code = -1;
            goal_handle->abort(result);
            return;
        }

        // Lumi HTTP API 与 ROS 使用的单位不同：
        // 第 1 轴需要 mm，其余轴需要 degree。
        std::vector<double> converted_pos(4);
        converted_pos[0] = pt.positions[0] * 1000.0;                        // meters → mm
        converted_pos[1] = pt.positions[1] * 180.0 / M_PI;                  // radians → degrees
        converted_pos[2] = pt.positions[2] * 180.0 / M_PI;
        converted_pos[3] = pt.positions[3] * 180.0 / M_PI;

        RCLCPP_INFO(this->get_logger(), "Sending converted trajectory: %.2f mm, %.2f°, %.2f°, %.2f°",
                    converted_pos[0], converted_pos[1], converted_pos[2], converted_pos[3]);

        json payload;
        payload["pos"] = {
            converted_pos[0],
            converted_pos[1],
            converted_pos[2],
            converted_pos[3]};
        payload["vel"] = 100;
        payload["acc"] = 100;

        if (!call_move_to_api(payload))
        {
            RCLCPP_ERROR(this->get_logger(), "Moveto API call failed.");
            result->error_code = -2;
            goal_handle->abort(result);
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Moveto API call success.");

        if (!wait_until_reached(converted_pos)) {
            RCLCPP_ERROR(this->get_logger(), "Timeout waiting for robot to reach target.");
            result->error_code = -3;
            goal_handle->abort(result);
            return;
        }

        auto feedback = std::make_shared<FollowJointTrajectory::Feedback>();
        feedback->joint_names = goal->trajectory.joint_names;
        // 反馈保持 ROS 原生单位，避免上层再做二次换算。
        feedback->actual.positions = pt.positions;
        goal_handle->publish_feedback(feedback);
            

        // for (size_t i = 0; i < goal->trajectory.points.size(); ++i)
        // {
        //     auto &pt = goal->trajectory.points[i];
        //     if (pt.positions.size() < 4)
        //     {
        //         RCLCPP_ERROR(this->get_logger(), "Trajectory point has fewer than 4 joints.");
        //         result->error_code = -1;
        //         goal_handle->abort(result);
        //         return;
        //     }

        //     json payload;
        //     payload["pos"] = {
        //         pt.positions[0],
        //         pt.positions[1],
        //         pt.positions[2],
        //         pt.positions[3]};
        //     payload["vel"] = 100;
        //     payload["acc"] = 100;

        //     if (!call_move_to_api(payload))
        //     {
        //         RCLCPP_ERROR(this->get_logger(), "Moveto API call failed.");
        //         result->error_code = -2;
        //         goal_handle->abort(result);
        //         return;
        //     }
        //     RCLCPP_INFO(this->get_logger(), "Moveto API call success.");

        //     // Wait for robot to reach position
        //     if (!wait_until_reached(pt.positions)) {
        //         RCLCPP_ERROR(this->get_logger(), "Timeout waiting for robot to reach target.");
        //         result->error_code = -3;
        //         goal_handle->abort(result);
        //         return;
        //     }

        //     // Optionally publish feedback
        //     auto feedback = std::make_shared<FollowJointTrajectory::Feedback>();
        //     feedback->joint_names = goal->trajectory.joint_names;
        //     feedback->actual.positions = pt.positions;
        //     goal_handle->publish_feedback(feedback);
        // }

        RCLCPP_INFO(this->get_logger(), "Trajectory execution completed.");
        result->error_code = 0;
        goal_handle->succeed(result);
    }

    // 状态轮询线程函数：
    // 读取设备原始关节值，转换成 ROS 单位后发布到 /joint_states。
    void pollStatus()
    {
        std::vector<double> positions = read_current_positions();

        RCLCPP_DEBUG(this->get_logger(), "Current joint positions: %.2f %.2f %.2f %.2f",
            positions[0], positions[1], positions[2], positions[3]);

        if (positions.empty()) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, 
                                "Failed to read joint positions for publishing.");
            return;
        }

        sensor_msgs::msg::JointState msg;
        msg.header.stamp = this->now();
        for (size_t i = 0; i < positions.size(); i++) {
            msg.name.push_back("l_" + std::to_string(i + 1));

            // 第 1 轴是平移轴：mm -> m；其余轴是旋转轴：degree -> rad。
            double pos_converted = 0.0;
            if (i == 0) {
                // Prismatic joint: mm to meters
                pos_converted = positions[i] / 1000.0;
            } else {
                // Revolute joints: degrees to radians
                pos_converted = positions[i] * M_PI / 180.0;
            }

            msg.position.push_back(pos_converted);
        }

        RCLCPP_DEBUG(this->get_logger(), "Publishing converted joint positions: %.3f %.3f %.3f %.3f",
                    msg.position[0], msg.position[1], msg.position[2], msg.position[3]);

        joint_state_pub_->publish(msg);
    }

    // HTTP POST 工具函数：
    // 统一封装 JSON/空消息体 POST 调用，供 enable/moveto/stop/reset 等接口复用。
    // 注意：设备侧即使 HTTP 请求成功，也可能在 JSON status 中返回业务失败。
    bool http_post(const std::string& url, const std::string& payload)
    {
        CURL* curl = curl_easy_init();
        if (!curl) return false;

        std::string response;
        struct curl_slist *headers = nullptr;
        headers = curl_slist_append(headers, "Content-Type: application/json");

        curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
        curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
        curl_easy_setopt(curl, CURLOPT_POSTFIELDS, payload.c_str());
        curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, writeCallback);
        curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response);
        curl_easy_setopt(curl, CURLOPT_NOSIGNAL, 1L);
        curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT_MS, 2000L);
        curl_easy_setopt(curl, CURLOPT_TIMEOUT_MS, 15000L);

        CURLcode res = curl_easy_perform(curl);
        curl_easy_cleanup(curl);
        curl_slist_free_all(headers);

        if (res != CURLE_OK)
        {
            RCLCPP_ERROR(this->get_logger(), "HTTP POST request failed: url=%s, error=%s",
                         url.c_str(), curl_easy_strerror(res));
            return false;
        }

        RCLCPP_INFO(this->get_logger(), "HTTP POST response: url=%s, payload=%s, response=%s",
                    url.c_str(), payload.c_str(), response.c_str());

        if (response.empty()) {
            return true;
        }

        try {
            const auto j = json::parse(response);
            const int status = j.value("status", 0);
            if (status != 0) {
                RCLCPP_ERROR(this->get_logger(), "Lumi API returned failure: url=%s, status=%d, message=%s",
                             url.c_str(), status, j.value("message", "").c_str());
                return false;
            }
        } catch (const std::exception &e) {
            RCLCPP_WARN(this->get_logger(), "Could not parse HTTP POST response as JSON: url=%s, error=%s",
                        url.c_str(), e.what());
        }

        return true;
    }

    // HTTP GET 工具函数：
    // 向指定 URL 发起 GET，并把完整响应文本写入 out_response。
    bool http_get(const std::string& url, std::string& out_response)
    {
        CURL* curl = curl_easy_init();
        if (!curl) return false;

        curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
        curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, writeCallback);
        curl_easy_setopt(curl, CURLOPT_WRITEDATA, &out_response);

        CURLcode res = curl_easy_perform(curl);
        curl_easy_cleanup(curl);

        if (res != CURLE_OK)
        {
            RCLCPP_ERROR(this->get_logger(), "HTTP GET request failed: %s", curl_easy_strerror(res));
            return false;
        }
        else
        {
            RCLCPP_DEBUG(this->get_logger(), "HTTP GET request to Lumi.");
            return true;
        }
    }

    // libcurl 写回调：
    // 用于把 GET 请求得到的响应内容累积成字符串，供后续 JSON 解析。
    static size_t writeCallback(void *contents, size_t size, size_t nmemb, void *userp)
    {
        ((std::string*)userp)->append((char*)contents, size * nmemb);
        return size * nmemb;
    }

    // 设备使能封装：
    // 把 bool 语义转换成 Lumi HTTP 接口需要的 enable=1/0 负载。
    bool enable_robot(bool enable)
    {
        json payload;
        payload["enable"] = enable ? 1 : 0;
        std::string url = "http://192.168.10.90:5000/api/extaxis/enable";
        return http_post(url, payload.dump());
    }

    // moveto 接口封装：
    // 接收已经准备好的 JSON 负载并发送到 /api/extaxis/moveto。
    bool call_move_to_api(const json &payload)
    {
        std::string url = "http://192.168.10.90:5000/api/extaxis/moveto";
        return http_post(url, payload.dump());
    }

    // void call_stop_api()
    // {
    //     std::string url = "http://192.168.10.90:5000/api/extaxis/stop";
    //     http_post(url, "");
    // }

    // 到位等待函数：
    // 1. 最多轮询 50 次当前位置。
    // 2. 逐轴比较与目标值的差异是否落在 0.5 容差内。
    // 3. 若超时未到位则返回 false，供动作执行逻辑中止任务。
    bool wait_until_reached(const std::vector<double>& target_positions)
    {
        // 到位判定直接基于设备原始单位，0.5 表示约 0.5 mm / 0.5 deg 的容差。
        const int max_attempts = 50;
        int attempts = 0;

        while (attempts < max_attempts) {
            std::vector<double> current_pos = read_current_positions();

            if (current_pos.empty()) {
                RCLCPP_WARN(this->get_logger(), "Could not read current positions.");
                return false;
            }

            bool all_close = true;
            for (size_t i = 0; i < 4; i++) {
                if (std::abs(current_pos[i] - target_positions[i]) > 0.5) {
                    all_close = false;
                    break;
                }
            }

            if (all_close) {
                return true;
            }

            std::this_thread::sleep_for(200ms);
            ++attempts;
        }

        return false;
    }

    // 读取当前位置：
    // 访问状态接口并解析 4 轴原始位置，返回顺序按 id 对齐的数组。
    std::vector<double> read_current_positions()
    {
        std::string url = "http://192.168.10.90:5000/api/extaxis/status";
        std::string response;

        if (!http_get(url, response)) {
            return {};
        }

        std::vector<double> pos(4, 0.0);
        try {
            auto j = json::parse(response);
            for (const auto& joint : j) {
                int id = joint["id"];
                if (id >= 0 && id < 4) {
                    pos[id] = joint["pos"].get<double>();
                }
            }
        } catch (...) {
            return {};
        }
        return pos;
    }

    // stop 服务回调：
    // 供调试工具或上层节点直接调用 stop，不必经过动作取消流程。
    void stopService(
        const std::shared_ptr<std_srvs::srv::Empty::Request> /*req*/,
        std::shared_ptr<std_srvs::srv::Empty::Response> /*res*/)
    {
        call_stop_api();
        RCLCPP_INFO(this->get_logger(), "Stop command sent.");
    }

    // reset 服务回调：
    // 请求底层执行 reset，通常在设备错误恢复后重新清状态使用。
    void resetService(
        const std::shared_ptr<std_srvs::srv::Empty::Request> /*req*/,
        std::shared_ptr<std_srvs::srv::Empty::Response> /*res*/)
    {
        std::string url = "http://192.168.10.90:5000/api/extaxis/reset";
        http_post(url, "");
        RCLCPP_INFO(this->get_logger(), "Reset command sent.");
    }

};

std::shared_ptr<LumiBodyServer> lumi_action_node = nullptr;

void LumiBodyServer::call_stop_api()
{
    // 真正的 stop API 调用体：
    // 抽成独立成员函数后，动作取消与 SIGINT 退出都能复用同一实现。
    std::string url = "http://192.168.10.90:5000/api/extaxis/stop";
    http_post(url, "");
}

void sigintHandler(int /*sig*/) {
    // 进程级 Ctrl+C 处理：
    // 在 ROS 关闭前先尽量给底层发送 stop，避免程序退出而设备仍保持运动。
    if (lumi_action_node) {
        lumi_action_node->call_stop_api();
        RCLCPP_WARN(lumi_action_node->get_logger(), "SIGINT received! Stopping Lumi body via API...");
    }
    rclcpp::shutdown();
}

int main(int argc, char **argv)
{
    // 主函数：
    // 初始化 ROS、注册 SIGINT 兜底停机逻辑，并启动 LumiBodyServer。
    rclcpp::init(argc, argv);
    signal(SIGINT, sigintHandler);
    // 保存全局节点实例，确保 Ctrl+C 时能先发送 stop 指令再退出。
    lumi_action_node = std::make_shared<LumiBodyServer>();
    rclcpp::spin(lumi_action_node);
    // auto node = std::make_shared<LumiBodyServer>();
    // rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
