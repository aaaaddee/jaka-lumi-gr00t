// 中文注释说明：
// 1. 本节点通过 HTTP 接口轮询 Lumi 本体状态，并把启停、复位、移动与状态读取能力封装成 ROS 服务。
// 2. 它更像一个“服务型设备驱动”，适合在不需要标准 FollowJointTrajectory 动作接口时直接控制本体。
// 3. current_positions_ 缓存的是设备原始单位，而发布到 /joint_states 时会转换为 ROS 单位，维护时要格外注意。

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/empty.hpp>
#include "std_srvs/srv/set_bool.hpp"

#include "jaka_lumi_body_node/srv/move_service.hpp"
#include "jaka_lumi_body_node/srv/read_status_service.hpp"

#include <curl/curl.h>
#include <nlohmann/json.hpp>

#include <string>
#include <vector>
#include <thread>
#include <mutex>

using json = nlohmann::json;
using std::placeholders::_1;
using std::placeholders::_2;

class LumiBodyNode : public rclcpp::Node
{
public:
    // 构造函数：
    // 1. 初始化 ROS 节点名与 joint_states 发布器。
    // 2. 注册 stop/reset/enable/move/read_status 五类服务接口。
    // 3. 启动独立轮询线程，持续从 Lumi HTTP 接口同步底盘外轴状态。
    LumiBodyNode()
    : Node("lumi_body_node")
    {
        // 发布标准 joint_states，供 RViz、TF 和上层控制链路复用。
        pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

        // // Subscriber for target joint_states (from RViz sliders)
        // sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        //     "/joint_states", 10,
        //     std::bind(&LumiBodyNode::jointStateCallback, this, _1)
        // );

        // 对外暴露底层 HTTP 能力对应的 ROS 服务。
        stop_srv_ = this->create_service<std_srvs::srv::Empty>(
            "lumi_body/stop",
            std::bind(&LumiBodyNode::stopService, this, _1, _2)
        );

        reset_srv_ = this->create_service<std_srvs::srv::Empty>(
            "lumi_body/reset",
            std::bind(&LumiBodyNode::resetService, this, _1, _2)
        );

        enable_srv_ = this->create_service<std_srvs::srv::SetBool>(
            "lumi_body/enable",
            std::bind(&LumiBodyNode::enableService, this, _1, _2)
        );

        move_srv_ = this->create_service<jaka_lumi_body_node::srv::MoveService>(
            "lumi_body/move",
            std::bind(&LumiBodyNode::moveService, this, _1, _2)
        );

        read_status_srv_ = this->create_service<jaka_lumi_body_node::srv::ReadStatusService>(
            "lumi_body/read_status",
            std::bind(&LumiBodyNode::readStatusService, this, _1, _2)
        );

        current_positions_.resize(4, 0.0);

        // 单独线程定时读取设备状态，避免阻塞服务回调。
        poll_thread_ = std::thread([this](){
            rclcpp::Rate rate(2); // 2 Hz
            while (rclcpp::ok() && running_) {
                this->pollStatus();
                rate.sleep();
            }
        });

        RCLCPP_INFO(this->get_logger(), "Lumi body node started!");
    }

    // 析构函数：
    // 1. 通知后台轮询线程退出。
    // 2. 等待线程安全回收，避免节点析构时仍有 HTTP 访问在进行。
    ~LumiBodyNode()
    {
        running_ = false;
        if (poll_thread_.joinable())
            poll_thread_.join();
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
    // rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr stop_srv_;
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_srv_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;
    rclcpp::Service<jaka_lumi_body_node::srv::MoveService>::SharedPtr move_srv_;
    rclcpp::Service<jaka_lumi_body_node::srv::ReadStatusService>::SharedPtr read_status_srv_;

    std::thread poll_thread_;
    std::mutex mtx_;
    bool running_{true};

    std::vector<double> current_positions_;
    std::vector<double> last_commanded_positions_;

    // 角度转弧度：
    // 供旋转关节从设备 degree 单位转换到 ROS rad 单位时复用。
    inline double deg2rad(double deg) { return deg * M_PI / 180.0; }

    // 弧度转角度：
    // 当前文件里主要作为保留工具函数，便于后续把 ROS 命令转换回设备单位。
    inline double rad2deg(double rad) { return rad * 180.0 / M_PI; }

    // 周期读取 HTTP 状态接口，并同步发布 ROS joint_states。
    // 通过 HTTP 从 Lumi 设备读状态
    // 解析 JSON
    // 组装成 JointState
    // 发布到 /joint_states
    void pollStatus()
    {
        // 初始化 libcurl，执行 HTTP GET 请求获取设备状态。
        CURL* curl = curl_easy_init();
        // 注意：实际部署时应考虑 libcurl 的全局初始化和清理，以及线程安全问题。
        if (!curl) return;

        // 设置 HTTP GET 请求的 URL。
        std::string url = "http://192.168.10.90:5000/api/extaxis/status"; 
        curl_easy_setopt(curl, CURLOPT_URL, url.c_str());   

        std::string response_string;
        curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, &writeCallback);
        curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response_string);

        CURLcode res = curl_easy_perform(curl);
        if (res != CURLE_OK) {
            RCLCPP_WARN(this->get_logger(), "Failed HTTP GET");
            curl_easy_cleanup(curl);
            return;
        }

        curl_easy_cleanup(curl);

        // 设备返回的是 JSON 数组，每个元素代表一个轴的状态。
        try {
            auto j = json::parse(response_string);
            // 解析 JSON，转换为 ROS JointState 消息，放入 msg 中发布。
            sensor_msgs::msg::JointState msg;
            msg.header.stamp = this->get_clock()->now();

            std::vector<double> new_positions(4, 0.0);
            for (const auto& joint : j) {
                int id = joint["id"];
                if (id < 0 || id >= 4) continue;
                double raw_pos = joint["pos"].get<double>();
                double converted_pos = raw_pos;

                // 第 1 轴为平移轴：设备单位 mm，ROS 单位 m。
                if (id == 0) {
                    converted_pos = raw_pos / 1000.0;  // mm -> meters
                } else {
                    // 其余轴为旋转轴：设备单位 degree，ROS 单位 rad。
                    converted_pos = deg2rad(raw_pos);  // degrees -> radians
                }

                //msg.name.push_back("l-" + std::to_string(id+1));
                msg.name.push_back("l_" + std::to_string(id+1));
                msg.position.push_back(converted_pos);
                msg.velocity.push_back(joint["vel"].get<double>());  // Assuming velocity is in degrees/sec or mm/s, adjust if needed

                new_positions[id] = raw_pos;
            }

            {
                std::lock_guard<std::mutex> lock(mtx_);
                // 缓存里保留设备原始单位，便于服务接口与底层日志直接对齐。
                current_positions_ = new_positions;

                RCLCPP_DEBUG(this->get_logger(), 
                    "Read current position: [%.2f mm, %.2f deg, %.2f deg, %.2f deg]",
                    current_positions_[0], current_positions_[1],
                    current_positions_[2], current_positions_[3]);

                // // Initialize last_commanded_positions_ if empty
                // if (previous_positions_.empty()) {
                //     previous_positions_ = new_positions;
                //     RCLCPP_INFO(this->get_logger(), "Initialized previous_positions_ from hardware state.");
                // }
                // else {
                //     std::lock_guard<std::mutex> lock(mtx_);
                //     // Print only if significant change
                //     for (size_t i = 0; i < 4; ++i) {
                //         double delta = std::abs(current_positions_[i] - previous_positions_[i]);
                //         if ((i == 0 && delta > 1.0) || (i > 0 && delta > 1.0)) {  // mm for joint 0, degrees for 1–3
                //             RCLCPP_INFO(this->get_logger(), 
                //                 "Joint %zu changed: old=%.3f, new=%.3f (Δ=%.3f)", 
                //                 i, previous_positions_[i], current_positions_[i], delta);
                //         }
                //     }
                // }
            }

            pub_->publish(msg);

        } catch (const std::exception& e) {
            RCLCPP_WARN(this->get_logger(), "Failed to parse JSON: %s", e.what());
        }
    }

    // // Called whenever sliders in RViz publish new joint_states
    // void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
    // {
    //     if (msg->position.size() < 4) {
    //         RCLCPP_WARN(this->get_logger(), "Expected at least 4 joints, got %ld", msg->position.size());
    //         return;
    //     }

    //     std::vector<double> prev_positions;
    //     {
    //         std::lock_guard<std::mutex> lock(mtx_);
    //         prev_positions = current_positions_;
    //     }

    //     bool should_send = false;
    //     std::vector<double> pos_command;

    //     {
    //         std::lock_guard<std::mutex> lock(mtx_);
    //         if (last_commanded_positions_.empty()) {
    //             // We have not yet received hardware positions. Skip until ready.
    //             RCLCPP_WARN(this->get_logger(), "Skipping slider update: hardware state not yet available.");
    //             return;
    //         }
    //         pos_command = last_commanded_positions_;
    //     }


    //     for (size_t i = 0; i < 4; i++) {
    //         double new_val = msg->position[i];
    //         double last_cmd_val = pos_command[i];

    //         if (std::abs(new_val - last_cmd_val) > 1e-3) {
    //             // Check if it's different from current hardware too
    //             if (std::abs(new_val - prev_positions[i]) > 1e-3) {
    //                 pos_command[i] = new_val;
    //                 should_send = true;
    //                 RCLCPP_INFO(this->get_logger(), 
    //                     "Detected change for joint %zu: last commanded=%.5f, new=%.5f, current_hw=%.5f",
    //                     i, last_cmd_val, new_val, current_positions_[i]);
    //                 break;
    //             }
    //         }
    //     }

    //     if (should_send) {
    //         sendMoveTo(pos_command);
    //         {
    //             std::lock_guard<std::mutex> lock(mtx_);
    //             last_commanded_positions_ = pos_command;
    //         }
    //     }
    // }

    // move 服务回调：
    // 1. 校验请求是否携带 4 个目标轴值。
    // 2. 记录当前缓存位置并将目标通过 sendMoveTo 下发到底层 HTTP API。
    // 3. 粗略等待后依据 current_positions_ 做一次是否到位的结果判断。
    void moveService(const std::shared_ptr<jaka_lumi_body_node::srv::MoveService::Request> req,
                     std::shared_ptr<jaka_lumi_body_node::srv::MoveService::Response> res)
    {
        // move 服务要求调用方传入 4 轴目标，且默认使用设备原始单位。检查请求数组长度是不是 4
        if (req->target.size() != 4) {
            RCLCPP_WARN(this->get_logger(), "Target must have 4 elements.");
            res->success = false;
            return;
        }

        // 打印日志，说明收到目标位置，并显示当前缓存位置（设备原始单位）。这有助于调试服务调用和设备状态的关系。
        RCLCPP_INFO(this->get_logger(), "Received new target position: [%.2f mm, %.2f deg, %.2f deg, %.2f deg]",
                    req->target[0], req->target[1], req->target[2], req->target[3]);
        // 加锁读取当前缓存位置，
        // 为什么要加锁？
        // 因为 current_positions_ 可能正在被轮询线程更新，虽然我们这里是读操作，
        // 但为了保证数据一致性和避免潜在的竞态条件，还是需要加锁保护。
        {
            std::lock_guard<std::mutex> lock(mtx_);
            RCLCPP_INFO(this->get_logger(), 
                "Current position before move: [%.2f mm, %.2f deg, %.2f deg, %.2f deg]",
                current_positions_[0], current_positions_[1],
                current_positions_[2], current_positions_[3]);
        }
        // 调用辅助函数 sendMoveTo()把目标位置通过 HTTP POST 发送给 Lumi 设备。
        std::vector<double> cmd(req->target.begin(), req->target.end());
        sendMoveTo(cmd);

        // 发送目标后先做一次粗粒度等待，再结合缓存位置做结果判定。
        rclcpp::sleep_for(std::chrono::seconds(3));

        // 再次加锁读取 current_positions_，与目标位置比较判断是否到位。
        // 这里的误差阈值可以根据实际设备性能调整。
        std::lock_guard<std::mutex> lock(mtx_);
        bool reached = true;
        for (size_t i = 0; i < 4; ++i) {
            double err = std::abs(current_positions_[i] - cmd[i]);
            if ((i == 0 && err > 0.001) || (i > 0 && err > deg2rad(1.0))) {
                reached = false;
                break;
            }
        }

        res->success = reached;
        if (reached)
            RCLCPP_INFO(this->get_logger(), "Target reached.");
        else
            RCLCPP_WARN(this->get_logger(), "Target not reached. Current pos: [%.3f, %.3f, %.3f, %.3f]",
                current_positions_[0], current_positions_[1], current_positions_[2], current_positions_[3]);
    }

    // 发送 moveto 指令：
    // 1. 把 4 轴目标位置、速度和加速度封装为 JSON。
    // 2. 通过 HTTP POST 调用 Lumi 的 /api/extaxis/moveto 接口。
    // 3. 本实现不做单位自动换算，因此调用者必须保证输入已是设备侧期望单位。
    void sendMoveTo(const std::vector<double>& pos_command)
    {
        // std::vector<double> pos_command_api(4);
        // pos_command_api[0] = pos_command_ros[0] * 1000.0;  // meters -> mm
        // pos_command_api[1] = rad2deg(pos_command_ros[1]); // radians -> degrees
        // pos_command_api[2] = rad2deg(pos_command_ros[2]);
        // pos_command_api[3] = rad2deg(pos_command_ros[3]);

        // 当前实现直接把输入值原样发送给底层接口，因此调用方需要自行保证单位正确。
        json j;
        j["pos"] = pos_command;
        j["vel"] = 100;
        j["acc"] = 100;

        std::string payload = j.dump();

        CURL* curl = curl_easy_init();
        if (!curl) return;

        std::string url = "http://192.168.10.90:5000/api/extaxis/moveto";
        curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
        curl_easy_setopt(curl, CURLOPT_POSTFIELDS, payload.c_str());

        struct curl_slist *headers = nullptr;
        headers = curl_slist_append(headers, "Content-Type: application/json");
        curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);

        CURLcode res = curl_easy_perform(curl);
        if (res != CURLE_OK) {
            RCLCPP_WARN(this->get_logger(), "HTTP POST failed");
        } else {
            RCLCPP_INFO(this->get_logger(), "Sent moveto command to Lumi.");
        }

        curl_slist_free_all(headers);
        curl_easy_cleanup(curl);
    }

    // read_status 服务回调：
    // 1. 直接返回最近一次轮询缓存下来的 4 轴原始位置。
    // 2. 不主动访问硬件，因此响应快，但数据新鲜度取决于轮询周期。
    void readStatusService(
        const std::shared_ptr<jaka_lumi_body_node::srv::ReadStatusService::Request> /*req*/,
        std::shared_ptr<jaka_lumi_body_node::srv::ReadStatusService::Response> res)
    {
        std::lock_guard<std::mutex> lock(mtx_);
        res->position = {current_positions_[0], current_positions_[1], current_positions_[2], current_positions_[3]};
        RCLCPP_INFO(this->get_logger(), 
            "Read status service called. Current pos: [%.3f, %.3f, %.3f, %.3f]",
            current_positions_[0], current_positions_[1],
            current_positions_[2], current_positions_[3]);
    }

    // stop 服务回调：
    // 对应调用底层紧急停止接口，适用于运动中止或调试时人工刹车。
    void stopService(
        const std::shared_ptr<std_srvs::srv::Empty::Request> /*req*/,
        std::shared_ptr<std_srvs::srv::Empty::Response> /*res*/)
    {
        sendSimplePost("/api/extaxis/stop");
        RCLCPP_INFO(this->get_logger(), "Stop command sent.");
    }

    // reset 服务回调：
    // 请求 Lumi 控制端执行 reset，通常用于故障恢复或重新清理运动状态。
    void resetService(
        const std::shared_ptr<std_srvs::srv::Empty::Request> /*req*/,
        std::shared_ptr<std_srvs::srv::Empty::Response> /*res*/)
    {
        sendSimplePost("/api/extaxis/reset");
        RCLCPP_INFO(this->get_logger(), "Reset command sent.");
    }

    // enable 服务回调：
    // 1. 把 ROS SetBool 请求转换成 Lumi 所需的 enable=1/0 JSON。
    // 2. 通过 HTTP POST 控制外轴上使能或下使能。
    // 3. 把 HTTP 调用是否成功映射回服务响应 success 字段。
    void enableService(
        const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
        std::shared_ptr<std_srvs::srv::SetBool::Response> res)
    {
        // enable/disable 接口使用 1/0 映射布尔量。
        json j;
        j["enable"] = req->data ? 1 : 0;

        std::string payload = j.dump();

        CURL* curl = curl_easy_init();
        if (!curl) {
            res->success = false;
            return;
        }

        std::string url = "http://192.168.10.90:5000/api/extaxis/enable";
        curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
        curl_easy_setopt(curl, CURLOPT_POSTFIELDS, payload.c_str());

        struct curl_slist *headers = nullptr;
        headers = curl_slist_append(headers, "Content-Type: application/json");
        curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);

        CURLcode http_res = curl_easy_perform(curl);
        if (http_res != CURLE_OK) {
            res->success = false;
            RCLCPP_WARN(this->get_logger(), "HTTP POST failed");
        } else {
            res->success = true;
            if (req->data)
                RCLCPP_INFO(this->get_logger(), "Enable command sent to Lumi.");
            else
                RCLCPP_INFO(this->get_logger(), "Disable command sent to Lumi.");
        }

        curl_slist_free_all(headers);
        curl_easy_cleanup(curl);
    }

    // 简单 POST 工具函数：
    // 用于 stop/reset 这类“只需要命中某个端点即可”的接口调用，消息体为空字符串。
    void sendSimplePost(const std::string& endpoint)
    {
        CURL* curl = curl_easy_init();
        if (!curl) return;

        std::string url = "http://192.168.10.90:5000" + endpoint;
        curl_easy_setopt(curl, CURLOPT_URL, url.c_str());

        // POST with empty body
        curl_easy_setopt(curl, CURLOPT_POSTFIELDS, "");

        CURLcode res = curl_easy_perform(curl);
        if (res != CURLE_OK) {
            RCLCPP_WARN(this->get_logger(), "HTTP POST failed for %s", endpoint.c_str());
        }

        curl_easy_cleanup(curl);
    }

    // libcurl 回调：
    // 把收到的 HTTP 响应字节流追加到传入的 std::string 缓冲区。
    static size_t writeCallback(void* contents, size_t size, size_t nmemb, void* userp)
    {
        ((std::string*)userp)->append((char*)contents, size * nmemb);
        return size * nmemb;
    }
};

int main(int argc, char** argv)
{
    // 主函数：
    // 初始化 ROS 运行时，创建 LumiBodyNode 并进入 spin，直到收到退出信号。
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LumiBodyNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
