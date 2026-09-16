// 这个文件实现 JAKA Lumi AGV 底盘的 ROS 2 节点。
// 当前版本的设计目标不是“一次性做成最终产品”，而是先把已证实的底盘能力稳定接入 ROS 2。
// 目前已经确认的底盘通信方式来自 compose demo：
// 1. 使用 TCP socket 连接到底盘控制器。
// 2. 控制器地址默认是 192.168.10.10:31001。
// 3. 发送的数据不是 HTTP 请求，而是形如 /api/... 的命令字符串。
// 4. 响应数据是 JSON，需要用 uuid 做请求响应匹配。
// 5. 当前唯一真正被 demo 证实的运动能力是“按 marker 导航”。
// 因此，这个节点目前优先实现：
// - move_to_marker action
// - cancel_task service
// - 周期 robot_status 拉取
// - odom / joint_states / state 反馈
// 而没有把未证实的 enable/stop/reset/cmd_vel 真机协议硬编码进去。

// 这是 move_to_marker action 的自动生成头文件。
// action 比 service 更适合表示“耗时较长且需要反馈/取消”的导航任务。
#include "jaka_lumi_agv_server/action/move_to_marker.hpp"

// Twist 用来接收 /cmd_vel 输入。
#include "geometry_msgs/msg/twist.hpp"
// TransformStamped 用来发布 odom -> base_link TF。
#include "geometry_msgs/msg/transform_stamped.hpp"
// Odometry 用来发布底盘位姿和速度。
#include "nav_msgs/msg/odometry.hpp"
// rclcpp 是 ROS 2 C++ 基础库。
#include "rclcpp/rclcpp.hpp"
// rclcpp_action 是 ROS 2 action 服务器/客户端支持库。
#include "rclcpp_action/rclcpp_action.hpp"
// JointState 用来发布轮子 joint 状态。
#include "sensor_msgs/msg/joint_state.hpp"
// 这里用简单字符串话题发布调试状态。
#include "std_msgs/msg/string.hpp"
// SetBool 用于 enable/disable 类服务。
#include "std_srvs/srv/set_bool.hpp"
// Trigger 用于 stop/reset/read_status/cancel_task 这类简单服务。
#include "std_srvs/srv/trigger.hpp"
// tf2 四元数工具，用于把 yaw 转成姿态四元数。
#include "tf2/LinearMath/Quaternion.h"
// TF 广播器，用于发布 odom -> base_link。
#include "tf2_ros/transform_broadcaster.h"

// algorithm 里会用到 std::find 和 std::clamp。
#include <algorithm>
// array 用来做固定长度接收缓冲区。
#include <array>
// arpa/inet 提供 inet_pton 等 IP 地址转换函数。
#include <arpa/inet.h>
// chrono 用来表示超时和轮询间隔。
#include <chrono>
// cmath 用来做 sin/cos/isfinite 等数学计算。
#include <cmath>
// memory 用来使用 unique_ptr/shared_ptr。
#include <memory>
// mutex 当前版本暂未使用，但保留可用于后续并发保护。
#include <mutex>
// netinet/in 提供 sockaddr_in 等网络结构。
#include <netinet/in.h>
// nlohmann::json 用来解析底盘返回的 JSON。
#include <nlohmann/json.hpp>
// optional 用来表示“有返回结果/无返回结果”。
#include <optional>
// random 用来生成 uuid。
#include <random>
// sstream 用来拼接字符串状态输出。
#include <sstream>
// string 是基础字符串类型。
#include <string>
// sys/socket 提供 socket/connect/send/recv 等接口。
#include <sys/socket.h>
// thread 用来把 action 执行放到独立线程。
#include <thread>
// unistd 提供 close。
#include <unistd.h>

// 匿名命名空间用于放当前翻译单元内部使用的小工具，避免符号泄漏到别的文件。
namespace
{
// 给 nlohmann::json 起一个更短的别名，后续代码更紧凑。
using json = nlohmann::json;

// 定义圆周率常量，后续如果需要弧度相关换算可以直接使用。
constexpr double kPi = 3.14159265358979323846;

// 生成一个 32 位十六进制 uuid 字符串。
// 这里不追求 RFC 标准格式，只追求“每次请求有足够唯一的标识”。
std::string generateUuidHex()
{
  // 使用线程局部随机数引擎，避免每次调用都重新初始化。
  static thread_local std::mt19937_64 rng{std::random_device{}()};
  // 定义十六进制字符表。
  static constexpr char hex_chars[] = "0123456789abcdef";
  // 先创建一个长度为 32 的字符串，默认填充字符 '0'。
  std::string uuid(32, '0');
  // 遍历字符串里的每一个字符位置。
  for (auto &ch : uuid) {
    // 随机挑一个十六进制字符写进去。
    ch = hex_chars[rng() % 16];
  }
  // 返回最终生成的 uuid。
  return uuid;
}

// 从 TCP 接收缓冲区中“拆出一个完整 JSON 对象”。
// 这是因为一次 recv 可能收到：
// 1. 半个 JSON
// 2. 一个 JSON
// 3. 多个 JSON 串在一起
// 所以不能再假设“一次 recv 就刚好是一个完整响应”。
std::optional<std::string> extractNextJsonObject(std::string &buffer)
{
  // start 记录第一个 '{' 出现的位置。
  std::size_t start = std::string::npos;
  // depth 用于花括号计数，帮助判断 JSON 对象何时闭合。
  int depth = 0;
  // in_string 表示当前是否在 JSON 字符串内部。
  bool in_string = false;
  // escaped 表示当前字符是否被反斜杠转义。
  bool escaped = false;

  // 从头扫描缓冲区的每一个字符。
  for (std::size_t i = 0; i < buffer.size(); ++i) {
    // 取出当前位置字符，后续统一基于它判断。
    const char ch = buffer[i];

    // 如果还没找到 JSON 起点，就先找第一个左花括号。
    if (start == std::string::npos) {
      // 一旦遇到 '{'，认为这是一个 JSON 对象的开始。
      if (ch == '{') {
        // 记录起始位置。
        start = i;
        // 遇到第一个 '{' 时深度记为 1。
        depth = 1;
      }
      // 没找到闭合前继续往后看。
      continue;
    }

    // 如果当前在字符串内部，那么大部分花括号都应该被忽略。
    if (in_string) {
      // 如果上一字符是反斜杠，那么本字符只是被转义的普通字符。
      if (escaped) {
        escaped = false;
      } else if (ch == '\\') {
        // 反斜杠说明下一字符会被转义。
        escaped = true;
      } else if (ch == '"') {
        // 未被转义的双引号意味着字符串结束。
        in_string = false;
      }
      // 字符串内部处理完就继续扫描下一个字符。
      continue;
    }

    // 进入字符串的起点。
    if (ch == '"') {
      in_string = true;
      continue;
    }
    // 在非字符串上下文里遇到 '{'，说明对象深度加一。
    if (ch == '{') {
      ++depth;
      continue;
    }
    // 在非字符串上下文里遇到 '}'，说明对象深度减一。
    if (ch == '}') {
      --depth;
      // 如果深度回到 0，说明一个完整 JSON 对象已经闭合。
      if (depth == 0) {
        // 从起点到当前下标提取完整 JSON 文本。
        const std::string json_text = buffer.substr(start, i - start + 1);
        // 把已经消费过的内容从缓冲区移除，保留剩余字节供下次继续拆包。
        buffer.erase(0, i + 1);
        // 返回提取出来的 JSON 字符串。
        return json_text;
      }
    }
  }

  // 如果已经找到过起点，但前面还有无关垃圾字节，就把垃圾字节裁掉。
  if (start != std::string::npos && start > 0) {
    buffer.erase(0, start);
  }
  // 如果还没找到完整 JSON，就返回空，等待后续 recv 补齐。
  return std::nullopt;
}
}  // namespace

// AgvState 用于统一保存底盘的当前状态。
// 不管底层来自 mock 还是 TCP backend，最后都汇总成同一份状态，方便上层发布和查询。
struct AgvState
{
  // enabled 表示节点层面是否允许运动。
  bool enabled{false};
  // estop 表示是否处于急停状态。
  bool estop{false};
  // use_mock_backend 标识当前状态是否来自 mock 后端。
  bool use_mock_backend{true};
  // navigation_busy 表示当前是否正在执行导航任务。
  bool navigation_busy{false};
  // move_succeeded 表示最近一次导航是否成功完成。
  bool move_succeeded{false};
  // move_status 记录底盘当前 move 状态，例如 idle/running/succeeded。
  std::string move_status{"idle"};
  // move_target 记录当前正在前往或最近一次前往的 marker。
  std::string move_target{};
  // linear_velocity 是底盘线速度。
  double linear_velocity{0.0};
  // angular_velocity 是底盘角速度。
  double angular_velocity{0.0};
  // wheel_left_velocity 是左轮角速度。
  double wheel_left_velocity{0.0};
  // wheel_right_velocity 是右轮角速度。
  double wheel_right_velocity{0.0};
  // wheel_left_position 是左轮累计角位置。
  double wheel_left_position{0.0};
  // wheel_right_position 是右轮累计角位置。
  double wheel_right_position{0.0};
  // x 是 odom 坐标系下的 x 位置。
  double x{0.0};
  // y 是 odom 坐标系下的 y 位置。
  double y{0.0};
  // yaw 是底盘朝向。
  double yaw{0.0};
};

// AgvBackend 是底盘后端的抽象接口。
// 它的目的就是把“ROS 节点逻辑”和“真实底盘协议/模拟逻辑”隔离开。
class AgvBackend
{
public:
  // 虚析构函数，保证通过基类指针删除派生类对象时行为正确。
  virtual ~AgvBackend() = default;

  // 设置启用状态。
  virtual bool setEnabled(bool enabled) = 0;
  // 停止运动。
  virtual bool stop() = 0;
  // 复位状态。
  virtual bool reset() = 0;
  // 设置速度命令。
  virtual bool setCommandVelocity(double linear_velocity, double angular_velocity) = 0;
  // 启动“移动到 marker”任务。
  virtual bool startMoveToMarker(const std::string &marker_name, std::string &message) = 0;
  // 取消当前任务。
  virtual bool cancelTask(std::string &message) = 0;
  // 周期更新内部状态。
  virtual void update(double dt) = 0;
  // 获取当前状态快照。
  virtual AgvState getState() const = 0;
};

// MockAgvBackend 提供一个不连真实底盘的模拟后端。
// 它的价值是：让 ROS 接口、action、topic、service 都能先跑通。
class MockAgvBackend : public AgvBackend
{
public:
  // 构造函数需要轮半径和轮距，这样 mock 才能做最基本的差速积分。
  MockAgvBackend(double wheel_radius, double wheel_track)
  : wheel_radius_(wheel_radius), wheel_track_(wheel_track)
  {
    // 明确标记当前状态来源于 mock backend。
    state_.use_mock_backend = true;
  }

  // 设置 mock 的启用状态。
  bool setEnabled(bool enabled) override
  {
    // 直接更新 enabled 标志。
    state_.enabled = enabled;
    // 如果被禁用，就顺手停掉当前速度。
    if (!enabled) {
      stop();
    }
    // mock 模式这里总是成功。
    return true;
  }

  // 停止 mock 底盘。
  bool stop() override
  {
    // 把线速度清零。
    state_.linear_velocity = 0.0;
    // 把角速度清零。
    state_.angular_velocity = 0.0;
    // 把左轮角速度清零。
    state_.wheel_left_velocity = 0.0;
    // 把右轮角速度清零。
    state_.wheel_right_velocity = 0.0;
    // 返回成功。
    return true;
  }

  // 复位 mock 状态。
  bool reset() override
  {
    // 先调用 stop，确保速度归零。
    stop();
    // 清除急停标记。
    state_.estop = false;
    // 左轮位置清零。
    state_.wheel_left_position = 0.0;
    // 右轮位置清零。
    state_.wheel_right_position = 0.0;
    // x 位置清零。
    state_.x = 0.0;
    // y 位置清零。
    state_.y = 0.0;
    // yaw 朝向清零。
    state_.yaw = 0.0;
    // 清除导航中标志。
    state_.navigation_busy = false;
    // 清除最近成功标志。
    state_.move_succeeded = false;
    // move 状态回到 idle。
    state_.move_status = "idle";
    // 清空目标 marker。
    state_.move_target.clear();
    // 返回成功。
    return true;
  }

  // 设置 mock 速度命令。
  bool setCommandVelocity(double linear_velocity, double angular_velocity) override
  {
    // 如果没有 enable 或处于急停，就不接受速度命令。
    if (!state_.enabled || state_.estop) {
      // 为了安全起见直接调用 stop。
      stop();
      // 返回失败。
      return false;
    }

    // 保存线速度。
    state_.linear_velocity = linear_velocity;
    // 保存角速度。
    state_.angular_velocity = angular_velocity;
    // 根据差速运动学计算左轮角速度。
    state_.wheel_left_velocity =
      (linear_velocity - angular_velocity * wheel_track_ / 2.0) / wheel_radius_;
    // 根据差速运动学计算右轮角速度。
    state_.wheel_right_velocity =
      (linear_velocity + angular_velocity * wheel_track_ / 2.0) / wheel_radius_;
    // 接受成功。
    return true;
  }

  // mock 的 move_to_marker 只做最小状态模拟，不做真实路径规划。
  bool startMoveToMarker(const std::string &marker_name, std::string &message) override
  {
    // 进入“导航中”。
    state_.navigation_busy = true;
    // 先把成功标志清掉。
    state_.move_succeeded = false;
    // move 状态改成 running。
    state_.move_status = "running";
    // 记录目标 marker 名称。
    state_.move_target = marker_name;
    // 返回一条便于调试的描述信息。
    message = "Mock AGV moving to marker " + marker_name;
    // mock 总是接受任务。
    return true;
  }

  // mock 的 cancel 直接把状态切到 canceled。
  bool cancelTask(std::string &message) override
  {
    // 取消“导航中”标志。
    state_.navigation_busy = false;
    // 清掉成功标志。
    state_.move_succeeded = false;
    // move 状态设置为 canceled。
    state_.move_status = "canceled";
    // 顺手停速。
    stop();
    // 给调用方返回一条说明。
    message = "Mock AGV task canceled";
    // 返回成功。
    return true;
  }

  // mock 的 update 根据当前速度做积分，并把 running 任务快速收敛到 succeeded。
  void update(double dt) override
  {
    // 左轮位置按角速度积分。
    state_.wheel_left_position += state_.wheel_left_velocity * dt;
    // 右轮位置按角速度积分。
    state_.wheel_right_position += state_.wheel_right_velocity * dt;
    // yaw 按角速度积分。
    state_.yaw += state_.angular_velocity * dt;
    // x 按当前朝向和线速度积分。
    state_.x += state_.linear_velocity * std::cos(state_.yaw) * dt;
    // y 按当前朝向和线速度积分。
    state_.y += state_.linear_velocity * std::sin(state_.yaw) * dt;
    // 如果当前在导航中，就让 mock 在一个 update 周期后直接完成。
    if (state_.navigation_busy) {
      // 不再忙。
      state_.navigation_busy = false;
      // 标记任务成功。
      state_.move_succeeded = true;
      // move 状态改成 succeeded。
      state_.move_status = "succeeded";
    }
  }

  // 返回当前 mock 状态。
  AgvState getState() const override
  {
    return state_;
  }

private:
  // 保存轮半径。
  double wheel_radius_;
  // 保存轮距。
  double wheel_track_;
  // 保存当前状态。
  AgvState state_;
};

// TcpBackendConfig 保存 TCP backend 所需的连接参数。
struct TcpBackendConfig
{
  // 默认主机地址来自 compose demo。
  std::string host{"192.168.10.10"};
  // 默认端口来自 compose demo。
  int port{31001};
  // connect 超时参数当前保留，但当前实现还没显式做非阻塞 connect 控制。
  int connect_timeout_ms{1000};
  // recv/send 超时会通过 setsockopt 写入 socket。
  int read_timeout_ms{200};
};

// TcpAgvBackend 是真实底盘协议的当前实现。
// 它遵循 compose demo 暴露出来的能力边界：
// - 支持 move marker
// - 支持 robot_status
// - 支持 move cancel
// - 未证实 cmd_vel / enable / reset 真机协议
class TcpAgvBackend : public AgvBackend
{
public:
  // 构造函数保存 TCP 参数和几何参数。
  TcpAgvBackend(const TcpBackendConfig &config, double wheel_radius, double wheel_track)
  : config_(config), wheel_radius_(wheel_radius), wheel_track_(wheel_track)
  {
    // 标记这是非 mock backend。
    state_.use_mock_backend = false;
  }

  // 析构函数负责关闭 socket，避免文件描述符泄漏。
  ~TcpAgvBackend() override
  {
    closeSocket();
  }

  // setEnabled 当前只是节点层开关，不映射到底层未知协议。
  bool setEnabled(bool enabled) override
  {
    // compose demo 未展示底盘 enable 协议；先保留节点层开关，不映射到底层未知接口。
    // 先更新节点层 enable 状态。
    state_.enabled = enabled;
    // 如果从启用切到禁用，就本地停掉速度。
    if (!enabled) {
      stop();
    }
    // 当前实现始终返回成功，因为这里只是本地状态切换。
    return true;
  }

  // stop 当前也是本地兜底，不调用任何未证实的真机协议。
  bool stop() override
  {
    // compose demo 未展示独立 stop 协议；这里只做本地停速兜底。
    // 线速度清零。
    state_.linear_velocity = 0.0;
    // 角速度清零。
    state_.angular_velocity = 0.0;
    // 左轮角速度清零。
    state_.wheel_left_velocity = 0.0;
    // 右轮角速度清零。
    state_.wheel_right_velocity = 0.0;
    // 返回成功。
    return true;
  }

  // reset 当前也只是清理本地状态，不假装调用了真实底盘 reset。
  bool reset() override
  {
    // compose demo 未展示 reset 协议；这里只做本地状态清理。
    // 清除急停状态。
    state_.estop = false;
    // 关闭 enabled 标志。
    state_.enabled = false;
    // 清除导航忙状态。
    state_.navigation_busy = false;
    // 清除成功标记。
    state_.move_succeeded = false;
    // 状态恢复成 idle。
    state_.move_status = "idle";
    // 清空目标 marker。
    state_.move_target.clear();
    // 线速度清零。
    state_.linear_velocity = 0.0;
    // 角速度清零。
    state_.angular_velocity = 0.0;
    // 左轮角速度清零。
    state_.wheel_left_velocity = 0.0;
    // 右轮角速度清零。
    state_.wheel_right_velocity = 0.0;
    // 返回成功。
    return true;
  }

  // setCommandVelocity 当前明确不支持，因为 compose demo 还没有给出真实速度接口。
  bool setCommandVelocity(double linear_velocity, double angular_velocity) override
  {
    // 明确告诉编译器这两个参数当前有意未使用。
    (void)linear_velocity;
    // 明确告诉编译器这两个参数当前有意未使用。
    (void)angular_velocity;
    // 现有 demo 只证实了 marker 导航，没有证实速度控制接口。
    // 因此这里直接返回 false，提醒上层不要误以为 cmd_vel 已打通真机。
    return false;
  }

  // startMoveToMarker 是当前最重要的真机接口。
  bool startMoveToMarker(const std::string &marker_name, std::string &message) override
  {
    // BUSY_NOW 时最多重试 3 次，避免无限循环。
    constexpr int kMaxBusyRetries = 3;
    // 每次循环都尝试发起一次 move 请求。
    for (int retry = 0; retry < kMaxBusyRetries; ++retry) {
      // 发送 /api/move?marker=... 命令到底盘。
      const auto response = sendApiCommand("/api/move?marker=" + marker_name);
      // 如果没有收到严格匹配的响应，底盘仍可能已经接受了命令。
      // 现场测试中出现过“实际已移动，但响应匹配超时”的情况，因此先用状态接口兜底确认。
      if (!response.has_value()) {
        if (confirmMoveAcceptedByStatus(marker_name, std::chrono::seconds(3), message)) {
          return true;
        }
        message = "Failed to send AGV move marker command: " + message;
        return false;
      }

      // 从 JSON 响应里提取 status 字段。
      const auto status = response->value("status", "");
      // 如果 status 是 OK，说明底盘接受了这次导航任务。
      if (status == "OK") {
        // 标记当前底盘进入导航任务中。
        state_.navigation_busy = true;
        // 清除上一次成功标记。
        state_.move_succeeded = false;
        // 当前任务状态置为 running。
        state_.move_status = "running";
        // 记录目标 marker。
        state_.move_target = marker_name;
        // 返回成功说明。
        message = "AGV started moving to marker " + marker_name;
        return true;
      }

      // 如果 status 是 BUSY_NOW，说明底盘当前正在执行其他任务。
      if (status == "BUSY_NOW") {
        // 先准备一个 cancel 返回消息。
        std::string cancel_message;
        // 先尝试取消旧任务。
        if (!cancelTask(cancel_message)) {
          message = "AGV is busy and cancel_task failed: " + cancel_message;
          return false;
        }
        // 取消之后再等待状态收敛到空闲/失败/已取消/已成功这些终态之一。
        if (!waitForMoveStatus({"idle", "failed", "canceled", "succeeded"}, std::chrono::seconds(5))) {
          message = "AGV stayed busy after cancel_task";
          return false;
        }
        // 状态收敛后回到循环开头，重试 move。
        continue;
      }

      // 如果 status 既不是 OK 也不是 BUSY_NOW，就按未知状态处理。
      message = "Unexpected AGV move response status: " + status;
      return false;
    }

    // 所有重试次数都耗尽后，返回失败。
    message = "AGV remained BUSY_NOW after max retries";
    return false;
  }

  // cancelTask 先看当前是否真的在 running，再决定要不要发 cancel。
  bool cancelTask(std::string &message) override
  {
    // 先通过 robot_status 查询当前导航状态。
    const auto status_response = sendApiCommand("/api/robot_status");
    // 如果连状态都查不到，就无法安全取消。
    if (!status_response.has_value()) {
      message = "Failed to query AGV status before cancel";
      return false;
    }

    // 从 results.move_status 中提取当前 move 状态。
    const auto move_status = status_response->value("results", json::object()).value("move_status", "");
    // 如果当前不是 running，就没必要真的发 cancel。
    if (move_status != "running") {
      // 本地 busy 标记清掉。
      state_.navigation_busy = false;
      // move_status 更新成实际状态，如果对方没给字段则回到 idle。
      state_.move_status = move_status.empty() ? "idle" : move_status;
      // 返回说明。
      message = "AGV is not running a move task";
      return true;
    }

    // 当前确实在 running，就发送真实取消命令。
    const auto cancel_response = sendApiCommand("/api/move/cancel");
    // 如果没有响应，说明取消失败。
    if (!cancel_response.has_value()) {
      message = "Failed to cancel AGV task";
      return false;
    }
    // 只有 status == OK 才认为取消请求被底盘接受。
    if (cancel_response->value("status", "") != "OK") {
      message = "AGV cancel response status is not OK";
      return false;
    }
    // 取消请求发出去之后，还要等待状态真正收敛。
    if (!waitForMoveStatus({"idle", "failed", "canceled", "succeeded"}, std::chrono::seconds(5))) {
      message = "AGV cancel sent but move_status did not settle";
      return false;
    }

    // 本地 busy 标记清掉。
    state_.navigation_busy = false;
    // 清除成功标记。
    state_.move_succeeded = false;
    // 本地状态记成 canceled。
    state_.move_status = "canceled";
    // 清掉目标 marker。
    state_.move_target.clear();
    // 返回说明。
    message = "AGV task canceled";
    return true;
  }

  // update 由 ROS 定时器周期调用，用于刷新底盘状态。
  void update(double dt) override
  {
    // 当前真实路径是周期轮询 /api/robot_status。
    const auto status_response = sendApiCommand("/api/robot_status");
    // 如果拿到了状态，就优先用真实状态覆盖本地状态。
    if (status_response.has_value()) {
      parseRobotStatus(*status_response);
      return;
    }

    // 状态接口失败时，保留命令积分兜底，避免 odom/joint_states 突然断掉。
    // 左轮位置继续按当前角速度积分。
    state_.wheel_left_position += state_.wheel_left_velocity * dt;
    // 右轮位置继续按当前角速度积分。
    state_.wheel_right_position += state_.wheel_right_velocity * dt;
    // yaw 继续按当前角速度积分。
    state_.yaw += state_.angular_velocity * dt;
    // x 按当前线速度和姿态积分。
    state_.x += state_.linear_velocity * std::cos(state_.yaw) * dt;
    // y 按当前线速度和姿态积分。
    state_.y += state_.linear_velocity * std::sin(state_.yaw) * dt;
  }

  // 返回当前 TCP backend 的状态快照。
  AgvState getState() const override
  {
    return state_;
  }

private:
  // move 命令没有拿到严格响应时，通过 robot_status 兜底确认是否已被底盘接受。
  bool confirmMoveAcceptedByStatus(const std::string &marker_name,
                                   std::chrono::milliseconds timeout,
                                   std::string &message)
  {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < timeout) {
      const auto status_response = sendApiCommand("/api/robot_status");
      if (status_response.has_value()) {
        parseRobotStatus(*status_response);

        const bool active_or_done =
          state_.move_status == "running" || state_.move_status == "succeeded";
        const bool target_matches =
          state_.move_target.empty() || state_.move_target == marker_name;

        if (active_or_done && target_matches) {
          state_.navigation_busy = (state_.move_status == "running");
          state_.move_succeeded = (state_.move_status == "succeeded");
          state_.move_target = marker_name;
          message = "AGV move command accepted, confirmed by robot_status";
          return true;
        }
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    message = "no move response and robot_status did not confirm running/succeeded";
    return false;
  }

  // 等待 move_status 进入指定终态集合。
  bool waitForMoveStatus(const std::initializer_list<std::string> &expected_states,
                         std::chrono::milliseconds timeout)
  {
    // 记录开始等待的时间。
    const auto start = std::chrono::steady_clock::now();
    // 只要没超时就持续轮询。
    while (std::chrono::steady_clock::now() - start < timeout) {
      // 每次都查一次 robot_status。
      const auto status_response = sendApiCommand("/api/robot_status");
      // 查到了就更新本地状态。
      if (status_response.has_value()) {
        parseRobotStatus(*status_response);
        // 取出当前 move_status。
        const auto current = state_.move_status;
        // 如果当前状态落进期待集合，就认为等待成功。
        if (std::find(expected_states.begin(), expected_states.end(), current) != expected_states.end()) {
          return true;
        }
      }
      // 每次查询之间睡 200ms，避免打太快。
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    // 超时仍未收敛则返回 false。
    return false;
  }

  // 如果当前还没建连，就建立到底盘控制器的 TCP 连接。
  bool connectIfNeeded()
  {
    // 如果 socket 已经存在，就复用现有连接。
    if (socket_fd_ >= 0) {
      return true;
    }
    // 端口非法时直接失败。
    if (config_.port <= 0) {
      return false;
    }

    // 创建一个 TCP socket。
    socket_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    // 如果 socket 创建失败，直接返回 false。
    if (socket_fd_ < 0) {
      return false;
    }

    // 构造超时参数。
    struct timeval tv;
    // 秒部分。
    tv.tv_sec = config_.read_timeout_ms / 1000;
    // 微秒部分。
    tv.tv_usec = (config_.read_timeout_ms % 1000) * 1000;
    // 给接收设置超时。
    setsockopt(socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    // 给发送设置超时。
    setsockopt(socket_fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    // 创建服务端地址结构。
    sockaddr_in server_addr {};
    // 指定 IPv4。
    server_addr.sin_family = AF_INET;
    // 把端口转为网络字节序。
    server_addr.sin_port = htons(static_cast<uint16_t>(config_.port));
    // 把字符串 IP 转成二进制 IP 地址。
    if (::inet_pton(AF_INET, config_.host.c_str(), &server_addr.sin_addr) <= 0) {
      // 如果地址转换失败，就清理 socket。
      closeSocket();
      // 返回失败。
      return false;
    }

    // 真正发起 TCP 连接。
    if (::connect(socket_fd_, reinterpret_cast<sockaddr *>(&server_addr), sizeof(server_addr)) < 0) {
      // 连接失败则关闭 socket。
      closeSocket();
      // 返回失败。
      return false;
    }

    // 新连接建立后清空接收缓冲区。
    recv_buffer_.clear();
    // 返回成功。
    return true;
  }

  // 关闭当前 socket，并清空接收缓冲区。
  void closeSocket()
  {
    // 只有在 socket 有效时才真的 close。
    if (socket_fd_ >= 0) {
      ::close(socket_fd_);
      socket_fd_ = -1;
    }
    // 清理所有残留接收数据。
    recv_buffer_.clear();
  }

  // sendApiCommand 是 AGV 调用底层网络接口的核心函数。
  // 它负责：
  // 1. 确保 TCP 已连接。
  // 2. 给命令拼接 uuid。
  // 3. 通过 send 发送 /api/... 命令。
  // 4. 通过 recv 不断收包。
  // 5. 从 recv_buffer_ 中拆出完整 JSON。
  // 6. 只返回 type=response 且 uuid 匹配当前请求的那条响应。
  std::optional<json> sendApiCommand(const std::string &command)
  {
    // 如果 TCP 连接没准备好，就直接返回空。
    if (!connectIfNeeded()) {
      return std::nullopt;
    }

    // 为这次请求生成唯一 uuid。
    const std::string uuid = generateUuidHex();
    // 如果命令里还没有问号，就用 ?uuid=...；否则用 &uuid=...。
    const std::string command_with_uuid =
      command.find('?') == std::string::npos ?
      command + "?uuid=" + uuid :
      command + "&uuid=" + uuid;

    // 把命令字符串发到底盘 socket。
    const auto written = ::send(socket_fd_, command_with_uuid.c_str(), command_with_uuid.size(), 0);
    // 如果 send 失败，就关闭连接并返回空。
    if (written < 0) {
      closeSocket();
      return std::nullopt;
    }

    // 进入等待响应的主循环。
    while (true) {
      // 先优先处理已经在缓冲区里的数据，避免每次都马上去 recv。
      while (true) {
        // 尝试从接收缓冲区拆出一个完整 JSON 对象。
        auto maybe_json_text = extractNextJsonObject(recv_buffer_);
        // 如果暂时拆不出完整 JSON，就跳出内层循环去 recv 更多字节。
        if (!maybe_json_text.has_value()) {
          break;
        }
        try {
          // 把拆出来的 JSON 文本解析成 JSON 对象。
          auto response = json::parse(*maybe_json_text);
          // 只有 type=response 且 uuid 匹配当前请求，才是我们要的响应。
          if (response.value("type", "") == "response" && response.value("uuid", "") == uuid) {
            return std::optional<json>(response);
          }
        } catch (...) {
          // 如果当前这段 JSON 解析失败，就忽略掉继续找下一个。
          continue;
        }
      }

      // 创建一个临时接收缓冲区，长度 4096 字节。
      std::array<char, 4096> buffer {};
      // 从 socket 中读取新字节。
      const auto received = ::recv(socket_fd_, buffer.data(), buffer.size(), 0);
      // 如果 recv <= 0，说明连接断开或超时失败，当前请求返回空。
      if (received <= 0) {
        closeSocket();
        return std::nullopt;
      }
      // 把新收到的字节追加到长期接收缓冲区尾部。
      recv_buffer_.append(buffer.data(), static_cast<std::size_t>(received));
    }
  }

  // parseRobotStatus 用于把 /api/robot_status 的 JSON 投射到 AgvState。
  void parseRobotStatus(const json &response)
  {
    // 如果响应里有 results，就取 results；否则给一个空对象，避免后续 value 崩掉。
    const auto results = response.contains("results") ? response["results"] : json::object();
    // 取出 move_status，没有就保留原值。
    const auto move_status = results.value("move_status", state_.move_status);
    // 更新当前 move 状态。
    state_.move_status = move_status;
    // running 视为当前正在导航中。
    state_.navigation_busy = (move_status == "running");
    // succeeded 视为最近一次任务成功。
    state_.move_succeeded = (move_status == "succeeded");
    // 更新 move_target。
    state_.move_target = results.value("move_target", state_.move_target);
    // 更新急停状态。
    state_.estop = results.value("estop_state", state_.estop);

    // compose demo 里展示 current_pose 字段，但未明确单位。
    // 这里先直接透传，后续可根据真机返回样例再确定是否需要角度转弧度。
    // 只有当 current_pose 存在且是数组且长度至少为 3 时才尝试读取。
    if (results.contains("current_pose") && results["current_pose"].is_array() &&
        results["current_pose"].size() >= 3) {
      // 取 current_pose 数组引用。
      const auto &pose = results["current_pose"];
      // 如果第 0 个元素是数值，就更新 x。
      if (pose[0].is_number()) state_.x = pose[0].get<double>();
      // 如果第 1 个元素是数值，就更新 y。
      if (pose[1].is_number()) state_.y = pose[1].get<double>();
      // 如果第 2 个元素是数值，就更新 yaw。
      if (pose[2].is_number()) state_.yaw = pose[2].get<double>();
    }
  }

  // 保存 TCP 配置。
  TcpBackendConfig config_;
  // 保存轮半径，后续如果补轮速/里程计映射会继续用到。
  double wheel_radius_;
  // 保存轮距。
  double wheel_track_;
  // 当前 socket 文件描述符，-1 表示未连接。
  int socket_fd_{-1};
  // 长期接收缓冲区，用于跨多次 recv 拼接 JSON。
  std::string recv_buffer_;
  // 当前底盘状态。
  AgvState state_;
};

// JakaLumiAgvServer 是 ROS 2 节点本体。
// 它负责：
// - 管理 backend
// - 暴露 action / service / topic
// - 定时更新状态并发布 odom / joint_states / state
class JakaLumiAgvServer : public rclcpp::Node
{
public:
  // 给 action 类型起一个本地别名。
  using MoveToMarker = jaka_lumi_agv_server::action::MoveToMarker;
  // 给 action goal handle 类型起一个本地别名。
  using GoalHandleMoveToMarker = rclcpp_action::ServerGoalHandle<MoveToMarker>;

  // 构造函数完成节点初始化。
  JakaLumiAgvServer()
  : Node("jaka_lumi_agv_server")
  {
    // 读取 use_mock_backend 参数，默认 true 方便先跑通接口。
    use_mock_backend_ = declare_parameter("use_mock_backend", true);
    // 读取发布频率参数。
    publish_rate_hz_ = declare_parameter("publish_rate_hz", 50.0);
    // 读取轮半径参数。
    wheel_radius_ = declare_parameter("wheel_radius", 0.1);
    // 读取轮距参数。
    wheel_track_ = declare_parameter("wheel_track", 0.3586);
    // 读取最大线速度限幅参数。
    max_linear_velocity_ = declare_parameter("max_linear_velocity", 0.8);
    // 读取最大角速度限幅参数。
    max_angular_velocity_ = declare_parameter("max_angular_velocity", 1.5);
    // 读取 odom frame 名称。
    odom_frame_id_ = declare_parameter("odom_frame_id", std::string("odom"));
    // 读取 base frame 名称。
    base_frame_id_ = declare_parameter("base_frame_id", std::string("base_link"));
    // 读取 TCP 主机地址。
    tcp_host_ = declare_parameter("tcp_host", std::string("192.168.10.10"));
    // 读取 TCP 端口，默认 31001。
    tcp_port_ = declare_parameter("tcp_port", 31001);
    // 读取 connect 超时参数。
    tcp_connect_timeout_ms_ = declare_parameter("tcp_connect_timeout_ms", 1000);
    // 读取读超时参数。
    tcp_read_timeout_ms_ = declare_parameter("tcp_read_timeout_ms", 200);

    // 如果是非 mock 模式而端口非法，就直接抛异常，避免静默失败。
    if (!use_mock_backend_ && tcp_port_ <= 0) {
      throw std::runtime_error("tcp_port must be > 0 when use_mock_backend is false");
    }

    // 如果选择 mock，就创建 MockAgvBackend。
    if (use_mock_backend_) {
      backend_ = std::make_unique<MockAgvBackend>(wheel_radius_, wheel_track_);
    } else {
      // 否则准备 TCP backend 配置对象。
      TcpBackendConfig config;
      // 写入 host。
      config.host = tcp_host_;
      // 写入 port。
      config.port = tcp_port_;
      // 写入 connect timeout。
      config.connect_timeout_ms = tcp_connect_timeout_ms_;
      // 写入 read timeout。
      config.read_timeout_ms = tcp_read_timeout_ms_;
      // 创建真实 TCP backend。
      backend_ = std::make_unique<TcpAgvBackend>(config, wheel_radius_, wheel_track_);
    }

    // 当前保留 /cmd_vel 入口是为了 ROS 生态兼容，但真实底盘协议尚未证实速度接口。
    // 创建 /cmd_vel 订阅者。
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&JakaLumiAgvServer::cmdVelCallback, this, std::placeholders::_1));

    // 创建 /odom 发布者。
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    // 创建 /joint_states 发布者。
    joint_states_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    // 创建 AGV 字符串状态发布者。
    agv_state_pub_ = create_publisher<std_msgs::msg::String>("/jaka_lumi_agv/state", 10);
    // 创建 TF 广播器。
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // 创建 enable 服务。
    enable_srv_ = create_service<std_srvs::srv::SetBool>(
      "/jaka_lumi_agv/enable",
      std::bind(&JakaLumiAgvServer::enableCallback, this,
                std::placeholders::_1, std::placeholders::_2));
    // 创建 stop 服务。
    stop_srv_ = create_service<std_srvs::srv::Trigger>(
      "/jaka_lumi_agv/stop",
      std::bind(&JakaLumiAgvServer::stopCallback, this,
                std::placeholders::_1, std::placeholders::_2));
    // 创建 reset 服务。
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/jaka_lumi_agv/reset",
      std::bind(&JakaLumiAgvServer::resetCallback, this,
                std::placeholders::_1, std::placeholders::_2));
    // 创建 cancel_task 服务。
    cancel_task_srv_ = create_service<std_srvs::srv::Trigger>(
      "/jaka_lumi_agv/cancel_task",
      std::bind(&JakaLumiAgvServer::cancelTaskCallback, this,
                std::placeholders::_1, std::placeholders::_2));
    // 创建 read_status 服务。
    read_status_srv_ = create_service<std_srvs::srv::Trigger>(
      "/jaka_lumi_agv/read_status",
      std::bind(&JakaLumiAgvServer::readStatusCallback, this,
                std::placeholders::_1, std::placeholders::_2));

    // 创建 move_to_marker action server。
    move_to_marker_action_server_ = rclcpp_action::create_server<MoveToMarker>(
      this,
      "/jaka_lumi_agv/move_to_marker",
      std::bind(&JakaLumiAgvServer::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&JakaLumiAgvServer::handleCancel, this, std::placeholders::_1),
      std::bind(&JakaLumiAgvServer::handleAccepted, this, std::placeholders::_1));

    // 根据发布频率计算定时周期。
    auto period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_hz_));
    // 记录第一次 update 的起始时间。
    last_update_time_ = now();
    // 创建周期定时器，驱动 backend update 和状态发布。
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&JakaLumiAgvServer::onTimer, this));

    // 打印节点启动信息，方便现场确认参数是否生效。
    RCLCPP_INFO(get_logger(),
                "JAKA Lumi AGV server started. backend=%s, wheel_radius=%.4f, wheel_track=%.4f, tcp=%s:%d",
                use_mock_backend_ ? "mock" : "tcp",
                wheel_radius_, wheel_track_, tcp_host_.c_str(), tcp_port_);
  }

private:
  // handleGoal 决定是否接受一个新的 move_to_marker goal。
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & /*uuid*/,
    std::shared_ptr<const MoveToMarker::Goal> goal)
  {
    // 如果 marker 名为空，直接拒绝。
    if (goal->marker_name.empty()) {
      RCLCPP_WARN(get_logger(), "Rejected MoveToMarker goal because marker_name is empty");
      return rclcpp_action::GoalResponse::REJECT;
    }
    // 否则接受并开始执行。
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // handleCancel 决定是否接受取消请求。
  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandleMoveToMarker> /*goal_handle*/)
  {
    // 当前版本允许取消。
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  // handleAccepted 在 goal 被接受后启动后台执行线程。
  void handleAccepted(const std::shared_ptr<GoalHandleMoveToMarker> goal_handle)
  {
    // 单独起线程执行，避免阻塞 executor。
    std::thread{std::bind(&JakaLumiAgvServer::executeMoveToMarker, this, std::placeholders::_1), goal_handle}.detach();
  }

  // executeMoveToMarker 是 action 的主执行逻辑。
  void executeMoveToMarker(const std::shared_ptr<GoalHandleMoveToMarker> goal_handle)
  {
    // 取出目标对象。
    const auto goal = goal_handle->get_goal();
    // 创建 result 对象。
    auto result = std::make_shared<MoveToMarker::Result>();
    // 创建 feedback 对象。
    auto feedback = std::make_shared<MoveToMarker::Feedback>();

    // 先准备一个文本消息变量，用于接收 backend 返回说明。
    std::string message;
    // 先调用 backend 发起真正的导航任务。
    if (!backend_->startMoveToMarker(goal->marker_name, message)) {
      // 如果发起失败，则 result.success=false。
      result->success = false;
      // 写入失败消息。
      result->message = message;
      // 以 abort 结束 action。
      goal_handle->abort(result);
      return;
    }

    // 以 5Hz 频率轮询任务状态。
    rclcpp::Rate rate(5.0);
    // 只要 ROS 还在运行，就持续等待任务完成。
    while (rclcpp::ok()) {
      // 如果用户请求取消，则先取消底层任务。
      if (goal_handle->is_canceling()) {
        // 准备取消消息。
        std::string cancel_message;
        // 调用 backend 取消。
        backend_->cancelTask(cancel_message);
        // 标记结果失败。
        result->success = false;
        // 写入取消消息。
        result->message = cancel_message;
        // 以 canceled 结束 action。
        goal_handle->canceled(result);
        return;
      }

      // 获取 backend 当前状态。
      const auto state = backend_->getState();
      // 把 move_status 填进 feedback。
      feedback->move_status = state.move_status;
      // 把 move_target 填进 feedback。
      feedback->move_target = state.move_target;
      // 发布一次反馈。
      goal_handle->publish_feedback(feedback);

      // 如果状态已经成功，则 action succeed。
      if (state.move_status == "succeeded") {
        result->success = true;
        result->message = "AGV reached target marker " + goal->marker_name;
        goal_handle->succeed(result);
        return;
      }
      // 如果状态明确失败，则 action abort。
      if (state.move_status == "failed") {
        result->success = false;
        result->message = "AGV move task failed";
        goal_handle->abort(result);
        return;
      }
      // 如果状态明确被取消，则 action canceled。
      if (state.move_status == "canceled") {
        result->success = false;
        result->message = "AGV move task canceled";
        goal_handle->canceled(result);
        return;
      }

      // 还没结束就睡到下一个轮询周期。
      rate.sleep();
    }

    // 如果 ROS 关闭导致循环退出，则把 action 记为 abort。
    result->success = false;
    result->message = "ROS shutdown before AGV move completed";
    goal_handle->abort(result);
  }

  // /cmd_vel 的回调，目前主要做限幅和防御性处理。
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    // 如果输入里有 NaN/Inf，就强制 stop。
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
      RCLCPP_WARN(get_logger(),
                  "Received non-finite cmd_vel, force stop. linear.x=%.6f angular.z=%.6f",
                  msg->linear.x, msg->angular.z);
      backend_->stop();
      return;
    }

    // 对线速度做限幅。
    const double clamped_linear =
      std::clamp(msg->linear.x, -max_linear_velocity_, max_linear_velocity_);
    // 对角速度做限幅。
    const double clamped_angular =
      std::clamp(msg->angular.z, -max_angular_velocity_, max_angular_velocity_);

    // 把限幅后的速度给 backend。
    const bool accepted = backend_->setCommandVelocity(clamped_linear, clamped_angular);
    // 如果 backend 明确不接受，则节流打印警告，提醒当前真机协议没打通 cmd_vel。
    if (!accepted) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "cmd_vel is currently not mapped to a confirmed AGV protocol.");
    }
  }

  // enable 服务回调。
  void enableCallback(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                      std::shared_ptr<std_srvs::srv::SetBool::Response> response)
  {
    // 把请求透传给 backend。
    response->success = backend_->setEnabled(request->data);
    // 返回一条简短消息。
    response->message = request->data ? "AGV enabled" : "AGV disabled";
  }

  // stop 服务回调。
  void stopCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
                    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    // 调 backend stop。
    response->success = backend_->stop();
    // 当前明确标记这是本地 fallback 行为。
    response->message = "AGV stopped (local fallback)";
  }

  // reset 服务回调。
  void resetCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    // 调 backend reset。
    response->success = backend_->reset();
    // 当前明确标记这是本地 fallback 行为。
    response->message = "AGV reset (local fallback)";
  }

  // read_status 服务回调。
  void readStatusCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    // 先取当前状态。
    const auto state = backend_->getState();
    // 用 stringstream 拼接易读的状态字符串。
    std::stringstream ss;
    ss << "enabled=" << state.enabled
       << ", estop=" << state.estop
       << ", mock=" << state.use_mock_backend
       << ", move_status=" << state.move_status
       << ", move_target=" << state.move_target
       << ", pose=(" << state.x << ", " << state.y << ", " << state.yaw << ")"
       << ", twist=(" << state.linear_velocity << ", " << state.angular_velocity << ")"
       << ", wheels=(" << state.wheel_left_position << ", " << state.wheel_right_position << ")";
    // 当前 read_status 只要节点还活着，就认为服务调用本身成功。
    response->success = true;
    // 把状态字符串写回响应。
    response->message = ss.str();
  }

  // cancel_task 服务回调。
  void cancelTaskCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    // 准备接收 backend 返回消息。
    std::string message;
    // 把取消请求交给 backend。
    response->success = backend_->cancelTask(message);
    // 把 backend 消息写回响应。
    response->message = message;
  }

  // 定时器回调，驱动状态更新与 ROS 话题发布。
  void onTimer()
  {
    // 获取当前时间。
    const auto current_time = now();
    // 计算距离上次 update 经过了多少秒。
    const double dt = (current_time - last_update_time_).seconds();
    // 刷新 last_update_time_。
    last_update_time_ = current_time;
    // 调 backend 更新状态，dt 小于 0 时强行裁到 0。
    backend_->update(std::max(0.0, dt));

    // 取当前状态。
    const auto state = backend_->getState();
    // 发布 joint_states。
    publishJointStates(current_time, state);
    // 发布 odom 和 tf。
    publishOdometry(current_time, state);
    // 发布字符串状态。
    publishState(current_time, state);
  }

  // 发布轮子 joint states。
  void publishJointStates(const rclcpp::Time &stamp, const AgvState &state)
  {
    // 创建 JointState 消息对象。
    sensor_msgs::msg::JointState msg;
    // 写入时间戳。
    msg.header.stamp = stamp;
    // 写入关节名，顺序是右轮、左轮。
    msg.name = {"w_r", "w_l"};
    // 写入角位置。
    msg.position = {state.wheel_right_position, state.wheel_left_position};
    // 写入角速度。
    msg.velocity = {state.wheel_right_velocity, state.wheel_left_velocity};
    // 发布出去。
    joint_states_pub_->publish(msg);
  }

  // 发布里程计和 odom->base_link TF。
  void publishOdometry(const rclcpp::Time &stamp, const AgvState &state)
  {
    // 创建 Odometry 消息对象。
    nav_msgs::msg::Odometry odom;
    // 写入时间戳。
    odom.header.stamp = stamp;
    // 写入父坐标系名称。
    odom.header.frame_id = odom_frame_id_;
    // 写入子坐标系名称。
    odom.child_frame_id = base_frame_id_;
    // 写入 x 位置。
    odom.pose.pose.position.x = state.x;
    // 写入 y 位置。
    odom.pose.pose.position.y = state.y;
    // AGV 在 2D 平面运动，所以 z 固定为 0。
    odom.pose.pose.position.z = 0.0;
    // 创建四元数对象。
    tf2::Quaternion q;
    // 把 yaw 写成绕 Z 轴旋转。
    q.setRPY(0.0, 0.0, state.yaw);
    // 写入姿态四元数 x。
    odom.pose.pose.orientation.x = q.x();
    // 写入姿态四元数 y。
    odom.pose.pose.orientation.y = q.y();
    // 写入姿态四元数 z。
    odom.pose.pose.orientation.z = q.z();
    // 写入姿态四元数 w。
    odom.pose.pose.orientation.w = q.w();
    // 写入线速度。
    odom.twist.twist.linear.x = state.linear_velocity;
    // 写入角速度。
    odom.twist.twist.angular.z = state.angular_velocity;
    // 发布 odom。
    odom_pub_->publish(odom);

    // 额外再构造一份 TF 消息。
    geometry_msgs::msg::TransformStamped tf_msg;
    // TF 头和 odom 头保持一致。
    tf_msg.header = odom.header;
    // 子坐标系名称与 odom.child_frame_id 一致。
    tf_msg.child_frame_id = base_frame_id_;
    // TF 平移 x。
    tf_msg.transform.translation.x = state.x;
    // TF 平移 y。
    tf_msg.transform.translation.y = state.y;
    // TF 平移 z 恒为 0。
    tf_msg.transform.translation.z = 0.0;
    // TF 旋转直接复用 odom 的姿态。
    tf_msg.transform.rotation = odom.pose.pose.orientation;
    // 广播 TF。
    tf_broadcaster_->sendTransform(tf_msg);
  }

  // 发布字符串状态，方便快速调试。
  void publishState(const rclcpp::Time &stamp, const AgvState &state)
  {
    // 创建字符串消息。
    std_msgs::msg::String msg;
    // 构造状态文本。
    std::stringstream ss;
    ss << "stamp=" << stamp.seconds()
       << ", enabled=" << state.enabled
       << ", estop=" << state.estop
       << ", mock=" << state.use_mock_backend
       << ", move_status=" << state.move_status
       << ", move_target=" << state.move_target
       << ", linear=" << state.linear_velocity
       << ", angular=" << state.angular_velocity;
    // 把文本写进消息体。
    msg.data = ss.str();
    // 发布出去。
    agv_state_pub_->publish(msg);
  }

  // 是否使用 mock backend。
  bool use_mock_backend_{true};
  // 定时发布频率。
  double publish_rate_hz_{50.0};
  // 轮半径参数。
  double wheel_radius_{0.1};
  // 轮距参数。
  double wheel_track_{0.3586};
  // cmd_vel 线速度限幅。
  double max_linear_velocity_{0.8};
  // cmd_vel 角速度限幅。
  double max_angular_velocity_{1.5};
  // odom frame 名称。
  std::string odom_frame_id_{"odom"};
  // base frame 名称。
  std::string base_frame_id_{"base_link"};
  // TCP 主机。
  std::string tcp_host_{"192.168.10.10"};
  // TCP 端口。
  int tcp_port_{31001};
  // connect 超时参数。
  int tcp_connect_timeout_ms_{1000};
  // 读超时参数。
  int tcp_read_timeout_ms_{200};
  // 上次 update 的时间戳。
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};

  // backend 指针，实际指向 mock 或 tcp 实现。
  std::unique_ptr<AgvBackend> backend_;
  // /cmd_vel 订阅者。
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  // /odom 发布者。
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  // /joint_states 发布者。
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_states_pub_;
  // /jaka_lumi_agv/state 发布者。
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr agv_state_pub_;
  // TF 广播器。
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  // enable 服务对象。
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;
  // stop 服务对象。
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
  // reset 服务对象。
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  // cancel_task 服务对象。
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_task_srv_;
  // read_status 服务对象。
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr read_status_srv_;
  // move_to_marker action server。
  rclcpp_action::Server<MoveToMarker>::SharedPtr move_to_marker_action_server_;
  // 周期定时器。
  rclcpp::TimerBase::SharedPtr timer_;
};

// 程序入口。
int main(int argc, char *argv[])
{
  // 初始化 ROS 2。
  rclcpp::init(argc, argv);
  // 创建节点对象。
  auto node = std::make_shared<JakaLumiAgvServer>();
  // 进入 spin 循环处理回调。
  rclcpp::spin(node);
  // 退出前关闭 ROS 2。
  rclcpp::shutdown();
  // 进程正常返回 0。
  return 0;
}
