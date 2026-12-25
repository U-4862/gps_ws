#include "XboxController/xbox_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>
#include <utility>

namespace xbox {

namespace {

constexpr int kShutdownStopFrames = 3;
constexpr auto kShutdownStopGap = std::chrono::milliseconds(20);

}  // namespace

XboxNode::XboxNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("xbox_node", options)
{
    joy_topic_ = declare_parameter<std::string>("joy_topic", "/joy");
    live_ = declare_parameter<bool>("live", false);
    port_ = declare_parameter<std::string>("port", "/dev/ttyUSB0");
    const int64_t baud_param = declare_parameter<int64_t>("baudrate", 115200);
    baudrate_ = (baud_param > 0) ? static_cast<unsigned int>(baud_param) : 115200u;
    rate_hz_ = std::clamp(declare_parameter<double>("rate_hz", 20.0), 1.0, 200.0);

    XboxConfig cfg;
    cfg.max_stick = static_cast<float>(declare_parameter<double>("max_stick", 60.0));
    cfg.deadzone = static_cast<float>(declare_parameter<double>("deadzone", 0.12));
    cfg.ramp_rate = static_cast<float>(declare_parameter<double>("ramp_rate", 300.0));
    cfg.boost_gain = static_cast<float>(declare_parameter<double>("boost_gain", 0.8));
    cfg.timeout_ms = declare_parameter<int64_t>("timeout_ms", 500);
    cfg.sign_x = static_cast<float>(declare_parameter<double>("sign_x", -1.0));
    cfg.sign_y = static_cast<float>(declare_parameter<double>("sign_y", -1.0));
    cfg.sign_z = static_cast<float>(declare_parameter<double>("sign_z", -1.0));
    cfg.rt_rest_positive = declare_parameter<bool>("rt_rest_positive", true);

    logic_ = XboxControllerLogic(cfg);
    last_cmd_ = zeroRadarMsg();
    last_tick_ns_ = steadyNowNs();

    if (live_) {
        chassis_ = std::make_unique<SerialChassis>(port_, baudrate_);
        if (!chassis_->isOpen()) {
            RCLCPP_ERROR(
                get_logger(),
                "打开串口 %s (%u) 失败: %s（live 模式拒绝启动）",
                port_.c_str(), baudrate_, chassis_->lastError().c_str());
            ready_ = false;
            return;
        }
        RCLCPP_INFO(get_logger(), "串口已打开: %s @ %u", port_.c_str(), baudrate_);
    }

    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
        joy_topic_, rclcpp::QoS(10),
        [this](const sensor_msgs::msg::Joy::SharedPtr msg) {
            onJoyReceived(std::move(msg));
        });

    const auto period_us = std::chrono::microseconds(
        static_cast<int64_t>(std::llround(1'000'000.0 / rate_hz_)));
    timer_ = create_wall_timer(period_us, [this]() { onTimer(); });

    const auto& scfg = logic_.config();
    RCLCPP_INFO(
        get_logger(),
        "%s | topic=%s | %.0f Hz | max_stick=%.1f | deadzone=%.2f | ramp=%.0f/s | timeout=%lldms | 按 A 使能，按 B 急停",
        live_ ? "LIVE（真车发帧）" : "DRY-RUN（只打印不发串口）",
        joy_topic_.c_str(), rate_hz_, scfg.max_stick, scfg.deadzone,
        scfg.ramp_rate, static_cast<long long>(scfg.timeout_ms));
}

XboxNode::~XboxNode()
{
    shutdownStop();
}

int64_t XboxNode::steadyNowNs()
{
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
}

bool XboxNode::isEnabled() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return logic_.isEnabled();
}

radar_msg XboxNode::lastCommand() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return last_cmd_;
}

void XboxNode::onJoyReceived(const sensor_msgs::msg::Joy::SharedPtr msg)
{
    if (!msg) {
        return;
    }

    XboxEvent ev = XboxEvent::None;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ev = logic_.onJoy(msg->axes, msg->buttons, steadyNowNs());
        if (ev == XboxEvent::EmergencyStop || ev == XboxEvent::Disabled) {
            last_cmd_ = zeroRadarMsg();
        }
    }

    switch (ev) {
        case XboxEvent::Enabled:
            RCLCPP_INFO(get_logger(), "A 键 -> 使能 ON");
            break;
        case XboxEvent::Disabled:
            RCLCPP_INFO(get_logger(), "A 键 -> 使能 OFF（已停车）");
            dispatchCommand(zeroRadarMsg(), false, false);
            break;
        case XboxEvent::EmergencyStop:
            RCLCPP_WARN(get_logger(), "B 键 -> 急停并解除使能");
            dispatchCommand(zeroRadarMsg(), false, false);
            break;
        case XboxEvent::None:
        case XboxEvent::WatchdogTimeout:
            break;
    }
}

void XboxNode::onTimer()
{
    if (!ready_ || stopped_.load()) {
        return;
    }

    const int64_t now_ns = steadyNowNs();
    XboxOutput out;
    bool has_joy = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const float dt_s = (last_tick_ns_ > 0 && now_ns > last_tick_ns_)
                               ? static_cast<float>(now_ns - last_tick_ns_) * 1e-9f
                               : static_cast<float>(1.0 / rate_hz_);
        last_tick_ns_ = now_ns;
        out = logic_.step(now_ns, dt_s);
        last_cmd_ = out.msg;
        has_joy = logic_.hasJoy();
    }

    if (out.event == XboxEvent::WatchdogTimeout) {
        RCLCPP_WARN(
            get_logger(),
            "手柄失联 >%lld ms -> 自动停车并解除使能（重连后需重新按 A 使能）",
            static_cast<long long>(logic_.config().timeout_ms));
    }

    if (!has_joy) {
        ++wait_joy_ticks_;
        const std::uint64_t warn_every = static_cast<std::uint64_t>(std::max(1.0, rate_hz_ * 5.0));
        if (wait_joy_ticks_ == 1 || (wait_joy_ticks_ % warn_every) == 0) {
            RCLCPP_INFO(get_logger(), "等待 %s 手柄输入...（请确认手柄已连接且 joy_node 已启动）",
                        joy_topic_.c_str());
        }
    } else {
        wait_joy_ticks_ = 0;
    }

    dispatchCommand(out.msg, out.enabled, out.stale);
}

void XboxNode::dispatchCommand(const radar_msg& cmd, bool enabled, bool stale)
{
    const std::uint64_t seq = frame_count_.fetch_add(1) + 1;

    if (live_ && chassis_) {
        if (!chassis_->set_velocity(cmd)) {
            RCLCPP_ERROR(get_logger(), "串口发送失败: %s -> 解除使能",
                         chassis_->lastError().c_str());
            std::lock_guard<std::mutex> lock(mutex_);
            logic_.forceStop();
            last_cmd_ = zeroRadarMsg();
            return;
        }
    } else {
        // dry-run 模式下仍执行协议编码，保证帧打包路径与 live 一致
        const auto frame = chassis_protocol::encode(cmd);
        (void)frame;
    }

    const std::uint64_t print_every = enabled ? 10u : 40u;
    if ((seq % print_every) == 1) {
        RCLCPP_INFO(
            get_logger(),
            "[%s%s] x=%+7.2f y=%+7.2f z=%+7.2f%s",
            enabled ? "ON " : "off",
            stale ? " STALE" : "",
            cmd.x, cmd.y, cmd.z,
            live_ ? "" : " (dry-run)");
    }
}

void XboxNode::shutdownStop()
{
    if (stopped_.exchange(true)) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        logic_.forceStop();
        last_cmd_ = zeroRadarMsg();
    }

    if (live_ && chassis_ && chassis_->isOpen()) {
        const radar_msg zero = zeroRadarMsg();
        for (int i = 0; i < kShutdownStopFrames; ++i) {
            (void)chassis_->set_velocity(zero);
            std::this_thread::sleep_for(kShutdownStopGap);
        }
        chassis_->emergency_stop();
    }
}

}  // namespace xbox

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<xbox::XboxNode>();
    if (!node->isReady()) {
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::spin(node);
    node->shutdownStop();
    const std::uint64_t sent = node->frameCount();
    node.reset();
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    std::fprintf(stderr, "[xbox_node] 已安全停车退出，共处理 %llu 帧\n",
                 static_cast<unsigned long long>(sent));
    return 0;
}
