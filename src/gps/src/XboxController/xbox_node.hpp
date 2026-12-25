#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "Chassis/SerialChassis.hpp"
#include "XboxController/XboxLogic.hpp"

namespace xbox {

/**
 * @brief Xbox 手柄直控底盘 ROS 2 节点
 *
 * 订阅 /joy（sensor_msgs/msg/Joy），经 XboxControllerLogic 处理后以固定频率
 * 输出 30 字节底盘帧（radar_msg）。默认 live:=false（dry-run 只编码打印不碰串口），
 * 仅当显式传入 live:=true 时打开 SerialChassis。
 */
class XboxNode : public rclcpp::Node {
public:
    explicit XboxNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~XboxNode() override;

    /// live 模式下串口打开成功，或 dry-run 模式下始终返回 true
    bool isReady() const { return ready_; }

    /// 退出前补发零帧并急停（幂等，可在 Ctrl-C 退出路径与析构中安全重复调用）
    void shutdownStop();

    bool isEnabled() const;
    radar_msg lastCommand() const;
    std::uint64_t frameCount() const { return frame_count_.load(); }

private:
    void onJoyReceived(const sensor_msgs::msg::Joy::SharedPtr msg);
    void onTimer();
    void dispatchCommand(const radar_msg& cmd, bool enabled, bool stale);

    static int64_t steadyNowNs();

    bool live_ {false};
    bool ready_ {true};
    std::string joy_topic_ {"/joy"};
    std::string port_ {"/dev/ttyUSB0"};
    unsigned int baudrate_ {115200};
    double rate_hz_ {20.0};

    mutable std::mutex mutex_;
    XboxControllerLogic logic_;
    radar_msg last_cmd_ {};
    int64_t last_tick_ns_ {0};

    std::unique_ptr<SerialChassis> chassis_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::atomic<std::uint64_t> frame_count_ {0};
    std::atomic<bool> stopped_ {false};
    std::uint64_t wait_joy_ticks_ {0};
};

}  // namespace xbox
