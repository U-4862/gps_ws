// 在 Gazebo 里跑 Gps_node.cpp 的 tst_path_1。
//
// 说明：
//   - 路径、PurePursuit 参数（0.3, 1.0）、巡航速度（0.15）、到达容差（0.15）、
//     20 Hz 循环、30 s 超时，全部照抄 src/gps/src/Gps_node.cpp；
//   - 直接编译 gps 包里**未改动**的 PurePursuit.cpp / Sensor.cpp；
//   - 唯一的区别：Gps_node 把 radar_msg 写串口，这里换算成 m/s 发 /cmd_vel
//     （实车是全向底盘，planar_move 插件吃 vx/vy/wz，语义一致）。
//
// 用法：
//   ros2 run gps_sim pp_path_driver --ros-args -p odom_topic:=/odom_map

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>
#include <vector>

#include "Map/map.h"
#include "Nav/PurePursuit.hpp"
#include "Sensor/Sensor.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{

// 与 src/gps/src/Gps_node.cpp 里的 tst_path_1 完全一致
const std::vector<Location> tst_path_1{
    {0.0f, 0.1f},
    {0.1f, 0.1f},
    {0.3f, 0.1f},
    {2.0f, 1.0f}
};

constexpr float kCruiseVel = 0.15f;   // pp.compute(..., 0.15, ...)
constexpr float kArriveTol = 0.15f;
constexpr auto kTick = std::chrono::milliseconds(50);   // 20 Hz
constexpr auto kTimeout = std::chrono::seconds(30);

// 诊断用：把同一条折线按 step 米等距加密（0 = 保持原始 4 个点）。
// 原始路径 (0.3,0.1)->(2.0,1.0) 有 1.9m 没有中间点，纯追踪的“最近点”会卡在拐点上。
std::vector<Location> densify(const std::vector<Location>& in, float step)
{
    if (step <= 0.0f || in.size() < 2) {
        return in;
    }
    std::vector<Location> out{in.front()};
    for (std::size_t i = 0; i + 1 < in.size(); ++i) {
        const Location& a = in[i];
        const Location& b = in[i + 1];
        const float seg = std::hypot(b.x - a.x, b.y - a.y);
        const int n = std::max(1, static_cast<int>(std::ceil(seg / step)));
        for (int k = 1; k <= n; ++k) {
            const float t = static_cast<float>(k) / static_cast<float>(n);
            out.push_back({a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t});
        }
    }
    return out;
}

}  // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("pp_path_driver");
    const auto odom_topic =
        node->declare_parameter<std::string>("odom_topic", "/odom_map");
    const auto imu_topic =
        node->declare_parameter<std::string>("imu_topic", "/livox/imu");
    const double densify_step =
        node->declare_parameter<double>("densify", 0.0);

    auto sensor = std::make_shared<Sensor>(odom_topic, imu_topic);
    auto cmd_pub = node->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    const auto path = densify(tst_path_1, static_cast<float>(densify_step));
    if (path.size() != tst_path_1.size()) {
        RCLCPP_INFO(node->get_logger(), "路点加密 %.2fm: %zu -> %zu 点",
                    densify_step, tst_path_1.size(), path.size());
    }

    PurePursuit pp(0.3f, 1.0f);

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    exec.add_node(sensor);

    const auto deadline = std::chrono::steady_clock::now() + kTimeout;
    bool arrived = false;
    int last_log_ms = 0;

    while (rclcpp::ok()) {
        exec.spin_some(std::chrono::milliseconds(2));

        const auto snap = sensor->lastFrame();
        if (!snap) {
            std::this_thread::sleep_for(kTick);
            continue;
        }

        // 用本节点的时钟（可被 use_sim_time 接管）和消息时间戳比较，
        // 仿真里必须 ros2 run 时加 -p use_sim_time:=true。
        const auto now = std::chrono::steady_clock::now();
        const int64_t age_ms =
            (node->now().nanoseconds() - snap->pose_stamp_ns) / 1'000'000;

        geometry_msgs::msg::Twist twist;
        if (age_ms > 200 || now > deadline) {
            cmd_pub->publish(twist);           // 超时/丢数据：停车
            if (now > deadline) {
                RCLCPP_WARN(node->get_logger(), "30s 超时，停车");
                break;
            }
            std::this_thread::sleep_for(kTick);
            continue;
        }

        PurePursuit::State s;
        s.x = static_cast<float>(snap->pose.x);
        s.y = static_cast<float>(snap->pose.y);
        s.theta = static_cast<float>(sensor->currentYaw());

        const Command cmd = pp.compute(s, path, kCruiseVel, kArriveTol);

        if (cmd.arrived) {
            cmd_pub->publish(twist);
            RCLCPP_INFO(node->get_logger(),
                        "arrived: x=%.3f y=%.3f yaw=%.3f (target 2.0, 1.0)",
                        s.x, s.y, s.theta);
            arrived = true;
            break;
        }

        // 摇杆量 -> m/s（和实车同一套换算）
        twist.linear.x = chassis_protocol::stick_to_world_vel(cmd.msg.x);
        twist.linear.y = chassis_protocol::stick_to_world_vel(cmd.msg.y);
        twist.angular.z = chassis_protocol::stick_to_world_vel(cmd.msg.z);
        cmd_pub->publish(twist);

        if (now.time_since_epoch().count() / 1'000'000 - last_log_ms > 1000) {
            last_log_ms = static_cast<int>(now.time_since_epoch().count() / 1'000'000);
            RCLCPP_INFO(node->get_logger(),
                        "x=%.3f y=%.3f yaw=%.3f  vx=%.3f vy=%.3f  err=%.3f",
                        s.x, s.y, s.theta, twist.linear.x, twist.linear.y,
                        cmd.lateral_err);
        }

        std::this_thread::sleep_for(kTick);
    }

    if (!arrived) {
        RCLCPP_WARN(node->get_logger(), "结束但未到达终点");
    }

    rclcpp::shutdown();
    return arrived ? 0 : 1;
}
