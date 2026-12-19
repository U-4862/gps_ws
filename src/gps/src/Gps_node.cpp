#include "Chassis/SerialChassis.hpp"
#include "Nav/PurePursuit.hpp"
#include "Sensor/Sensor.hpp"
#include "Map/map.h"

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <thread>
#include <vector>
#include <memory>


#define TST_PATH_3  0
#define TST_PATH_4  1

inline const std::vector<Location> tst_path_1 {
    {0.0f ,0.0f},
    {0.0f ,0.2f},
        {0.0f ,0.4f},
            {0.0f ,0.6f},
                {0.0f ,0.7f},
                    {1.0f ,0.8f},
                        {1.5f ,0.8f}
};

inline const std::vector<Location> tst_path_2 {
    {1.5f ,0.8f},
    {0.0f ,0.2f},
        {0.0f ,0.4f},
            {0.0f ,0.6f},
                {0.0f ,0.7f},
                    {1.0f ,0.8f},
                        {1.5f ,0.8f}
};

inline const std::vector<Location> tst_path_3 {
    {10.65f ,0.35f},
    {10.65f ,1.00f},
        {10.65f ,1.45f},
            {10.20 ,1.45f},
                {9.65f ,1.45f},
                    {9.25f ,1.45f},
                        {9.25f ,1.90f}
};


inline const std::vector<Location> tst_path_3_odom {
    { 0.00f, 0.00f},
    { 0.00f, 0.65f},
    { 0.00f, 1.10f},
    {-0.45f, 1.10f},
    {-1.00f, 1.10f},
    {-1.40f, 1.10f},
    {-1.40f, 1.55f}
};

using chassis_protocol::Frame;
using chassis_protocol::kRadarFrameLen;

PurePursuit pp;



bool path_test(SerialChassis& chassis, const PurePursuit::State & current_state, std::vector<Location> path)
{
    Command cmd{};
    cmd = pp.compute(current_state,path,0.50);

    if(cmd.arrived){
        chassis.emergency_stop();
        return true;
    }

    if (cmd.lateral_err > 0.60f) {
        const float scale = (cmd.lateral_err > 0.60f) ? 0.5f : 1.0f;
        cmd.msg.x *= scale;
        cmd.msg.y *= scale;
     }

    chassis.set_velocity(cmd.msg);
    return false;  
}

// ── 开环时序状态机（tst_path_3，不读 odom）───────────────────────────────
// 按段写死：底盘世界系 x/y 摇杆量（±35）+ 30 Hz；每段 0.3s 斜坡 + 1.2s 保持
// + 0.3s 落坡 + 0.3s 零帧停车，参数口径与 scripts/chassis-jog.py 一致。
// 不用 Δ：直接写底盘世界系的 x/y（上电朝向为基准），只做方向硬编码。
bool test_path_3(SerialChassis& chassis)
{
    constexpr float STICK     = 35.0f;   // 与 chassis-jog --stick 35 一致
    constexpr float RAMP      = 0.3f;    // 斜坡 s
    constexpr float HOLD      = 1.2f;    // 保持 s
    constexpr float STOP_HOLD = 0.3f;    // 停车 s
    constexpr int   RATE      = 30;      // Hz
    const auto period = std::chrono::milliseconds(1000 / RATE);

    struct Seg { float x; float y; };       
    const Seg segs[] = {
        {  0.0f,  STICK },   // +y
        { -STICK,  0.0f  },  // -x
        {  0.0f,  STICK },   // +y
    };

    auto send = [&](float x, float y) {
        radar_msg m{};
        m.x = x;
        m.y = y;
        m.z = 0.0f;
        chassis.set_velocity(m);
    };

    auto hold = [&](float x, float y, float secs) {
        const auto end = std::chrono::steady_clock::now() +
                         std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                             std::chrono::duration<float>(secs));
        while (std::chrono::steady_clock::now() < end) {
            send(x, y);
            std::this_thread::sleep_for(period);
        }
    };

    const int steps = std::max(1, static_cast<int>(RAMP * RATE));

    for (const auto& seg : segs) {
        for (int i = 1; i <= steps; ++i) {          // 起坡
            const float k = static_cast<float>(i) / steps;
            hold(seg.x * k, seg.y * k, RAMP / steps);
        }
        hold(seg.x, seg.y, HOLD);                   // 保持
        for (int i = steps; i >= 1; --i) {          // 落坡
            const float k = static_cast<float>(i) / steps;
            hold(seg.x * k, seg.y * k, RAMP / steps);
        }
        hold(0.0f, 0.0f, STOP_HOLD);                // 段间停车
    }

    chassis.emergency_stop();
    return true;
}

// ── arctan 平滑转角开环（tst_path_4，不读 odom）───────────────────────────────
// 曲线拟合自 2026-12-13 tst3 仿真 odom（PurePursuit，0.15 m/s），以位置残差为准：
//   φ(s) = 90° + 90°·[F(s;s1,w1) − F(s;s2,w2)],  F(u;w) = 0.5 + atan(u/w)/π
//   s1=1.0077 w1=0.0347, s2=2.2737 w2=0.0414 [m]
// 开环：s = V·(t − START_DELAY)，V=0.28 m/s（stick 35 实测稳态），S_END=2.666 m
// 30 Hz、stick 35，拐角不停车，按 φ(s) 连续旋转底盘世界系 x/y 摇杆量。
bool test_path_4(SerialChassis& chassis)
{
    constexpr float STICK       = 35.0f;
    constexpr float V           = 0.28f;   // m/s @ stick 35（实测稳态）
    constexpr float RAMP        = 0.3f;    // 起坡/落坡 s
    constexpr float STOP_HOLD   = 0.3f;    // 收尾零帧 s
    constexpr float START_DELAY = 1.4f;    // 发满 35 到起步的延迟 s（待复核）
    constexpr int   RATE        = 30;      // Hz
    constexpr float S1 = 1.0077f, W1 = 0.0347f;
    constexpr float S2 = 2.2737f, W2 = 0.0414f;
    constexpr float S_END = 2.666f;
    const auto period = std::chrono::milliseconds(1000 / RATE);

    auto F = [](float u, float w) {
        return 0.5f + std::atan(u / w) / static_cast<float>(M_PI);
    };
    auto phiAt = [&](float s) {
        return static_cast<float>(M_PI_2) +
               static_cast<float>(M_PI_2) * (F(s - S1, W1) - F(s - S2, W2));
    };

    auto send = [&](float x, float y) {
        radar_msg m{};
        m.x = x;
        m.y = y;
        m.z = 0.0f;
        chassis.set_velocity(m);
    };

    auto hold = [&](float x, float y, float secs) {
        const auto end = std::chrono::steady_clock::now() +
                         std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                             std::chrono::duration<float>(secs));
        while (std::chrono::steady_clock::now() < end) {
            send(x, y);
            std::this_thread::sleep_for(period);
        }
    };

    const int steps = std::max(1, static_cast<int>(RAMP * RATE));

    // 起坡：方向固定在 φ(0)≈+y，摇杆量 0→STICK
    const float phi0 = phiAt(0.0f);
    for (int i = 1; i <= steps; ++i) {
        const float k = static_cast<float>(i) / steps;
        hold(STICK * k * std::cos(phi0), STICK * k * std::sin(phi0), RAMP / steps);
    }

    // 主段：s 按时间推进，方向随 φ(s) 连续旋转
    const auto t0 = std::chrono::steady_clock::now();
    for (;;) {
        const float elapsed = std::chrono::duration<float>(
            std::chrono::steady_clock::now() - t0).count();
        const float s = std::max(0.0f, elapsed - START_DELAY) * V;
        if (s >= S_END) break;
        const float phi = phiAt(s);
        send(STICK * std::cos(phi), STICK * std::sin(phi));
        std::this_thread::sleep_for(period);
    }

    // 落坡：方向固定在末端
    const float phiEnd = phiAt(S_END);
    for (int i = steps; i >= 1; --i) {
        const float k = static_cast<float>(i) / steps;
        hold(STICK * k * std::cos(phiEnd), STICK * k * std::sin(phiEnd), RAMP / steps);
    }
    hold(0.0f, 0.0f, STOP_HOLD);

    chassis.emergency_stop();
    return true;
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = rclcpp::Node::make_shared("gps_pp_test");
    node->declare_parameter<std::string>("port", "/dev/ttyUSB0");
    const std::string port = node->get_parameter("port").as_string();
    SerialChassis chassis(port, 115200);
    if (!chassis.isOpen()) {
        RCLCPP_ERROR(node->get_logger(), "打开串口 %s 失败: %s",
                     port.c_str(), chassis.lastError().c_str());
        rclcpp::shutdown();
        return 1;
    }

    if (TST_PATH_4 == 1) {
        test_path_4(chassis);
        rclcpp::shutdown();
        return 0;
    }

    if (TST_PATH_3 == 1) {
        test_path_3(chassis);
        rclcpp::shutdown();
        return 0;
    }

    auto sensor = std::make_shared<Sensor>("/Odometry", "/livox/imu");
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(sensor);

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);

    while (rclcpp::ok()) {
        if (std::chrono::steady_clock::now() > deadline) break;
        exec.spin_some(std::chrono::milliseconds(2));      // ★ 让回调跑

        const auto snap = sensor->lastFrame();
        if (!snap) { std::this_thread::sleep_for(std::chrono::milliseconds(50)); continue; }

        const int64_t age_ms = (sensor->now().nanoseconds() - snap->pose_stamp_ns) / 1'000'000;
        
        

        if (age_ms > 200) {                                 // 看门狗
            chassis.emergency_stop();
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        
        PurePursuit::State s;
        s.x     = static_cast<float>(snap->pose.x);
        s.y     = static_cast<float>(snap->pose.y);
        s.theta = static_cast<float>(sensor->currentYaw());

        if (path_test(chassis, s, tst_path_3_odom)) break;                          // 到达
        std::this_thread::sleep_for(std::chrono::milliseconds(50));   // 20 Hz
    }

    chassis.emergency_stop();
    rclcpp::shutdown();
    return 0;
}