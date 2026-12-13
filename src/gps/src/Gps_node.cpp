#include "Chassis/SerialChassis.hpp"
#include "Nav/PurePursuit.hpp"
#include "Sensor/Sensor.hpp"
#include "Map/map.h"

#include <rclcpp/rclcpp.hpp>

#include <cerrno>
#include <chrono>
#include <thread>
#include <vector>
#include <memory>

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

SerialChassis serial_tst_chassis_1("/dev/ttyUSB0" , 115200);
PurePursuit pp;

bool path_test(const PurePursuit::State & current_state , std::vector<Location> path)
{
    Command cmd{};
    cmd = pp.compute(current_state,path,0.15);

    if(cmd.arrived){
        serial_tst_chassis_1.emergency_stop();
        return true;
    }

    if (cmd.lateral_err > 0.35f) { 
        const float scale = (cmd.lateral_err > 0.35f) ? 0.3f : 1.0f;
        cmd.msg.x *= scale;
        cmd.msg.y *= scale;
     } 

    serial_tst_chassis_1.set_velocity(cmd.msg);
    return false;  
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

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
            serial_tst_chassis_1.emergency_stop();
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        
        PurePursuit::State s;
        s.x     = static_cast<float>(snap->pose.x);
        s.y     = static_cast<float>(snap->pose.y);
        s.theta = static_cast<float>(sensor->currentYaw());

        if (path_test(s , tst_path_3_odom)) break;                          // 到达
        std::this_thread::sleep_for(std::chrono::milliseconds(50));   // 20 Hz
    }

    serial_tst_chassis_1.emergency_stop();
    rclcpp::shutdown();
    return 0;
}