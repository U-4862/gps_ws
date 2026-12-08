/**
 * @file TestChassis.cpp
 * @brief 30 字节雷达/对接协议的编码与串口发送
 */

#include "TestChassis.hpp"
#include "Chassis/SerialChassis.hpp"

namespace test_chassis {

// 编码已合并到 chassis_protocol::encode（唯一实现，SerialChassis.cpp 内）。
// 两个 Frame 类型底层同为 std::array<uint8_t,30>，直接赋值。
Frame encode(const radar_msg& msg)       { return chassis_protocol::encode(msg); }
std::uint8_t checksum_of(const Frame& f) { return chassis_protocol::check_sum_of(f); }

bool frame_valid(const Frame& f)
{
    return f[0] == kRadarFrameHead
        && f[kRadarFrameLen - 1] == kRadarFrameTail
        && checksum_of(f) == f[kRadarFrameLen - 2];
}

}  // namespace test_chassis


// ============================================================================
// TestChassis
// ============================================================================
TestChassis::TestChassis(const std::string& port,
                         speed_t baud_rate,
                         int vmin, int vtime_ds)
    : serial_(port, baud_rate, vmin, vtime_ds)
{
    // SerialPort 构造只记参数，不真正 open；这里补上，失败原因留在 last_error()
    serial_.openPort();
}


bool TestChassis::set_velocity(const radar_msg& msg)
{
    return send(msg);
}


bool TestChassis::set_velocity(float linear, float angular)
{
    // 通用接口：linear/angular 直接当协议里的 x / z（摇杆量）
    // 注意这里是"世界系速度"，需要机器人系时请自行做坐标变换后再调用
    radar_msg msg{};
    msg.x = linear;
    msg.z = angular;
    return send(msg);
}


void TestChassis::emergency_stop()
{
    radar_msg msg{};          // 全零：x=y=z=0，三个标志位都是 0
    (void)send(msg);          // 急停不在乎返回值，尽力发
}


Wheel_Speed TestChassis::get_wheel_speed()
{
    // 下行协议没有回传通道，这里只能返回零值。
    // 若将来电控加了上行帧（data_flag/nuc_flag 所在的协议），在这里补解析。
    return Wheel_Speed{0.0f, 0.0f, 0.0f};
}


bool TestChassis::send(const radar_msg& msg)
{
    const auto frame = test_chassis::encode(msg);
    last_frame_ = frame;

    if (!serial_.isOpen())
    {
        return false;
    }
    return serial_.writeExact(frame.data(), frame.size());
}
