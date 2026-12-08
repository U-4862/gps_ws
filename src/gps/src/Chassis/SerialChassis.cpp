#include "SerialChassis.hpp"
#include <cstring>

namespace chassis_protocol{

    namespace {
        

        namespace off {
            constexpr std::size_t kHead          = 0;    // 0xFF
            constexpr std::size_t kX             = 1;    // float 小端，摇杆量 ±150
            constexpr std::size_t kY             = 5;
            constexpr std::size_t kZ             = 9;
            constexpr std::size_t kTransDist     = 13;   // mm
            constexpr std::size_t kHighErr       = 17;   // mm
            constexpr std::size_t kFrontErr      = 21;   // mm
            constexpr std::size_t kRouteFlag     = 25;   // 注意：协议顺序与结构体不同
            constexpr std::size_t kTransmitBlock = 26;
            constexpr std::size_t kErrorFlag     = 27;
            constexpr std::size_t kChecksum      = 28;   // Σ[1..27] & 0xFF
            constexpr std::size_t kTail          = 29;   // 0xFE
          // namespace off
        }

        constexpr std::size_t kChecksumFirst = 1;
        constexpr std::size_t kChecksumLast  = 27;

        void put_le_f32(std::uint8_t* dst, float value)
        {
            std::uint32_t bits = 0;
            std::memcpy(&bits, &value, sizeof(bits));       // float -> 位模式
            dst[0] = static_cast<std::uint8_t>(bits & 0xFFu);
            dst[1] = static_cast<std::uint8_t>((bits >> 8) & 0xFFu);
            dst[2] = static_cast<std::uint8_t>((bits >> 16) & 0xFFu);
            dst[3] = static_cast<std::uint8_t>((bits >> 24) & 0xFFu);
        }


        Frame encode_impl(const radar_msg& msg)
        {
            Frame f{};

            f[off::kHead] = kRadarFrameHead;

            // ---- 6 个 float：偏移与协议完全一致，逐字段写，不用 memcpy(&msg) ----
            put_le_f32(&f[off::kX],         msg.x);
            put_le_f32(&f[off::kY],         msg.y);
            put_le_f32(&f[off::kZ],         msg.z);
            put_le_f32(&f[off::kTransDist], msg.translation_distance);
            put_le_f32(&f[off::kHighErr],   msg.high_err);
            put_le_f32(&f[off::kFrontErr],  msg.front_err);

            // ---- 3 个标志位：注意协议顺序与结构体顺序不同！ ----
            // 结构体: error_flag, route_flag, transmit_block_flag
            // 协议  : route_flag, transmit_block_flag, error_flag
            f[off::kRouteFlag]     = msg.route_flag;
            f[off::kTransmitBlock] = msg.transmit_block_flag;
            f[off::kErrorFlag]     = msg.error_flag;

            // ---- 校验和：第 [1]~[27] 字节逐个相加（不含帧头、不含自己） ----
            std::uint8_t sum = 0;
            for (std::size_t i = kChecksumFirst; i <= kChecksumLast; ++i)
            {
                sum = static_cast<std::uint8_t>(sum + f[i]);
            }
            f[off::kChecksum] = sum;

            f[off::kTail] = kRadarFrameTail;
            return f;
        }

        std::uint8_t checksum_of(const Frame& frame)
        {
            std::uint8_t sum = 0;
            for (std::size_t i = kChecksumFirst; i <= kChecksumLast; ++i)
            {
                sum = static_cast<std::uint8_t>(sum + frame[i]);
            }
            return sum;
        }


        bool frame_valid(const Frame& frame)
        {
            if (frame[off::kHead] != kRadarFrameHead) return false;
            if (frame[off::kTail] != kRadarFrameTail) return false;
            return frame[off::kChecksum] == checksum_of(frame);
        }

    }  // 匿名 namespace 结束

    // 桥接：头文件里声明的是外部链接的 chassis_protocol::encode / check_sum_of，
    // 而上面两份实现是匿名 namespace 里的（内部链接），不桥接会 undefined reference。
    Frame encode(const radar_msg& msg) { return encode_impl(msg); }
    std::uint8_t check_sum_of(const Frame& frame) { return checksum_of(frame); }

    // frame_valid() 已同步桥接出来：自测要用它验证「篡改后能被校验发现」，
    // 不暴露的话它就是个定义着没人用的函数（-Wunused-function）。
    // 上行帧解析实现后，接收侧也要用它做整帧验收。
    bool is_valid_frame(const Frame& frame) { return frame_valid(frame); }

    
    
    // namespace chassis_protocol
}

namespace {

/// Linux 的 speed_t 是「Bxxxx 位掩码常量」（B115200 = 4098），不是波特率数值。
/// 调用方按人类直觉传 115200 时 cfsetospeed 返回 -1 且被忽略，端口会静默停在
/// 默认速率上——下位机收到的全是乱码。这里统一规范化：裸数字换成常量，
/// 已经是 speed_t 的直接透传。
speed_t to_speed_t(unsigned int baud)
{
    switch (baud) {
        case 9600:   return B9600;
        case 19200:  return B19200;
        case 38400:  return B38400;
        case 57600:  return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 921600: return B921600;
        default:     return static_cast<speed_t>(baud);   // 已是 Bxxxx
    }
}

}  // namespace

SerialChassis::SerialChassis(const std::string& port,
                         unsigned int baudrate)
    : serial_(port, to_speed_t(baudrate))
{
    serial_.openPort();
}

bool SerialChassis::set_velocity(float linear, float angular)
{
    // 通用接口：linear/angular 直接当协议里的 x / z（摇杆量）
    // 注意这里是"世界系速度"，需要机器人系时请自行做坐标变换后再调用
    radar_msg msg{};
    msg.x = linear;
    msg.z = angular;
    return send(msg);
}

bool SerialChassis::set_velocity(const radar_msg& msg)
{
    return send(msg);
}

Wheel_Speed SerialChassis::get_wheel_speed()
{
    // 下行协议没有回传通道，这里只能返回零值。
    // 若将来电控加了上行帧（data_flag/nuc_flag 所在的协议），在这里补解析。
    return Wheel_Speed{0.0f, 0.0f, 0.0f};
}



void SerialChassis::emergency_stop()
{
    radar_msg msg{};          // 全零：x=y=z=0，三个标志位都是 0
    (void)send(msg);          // 急停不在乎返回值，尽力发
}


bool SerialChassis::send(const radar_msg& msg)
{
    // 用本文件内的 chassis_protocol::encode（与 Test/TestChassis.cpp 的实现逐行一致）。
    // 若将来改协议，两处必须同步——或干脆把编解码抽成公共头。
    const auto frame = chassis_protocol::encode(msg);
    last_frame_ = frame;

    if (!serial_.isOpen())
    {
        return false;
    }
    return serial_.writeExact(frame.data(), frame.size());  
}