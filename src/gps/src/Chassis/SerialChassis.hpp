#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <array>
#include <algorithm>
#include <cmath>

#include "SerialPort/usart.hpp"
#include "ChassisMsg.hpp"
#include "IChassis.hpp"



namespace chassis_protocol{
    inline constexpr std::size_t kRadarFrameLen = 30;
    inline constexpr std::uint8_t  kRadarFrameHead = 0xFF;
    inline constexpr std::uint8_t kRadarFrameTail = 0xfe;

    /**
     * @brief 摇杆量与速度的转换
     * 
     */

    inline constexpr float kStickFullScale   = 150.0f;
    // 实测标定（docs/calibration.md §3，2026-12-05，**4 秒稳态**尾部拟合）：
    //   stick  20 → 0.0916    24 → 0.1442    28.22 → 0.1764
    //          34 → 0.2440   40 → 0.3036 m/s
    //   最小二乘 v = 0.010473·s − 0.1143  →  **95.5 stick/(m/s)**，死区 10.9 stick
    // 为什么不用 2.5 s 的扫描：那段尾部还没到稳态，把爬坡摊进去，系统性偏低
    // 15~20%（28 stick 量出 0.151，4 s 量出 0.176）。控制律要配稳态。
    // 语义：**斜率**（不是满量程车速）。150 stick 实际约 1.46 m/s。
    // 历史：3.75f（40 stick/(m/s)）偏小 2.4 倍；1.224f 偏大 22%；1.488f 偏大 18%。
    inline constexpr float kWorldVelFullScale = 1.571f;

    // 死区：v = 0 处的摇杆量，稳态拟合零点 10.9 stick。
    // 注意它是**软死区**——12 stick 附近车会以 1~2 cm/s 蠕行，不是硬停。
    inline constexpr float kStickDeadzone = 10.9f;

    inline constexpr float kChassisYawOffsetDefault = 0.0f ;


    /**
     * @brief 速度 → 摇杆量，带死区补偿
     *
     * 底盘是仿射的（有死区 + 斜率），不是纯比例。只给比例会让低速指令
     * 落在死区里发不出去：0.15 m/s → 14.3 stick，正好卡在 10.9 的门槛上。
     * 补偿后 0.15 m/s → 25.2 stick，实际车速 (25.2−10.9)/95.5 = 0.15 m/s。
     *
     * 标定来源：docs/calibration.md §3（4 秒稳态尾部拟合）
     *   v = 0.010473·s − 0.1143  →  斜率 95.5 stick/(m/s)，零点 10.9 stick
     *
     * @note 超过 1.457 m/s 的指令会被钳在 ±150（底盘满量程）。
     */
    inline float world_vel_to_stick(float mps)
    {
        // 1 μm/s 以下视为零：防止坐标系旋转产生的浮点残差（如 cos(π/2) ≈ 6e-17）
        // 触发死区偏置，给底盘发出错误的 10.9 stick 指令。
        if (std::fabs(mps) < 1e-6f) {
            return 0.0f;
        }
        const float mag = std::fabs(mps) * (kStickFullScale / kWorldVelFullScale)
                          + kStickDeadzone;
        const float clamped = std::min(mag, kStickFullScale);
        return (mps > 0.0f) ? clamped : -clamped;
    }


    /**
     * @brief 摇杆量 → 速度，死区内返回 0
     *
     * 与 world_vel_to_stick() 严格互逆（未饱和区间内），
     * 日志/反馈里用它还原"下了多快"，不会把死区算成速度。
     */
    inline float stick_to_world_vel(float stick)
    {
        const float mag = std::fabs(stick);
        if (mag <= kStickDeadzone) {
            return 0.0f;
        }
        const float mps = (mag - kStickDeadzone) * (kWorldVelFullScale / kStickFullScale);
        return (stick > 0.0f) ? mps : -mps;
    }

    // 纠正fastlio的偏移量，将 world 速度旋转到底盘坐标系
    inline void world_to_chassis_xy(float vx, float vy, float delta, float& cx, float& cy)
    {
        const float c = std::cos(delta), s = std::sin(delta);
        cx =  vx * c + vy * s;
        cy = -vx * s + vy * c;
    }

    inline radar_msg make_world_velocity_msg(float vx, float vy, float wz, float delta)
    {
        float cx = 0.0f, cy = 0.0f;
        world_to_chassis_xy(vx, vy, delta, cx, cy);
        radar_msg m{};
        m.x = world_vel_to_stick(cx);
        m.y = world_vel_to_stick(cy);
        m.z = wz;
        return m;
    }

    inline uint16_t crc16(const uint8_t *data, std::size_t len)
    {
    uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
    }
    return crc;
    }
    



    using Frame = std::array< std::uint8_t ,kRadarFrameLen >;
    
    Frame encode(const radar_msg& radar_msg);

    std::uint8_t check_sum_of(const Frame& frame);

    /// 整帧验收：帧头、帧尾、累加和三项全过才算有效。
    /// 单测用它验证「任一字节被篡改都能发现」；上行帧解析实现后接收侧也用它。
    bool is_valid_frame(const Frame& frame);

}



class SerialChassis : public IChassis {

public:
    explicit SerialChassis(const std::string &port, unsigned int baudrate); //显式声明底盘

    bool set_velocity(const radar_msg& msg);

    bool set_velocity(float linear, float angular) override;  //

    void emergency_stop() override;

    Wheel_Speed get_wheel_speed() override;

    chassis_protocol::Frame lastFrame() { return last_frame_; }

    std::string lastError() {return serial_.lastError(); }

    bool isOpen() {return serial_.isOpen(); }


private:
    bool send(const radar_msg & msg);

    chassis_protocol::Frame last_frame_  {};
    SerialPort serial_;
    
};


