#pragma once

/**
 * @file XboxLogic.hpp
 * @brief Xbox 手柄输入 -> 底盘 30 字节帧（radar_msg）的纯逻辑层（零 ROS 依赖，L0 可单测）
 *
 * 映射依据：本机 Xbox Series X Controller 实测（AGENTS.md & 历史 xbox_drive.py）
 *   /joy axes    : 0=LX, 1=LY, 2=LT, 3=RX, 4=RY, 5=RT, 6=DPAD_X, 7=DPAD_Y
 *   /joy buttons : 0=A, 1=B, 2=X, 3=Y, 4=LB, 5=RB, 6=VIEW, 7=MENU, 8=L3, 9=R3, 10=GUIDE
 *   RT 扳机实测  : 静止值为 +1.0，按到底为 -1.0（rt_rest_positive=true）
 *
 * 安全设计：
 *   - 默认未使能，A 键上升沿切换使能，B 键上升沿强制急停并解除使能（B 优先于 A）
 *   - 超过 timeout_ms 未收到 /joy 强制回零并解除使能；重连后保持未使能，防突然蹿车
 *   - 死区外线性重映射，避免跨过死区时速度阶跃
 *   - 斜率限幅（stick/s）与 ±chassis_protocol::kStickFullScale（±150）唯一真值源硬限幅
 *   - NaN / Inf 与短数组越界防护
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "Chassis/SerialChassis.hpp"

namespace xbox {

inline constexpr std::size_t kAxisLX    = 0;
inline constexpr std::size_t kAxisLY    = 1;
inline constexpr std::size_t kAxisLT    = 2;
inline constexpr std::size_t kAxisRX    = 3;
inline constexpr std::size_t kAxisRY    = 4;
inline constexpr std::size_t kAxisRT    = 5;
inline constexpr std::size_t kAxisDpadX = 6;
inline constexpr std::size_t kAxisDpadY = 7;
inline constexpr std::size_t kAxisCount = 8;

inline constexpr std::size_t kBtnA     = 0;
inline constexpr std::size_t kBtnB     = 1;
inline constexpr std::size_t kBtnX     = 2;
inline constexpr std::size_t kBtnY     = 3;
inline constexpr std::size_t kBtnLB    = 4;
inline constexpr std::size_t kBtnRB    = 5;
inline constexpr std::size_t kBtnView  = 6;
inline constexpr std::size_t kBtnMenu  = 7;
inline constexpr std::size_t kBtnL3    = 8;
inline constexpr std::size_t kBtnR3    = 9;
inline constexpr std::size_t kBtnGuide = 10;
inline constexpr std::size_t kBtnCount = 11;

struct XboxConfig {
    /// 摇杆推到底时的基础摇杆量（满量程 ±150，唯一真值源在 chassis_protocol）
    float max_stick {60.0f};
    /// 摇杆死区 [0, 0.99)
    float deadzone {0.12f};
    /// 斜率上限（stick/s，<=0 表示不限幅）
    float ramp_rate {300.0f};
    /// RT 扳机提速增益：boost = 1.0 + boost_gain * rt（默认 0.8 => 最高 ×1.8）
    float boost_gain {0.8f};
    /// /joy 断流看门狗超时（ms）
    int64_t timeout_ms {500};
    /// 实机轴方向符号
    float sign_x {-1.0f};
    float sign_y {-1.0f};
    float sign_z {-1.0f};
    /// 本机实测 RT 静止值为 +1.0、按到底为 -1.0；若驱动相反可置 false
    bool rt_rest_positive {true};
};

enum class XboxEvent {
    None = 0,
    Enabled,
    Disabled,
    EmergencyStop,
    WatchdogTimeout,
};

inline const char* eventName(XboxEvent ev)
{
    switch (ev) {
        case XboxEvent::None:            return "NONE";
        case XboxEvent::Enabled:         return "ENABLED";
        case XboxEvent::Disabled:        return "DISABLED";
        case XboxEvent::EmergencyStop:   return "ESTOP";
        case XboxEvent::WatchdogTimeout: return "WATCHDOG_TIMEOUT";
    }
    return "UNKNOWN";
}

struct XboxOutput {
    radar_msg msg {};
    bool enabled {false};
    bool stale {true};
    XboxEvent event {XboxEvent::None};
};

inline radar_msg zeroRadarMsg()
{
    radar_msg m {};
    m.x = 0.0f;
    m.y = 0.0f;
    m.z = 0.0f;
    m.translation_distance = 0.0f;
    m.high_err = 0.0f;
    m.front_err = 0.0f;
    m.error_flag = 0;
    m.route_flag = 0;
    m.transmit_block_flag = 0;
    m.data_flag = 0;
    m.nuc_flag = 0;
    return m;
}

/// 死区内归零，死区外线性重映射到 [-1, 1]；非有限输入直接归零
inline float applyDeadzone(float v, float deadzone)
{
    if (!std::isfinite(v)) {
        return 0.0f;
    }
    const float clamped_v = std::clamp(v, -1.0f, 1.0f);
    const float dz = std::isfinite(deadzone) ? std::clamp(deadzone, 0.0f, 0.99f) : 0.0f;
    const float mag = std::fabs(clamped_v);
    if (mag <= dz) {
        return 0.0f;
    }
    const float sign = (clamped_v > 0.0f) ? 1.0f : -1.0f;
    return sign * ((mag - dz) / (1.0f - dz));
}

/// 扳机轴归一化到 [0, 1]（0=未按，1=按到底）；非有限输入按未按处理
inline float normalizeTrigger(float raw, bool rest_positive)
{
    if (!std::isfinite(raw)) {
        return 0.0f;
    }
    const float v = std::clamp(raw, -1.0f, 1.0f);
    const float norm = rest_positive ? ((1.0f - v) * 0.5f) : ((1.0f + v) * 0.5f);
    return std::clamp(norm, 0.0f, 1.0f);
}

/// 标量斜率限幅：单步变化量不超过 max_delta
inline float rampScalar(float cur, float target, float max_delta)
{
    if (!std::isfinite(target)) {
        return 0.0f;
    }
    if (!std::isfinite(cur)) {
        cur = 0.0f;
    }
    if (!std::isfinite(max_delta) || max_delta <= 0.0f) {
        return target;
    }
    const float diff = target - cur;
    if (diff > max_delta) {
        return cur + max_delta;
    }
    if (diff < -max_delta) {
        return cur - max_delta;
    }
    return target;
}

class XboxControllerLogic {
public:
    explicit XboxControllerLogic(const XboxConfig& cfg = XboxConfig{})
        : cfg_(sanitizeConfig(cfg))
    {
        resetAxesToRest();
    }

    const XboxConfig& config() const { return cfg_; }
    bool isEnabled() const { return enabled_; }
    bool hasJoy() const { return has_joy_; }
    int64_t lastRxNs() const { return last_rx_ns_; }

    /// 收到一帧 /joy 输入，更新轴/键快照并处理 A/B 上升沿
    XboxEvent onJoy(const std::vector<float>& axes,
                    const std::vector<int32_t>& buttons,
                    int64_t now_ns)
    {
        resetAxesToRest();
        const std::size_t n_ax = std::min(axes.size(), axes_.size());
        for (std::size_t i = 0; i < n_ax; ++i) {
            if (std::isfinite(axes[i])) {
                axes_[i] = axes[i];
            }
        }

        buttons_.fill(0);
        const std::size_t n_bt = std::min(buttons.size(), buttons_.size());
        for (std::size_t i = 0; i < n_bt; ++i) {
            buttons_[i] = buttons[i];
        }

        last_rx_ns_ = now_ns;
        has_joy_ = true;

        const bool btn_a = (buttons_[kBtnA] != 0);
        const bool btn_b = (buttons_[kBtnB] != 0);
        const bool a_rising = btn_a && !last_btn_a_;
        const bool b_rising = btn_b && !last_btn_b_;
        last_btn_a_ = btn_a;
        last_btn_b_ = btn_b;

        // B 键急停优先级高于 A 键
        if (b_rising) {
            enabled_ = false;
            resetRamp();
            return XboxEvent::EmergencyStop;
        }
        if (a_rising) {
            enabled_ = !enabled_;
            if (!enabled_) {
                resetRamp();
                return XboxEvent::Disabled;
            }
            return XboxEvent::Enabled;
        }
        return XboxEvent::None;
    }

    /// 定时步进：检查看门狗 -> 计算目标摇杆量 -> 斜率限幅 -> 输出 radar_msg
    XboxOutput step(int64_t now_ns, float dt_s)
    {
        XboxOutput out;
        out.msg = zeroRadarMsg();

        const int64_t timeout_ns = cfg_.timeout_ms * 1'000'000LL;
        const int64_t age_ns = (has_joy_ && now_ns >= last_rx_ns_)
                                   ? (now_ns - last_rx_ns_)
                                   : 0;
        const bool stale = !has_joy_ || (age_ns > timeout_ns);

        if (stale) {
            if (enabled_) {
                enabled_ = false;
                out.event = XboxEvent::WatchdogTimeout;
            }
            resetRamp();
            out.enabled = false;
            out.stale = true;
            return out;
        }

        if (!enabled_) {
            resetRamp();
            out.enabled = false;
            out.stale = false;
            return out;
        }

        const float lx = applyDeadzone(axes_[kAxisLX], cfg_.deadzone) * cfg_.sign_x;
        const float ly = applyDeadzone(axes_[kAxisLY], cfg_.deadzone) * cfg_.sign_y;
        const float rx = applyDeadzone(axes_[kAxisRX], cfg_.deadzone) * cfg_.sign_z;

        const float rt = normalizeTrigger(axes_[kAxisRT], cfg_.rt_rest_positive);
        const float boost = 1.0f + cfg_.boost_gain * rt;

        const float full = chassis_protocol::kStickFullScale;
        const float tx = std::clamp(lx * cfg_.max_stick * boost, -full, full);
        const float ty = std::clamp(ly * cfg_.max_stick * boost, -full, full);
        const float tz = std::clamp(rx * cfg_.max_stick * boost, -full, full);

        if (!std::isfinite(dt_s) || dt_s < 0.0f) {
            resetRamp();
            out.enabled = true;
            out.stale = false;
            return out;
        }

        if (cfg_.ramp_rate <= 0.0f) {
            cur_x_ = tx;
            cur_y_ = ty;
            cur_z_ = tz;
        } else if (dt_s > 0.0f) {
            const float max_delta = cfg_.ramp_rate * dt_s;
            cur_x_ = rampScalar(cur_x_, tx, max_delta);
            cur_y_ = rampScalar(cur_y_, ty, max_delta);
            cur_z_ = rampScalar(cur_z_, tz, max_delta);
        }

        out.msg.x = std::clamp(cur_x_, -full, full);
        out.msg.y = std::clamp(cur_y_, -full, full);
        out.msg.z = std::clamp(cur_z_, -full, full);
        out.enabled = true;
        out.stale = false;
        return out;
    }

    /// 外部强制停车（例如串口写入失败或节点退出）
    void forceStop()
    {
        enabled_ = false;
        resetRamp();
    }

    void resetRamp()
    {
        cur_x_ = 0.0f;
        cur_y_ = 0.0f;
        cur_z_ = 0.0f;
    }

private:
    static XboxConfig sanitizeConfig(XboxConfig c)
    {
        const float full = chassis_protocol::kStickFullScale;
        c.max_stick = std::isfinite(c.max_stick) ? std::clamp(c.max_stick, 0.0f, full) : 60.0f;
        c.deadzone = std::isfinite(c.deadzone) ? std::clamp(c.deadzone, 0.0f, 0.99f) : 0.12f;
        c.ramp_rate = std::isfinite(c.ramp_rate) ? std::max(0.0f, c.ramp_rate) : 300.0f;
        c.boost_gain = std::isfinite(c.boost_gain) ? std::max(0.0f, c.boost_gain) : 0.8f;
        c.timeout_ms = std::max<int64_t>(50, c.timeout_ms);
        c.sign_x = (std::isfinite(c.sign_x) && c.sign_x >= 0.0f) ? 1.0f : -1.0f;
        c.sign_y = (std::isfinite(c.sign_y) && c.sign_y >= 0.0f) ? 1.0f : -1.0f;
        c.sign_z = (std::isfinite(c.sign_z) && c.sign_z >= 0.0f) ? 1.0f : -1.0f;
        return c;
    }

    void resetAxesToRest()
    {
        axes_.fill(0.0f);
        const float trigger_rest = cfg_.rt_rest_positive ? 1.0f : -1.0f;
        axes_[kAxisLT] = trigger_rest;
        axes_[kAxisRT] = trigger_rest;
    }

    XboxConfig cfg_ {};
    std::array<float, kAxisCount> axes_ {};
    std::array<int32_t, kBtnCount> buttons_ {};
    bool has_joy_ {false};
    int64_t last_rx_ns_ {0};
    bool enabled_ {false};
    bool last_btn_a_ {false};
    bool last_btn_b_ {false};
    float cur_x_ {0.0f};
    float cur_y_ {0.0f};
    float cur_z_ {0.0f};
};

}  // namespace xbox
