#pragma once

/**
 * @file ActuatorMap.hpp
 * @brief 世界系速度 -> 底盘世界系 30 字节帧（radar_msg）的执行器映射层（header-only）
 *
 * 设计约束（见 closed_loop_plan.md §2）：
 *   C1 最低推力下限：行进中 stick 模长不低于 min_move_stick（默认 30），避免掉进 25~28
 *      启动死区反复触发 ~1.4 s 死时间。
 *   C3 单一 Δ 旋转：只做一次 world -> chassis_world 旋转（复用 chassis_protocol）。
 *   C5 矢量模长映射：默认把死区补偿加在速度矢量模长上、方向保持不变，避免逐轴加
 *      10.9 偏置在斜向运动时扭偏航向。
 *   单一真值源：满量程与死区常数全部引用 Chassis/SerialChassis.hpp 的 chassis_protocol，
 *      本文件绝不重复声明。
 */

#include <algorithm>
#include <cmath>
#include <string>

#include "Chassis/SerialChassis.hpp"

namespace nav {

/// 默认软上限（对标 chassis-jog.py STICK_SOFT_CAP=60，超限需显式 allow_full:=true）
inline constexpr float kStickSoftCap = 60.0f;

struct ActuatorConfig {
    /// Δ：底盘世界系 +x 相对 odom 世界系 +x 的夹角（rad，逆时针为正）
    float frame_delta_rad {0.0f};

    /// C1：行进中 stick 模长下限（防掉入启动阈值 ~28 引起停-走极限环）
    float min_move_stick {30.0f};

    /// 安全上限（测试期默认 60；不会超过协议满量程 kStickFullScale=150）
    float max_stick {kStickSoftCap};

    /// 起坡/落坡最大变化率（stick/s；35 stick / 0.3 s ≈ 117 stick/s）
    float ramp_rate_stick_per_s {120.0f};

    /// C5：true=矢量模长映射（保方向）；false=逐轴死区映射（仅作对照）
    bool vector_deadzone {true};

    /// 线速度模长小于该阈值时视为零指令（停车）
    float zero_vel_eps {1e-4f};
};

/// chassis-jog 风格的速度/摇杆量与安全上限解析结果（走 SerialChassis 唯一真值源）
struct SpeedCapResolution {
    bool ok {true};
    bool used_stick {false};
    bool warn_below_min_stick {false};
    float speed_mps {0.0f};
    float nominal_stick {0.0f};
    float effective_max_stick {kStickSoftCap};
    std::string error;
};

inline SpeedCapResolution resolveSpeedAndStickCap(float speed_mps_in,
                                                  float stick_opt,
                                                  float min_move_stick,
                                                  float max_stick_in,
                                                  bool allow_full)
{
    SpeedCapResolution out;

    if (!std::isfinite(min_move_stick) || min_move_stick < 0.0f ||
        min_move_stick > chassis_protocol::kStickFullScale) {
        out.ok = false;
        out.error = "min_stick 超出合法范围 [0, 150]";
        return out;
    }
    if (!std::isfinite(max_stick_in) || max_stick_in <= 0.0f ||
        max_stick_in > chassis_protocol::kStickFullScale) {
        out.ok = false;
        out.error = "max_stick 超出合法范围 (0, 150]";
        return out;
    }
    if (max_stick_in > kStickSoftCap + 1e-4f && !allow_full) {
        out.ok = false;
        out.error = "max_stick 超过安全软上限 60，放行需显式传 allow_full:=true";
        return out;
    }

    float max_stick_eff = max_stick_in;

    if (std::isfinite(stick_opt)) {
        out.used_stick = true;
        const float smag = std::fabs(stick_opt);
        if (smag <= chassis_protocol::kStickDeadzone) {
            out.ok = false;
            out.error = "stick 低于底盘死区 10.9，无法有效驱动";
            return out;
        }
        if (smag > chassis_protocol::kStickFullScale) {
            out.ok = false;
            out.error = "stick 超过协议满量程 150";
            return out;
        }
        if (smag > kStickSoftCap + 1e-4f && !allow_full) {
            out.ok = false;
            out.error = "stick 超过安全软上限 60，放行需显式传 allow_full:=true";
            return out;
        }
        if (allow_full && smag > max_stick_eff) {
            max_stick_eff = std::min(smag, chassis_protocol::kStickFullScale);
        }
        if (smag > max_stick_eff + 1e-4f) {
            out.ok = false;
            out.error = "stick 超过 max_stick 限幅";
            return out;
        }
        out.warn_below_min_stick = (smag < min_move_stick - 1e-4f);
        out.nominal_stick = smag;
        out.speed_mps = chassis_protocol::stick_to_world_vel(smag);
        out.effective_max_stick = max_stick_eff;
        return out;
    }

    if (!std::isfinite(speed_mps_in) || speed_mps_in <= 1e-4f) {
        out.ok = false;
        out.error = "speed_mps 必须为正有限数 (m/s)";
        return out;
    }
    const float est_stick = chassis_protocol::world_vel_to_stick(speed_mps_in);
    if (est_stick > kStickSoftCap + 1e-4f && !allow_full) {
        out.ok = false;
        out.error = "speed_mps 折算摇杆量超过安全软上限 60，放行需显式传 allow_full:=true";
        return out;
    }
    if (allow_full && est_stick > max_stick_eff) {
        max_stick_eff = std::min(est_stick, chassis_protocol::kStickFullScale);
    }
    out.warn_below_min_stick = (est_stick < min_move_stick - 1e-4f);
    out.speed_mps = speed_mps_in;
    out.nominal_stick = est_stick;
    out.effective_max_stick = max_stick_eff;
    return out;
}

struct ActuatorOutput {
    radar_msg msg {};
    float stick_mag {0.0f};
    float dir_chassis_rad {0.0f};
    bool clamped_min {false};
    bool clamped_max {false};
    bool rejected_nan {false};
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

/// 将 odom 世界系速度 (vx_w, vy_w) [m/s] 映射为底盘世界系摇杆帧
inline ActuatorOutput mapWorldVelocity(float vx_w, float vy_w, float wz_stick,
                                       const ActuatorConfig& cfg)
{
    ActuatorOutput out;
    out.msg = zeroRadarMsg();

    if (!std::isfinite(vx_w) || !std::isfinite(vy_w) ||
        !std::isfinite(wz_stick) || !std::isfinite(cfg.frame_delta_rad)) {
        out.rejected_nan = true;
        return out;
    }

    const float hard_max = std::clamp(cfg.max_stick, 0.0f, chassis_protocol::kStickFullScale);
    const float hard_min = std::clamp(cfg.min_move_stick, 0.0f, hard_max);

    out.msg.z = std::clamp(wz_stick, -hard_max, hard_max);

    const float v_mag = std::hypot(vx_w, vy_w);
    if (v_mag < cfg.zero_vel_eps) {
        return out;
    }

    // 1. 世界系 -> 底盘世界系（只旋转一次）
    float cx = 0.0f;
    float cy = 0.0f;
    chassis_protocol::world_to_chassis_xy(vx_w, vy_w, cfg.frame_delta_rad, cx, cy);

    if (cfg.vector_deadzone) {
        // 2a. 矢量模长映射：先按唯一真值源公式算标量 stick，再按底盘系单位向量分配
        float s = chassis_protocol::world_vel_to_stick(v_mag);
        if (s < hard_min) {
            s = hard_min;
            out.clamped_min = true;
        }
        if (s > hard_max) {
            s = hard_max;
            out.clamped_max = true;
        }
        const float c_mag = std::hypot(cx, cy);
        if (c_mag < 1e-9f) {
            return out;
        }
        out.msg.x = s * (cx / c_mag);
        out.msg.y = s * (cy / c_mag);
        out.stick_mag = s;
        out.dir_chassis_rad = std::atan2(out.msg.y, out.msg.x);
    } else {
        // 2b. 对照模式：逐轴加死区偏置（复现旧版 make_world_velocity_msg 行为）
        float sx = chassis_protocol::world_vel_to_stick(cx);
        float sy = chassis_protocol::world_vel_to_stick(cy);
        float s = std::hypot(sx, sy);
        if (s > hard_max && s > 1e-6f) {
            const float k = hard_max / s;
            sx *= k;
            sy *= k;
            s = hard_max;
            out.clamped_max = true;
        }
        out.msg.x = sx;
        out.msg.y = sy;
        out.stick_mag = s;
        out.dir_chassis_rad = (s > 1e-6f) ? std::atan2(sy, sx) : 0.0f;
    }

    return out;
}

/// 量化 C5：计算给定方向角与速度下，逐轴死区映射导致的方向扭曲绝对值（度）
inline float axisDeadzoneDistortionDeg(float angle_rad, float speed_mps)
{
    if (!std::isfinite(angle_rad) || !std::isfinite(speed_mps) || speed_mps <= 1e-4f) {
        return 0.0f;
    }
    ActuatorConfig cfg;
    cfg.frame_delta_rad = 0.0f;
    cfg.min_move_stick = 0.0f;
    cfg.max_stick = chassis_protocol::kStickFullScale;
    cfg.vector_deadzone = false;

    const float vx = speed_mps * std::cos(angle_rad);
    const float vy = speed_mps * std::sin(angle_rad);
    const ActuatorOutput out = mapWorldVelocity(vx, vy, 0.0f, cfg);

    constexpr float kPi = 3.14159265358979323846f;
    float diff = out.dir_chassis_rad - angle_rad;
    while (diff > kPi) {
        diff -= 2.0f * kPi;
    }
    while (diff <= -kPi) {
        diff += 2.0f * kPi;
    }
    return std::fabs(diff) * (180.0f / kPi);
}

/// 矢量斜坡限幅器：限制 stick 矢量的变化速率，平滑起坡/拐弯/落坡
class StickRamp {
public:
    void reset()
    {
        cur_x_ = 0.0f;
        cur_y_ = 0.0f;
        cur_z_ = 0.0f;
    }

    radar_msg step(const radar_msg& target, float dt_s, float max_rate_stick_per_s,
                   float min_turn_stick = 0.0f)
    {
        if (!std::isfinite(target.x) || !std::isfinite(target.y) ||
            !std::isfinite(target.z) || !std::isfinite(dt_s) || dt_s <= 0.0f) {
            reset();
            return zeroRadarMsg();
        }
        if (max_rate_stick_per_s <= 0.0f) {
            cur_x_ = target.x;
            cur_y_ = target.y;
            cur_z_ = target.z;
            return target;
        }

        const float prev_mag = std::hypot(cur_x_, cur_y_);
        const float tgt_mag = std::hypot(target.x, target.y);

        const float max_delta = max_rate_stick_per_s * dt_s;
        const float dx = target.x - cur_x_;
        const float dy = target.y - cur_y_;
        const float dist = std::hypot(dx, dy);
        if (dist <= max_delta || dist < 1e-6f) {
            cur_x_ = target.x;
            cur_y_ = target.y;
        } else {
            const float k = max_delta / dist;
            cur_x_ += dx * k;
            cur_y_ += dy * k;
        }

        // 行进中转向（起止都在推力下限之上）时防止直角插值把模长拉进启动死区
        if (min_turn_stick > 0.0f && prev_mag >= min_turn_stick - 1e-3f &&
            tgt_mag >= min_turn_stick - 1e-3f) {
            const float new_mag = std::hypot(cur_x_, cur_y_);
            if (new_mag > 1e-6f && new_mag < min_turn_stick) {
                const float k = min_turn_stick / new_mag;
                cur_x_ *= k;
                cur_y_ *= k;
            }
        }

        const float dz = target.z - cur_z_;
        cur_z_ += std::clamp(dz, -max_delta, max_delta);

        radar_msg out = target;
        out.x = cur_x_;
        out.y = cur_y_;
        out.z = cur_z_;
        return out;
    }

    float currentX() const { return cur_x_; }
    float currentY() const { return cur_y_; }

private:
    float cur_x_ {0.0f};
    float cur_y_ {0.0f};
    float cur_z_ {0.0f};
};

}  // namespace nav
