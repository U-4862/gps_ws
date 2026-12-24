#pragma once

/**
 * @file Tracker.hpp
 * @brief 闭环路径跟踪控制律（header-only 纯函数，不碰串口、不碰 ROS）
 *
 * 提供两条共用同一接口的闭环控制律：
 *   1. FeedforwardFeedback（主推）：
 *      用 odom 投影弧长 s_meas 取代开环的 V*(t-1.4)，前馈方向取 φ_ref(s_meas)
 *      （折线切向或已验证的 arctan 解析 φ(s)），再叠一层全向 Stanley 横向修正：
 *          φ_cmd = φ_ref − clamp(atan2(k_lat * e_lat, v), ±max_corr)
 *   2. PurePursuit（对照）：
 *      弧长投影 + 向前插值前视点，全向速度矢量直接指向前视点。
 *
 * 严格遵守 C1（见 closed_loop_plan.md §2）：
 *   横向误差超限（|e_lat| > abort_lat_err）时直接置 abort_offtrack=true 输出零速，
 *   绝不把速度打折砍进启动死区。
 */

#include <algorithm>
#include <cmath>
#include <vector>

#include "Nav/PathLib.hpp"

namespace nav {

enum class ControlLaw {
    FeedforwardFeedback,
    PurePursuit
};

struct TrackerState {
    float x {0.0f};
    float y {0.0f};
    float theta {0.0f};
};

struct TrackerConfig {
    ControlLaw law {ControlLaw::FeedforwardFeedback};

    /// 稳态巡航线速度 (m/s)，默认 0.28（对应 stick 35 实测稳态）
    float cruise_speed {0.28f};

    /// 到达终点的位置与剩余弧长容差 (m)
    float arrive_tol {0.15f};

    /// C1：横向误差中止阈值 (m)，超过则直接中止停车，不做减速
    float abort_lat_err {0.35f};

    /// FF+FB 横向纠偏增益 (1/s)
    float k_lat {1.5f};

    /// FF+FB 横向修正角上限 (rad，默认 45°)
    float max_corr_rad {0.78539816f};

    /// FF+FB 末端直指终点的收口弧长阈值 (m)
    float terminal_blend_s {0.20f};

    /// C2：PurePursuit 前视距离参数 (m)，Ld = clamp(ld_k * v, ld_min, ld_max)
    float ld_min {0.45f};
    float ld_k {1.6f};
    float ld_max {0.90f};

    /// 单调弧长投影窗口，防止折线拐角或接近段发生弧长回跳
    bool use_monotonic_s {true};
    float s_back_window {0.15f};
    float s_fwd_window {0.80f};
};

struct TrackerOutput {
    float vx_w {0.0f};
    float vy_w {0.0f};
    float s {0.0f};
    float s_total {0.0f};
    float e_lat {0.0f};       // 有符号横向误差 (m)：在路径切向左侧为正，右侧为负
    float phi_ref {0.0f};     // 参考前馈方向角 (rad)
    float phi_cmd {0.0f};     // 闭环指令方向角 (rad)
    float dist_goal {0.0f};
    bool arrived {false};
    bool abort_offtrack {false};
};

inline TrackerOutput computeTracker(const TrackerState& state,
                                    const std::vector<Location>& path,
                                    const TrackerConfig& cfg,
                                    float last_s = -1.0f,
                                    const ArctanPathSpec* arctan_ref = nullptr)
{
    TrackerOutput out;

    if (!std::isfinite(state.x) || !std::isfinite(state.y) || !std::isfinite(state.theta) ||
        !std::isfinite(cfg.cruise_speed) || cfg.cruise_speed <= 0.0f || path.empty()) {
        out.abort_offtrack = true;
        return out;
    }

    // 1. 投影（可选单调局部窗，失锁时回退全局）
    PathProjection proj;
    if (cfg.use_monotonic_s && last_s >= 0.0f && std::isfinite(last_s)) {
        const float s_lo = std::max(0.0f, last_s - std::max(0.0f, cfg.s_back_window));
        const float s_hi = last_s + std::max(0.1f, cfg.s_fwd_window);
        proj = projectPolyline(state.x, state.y, path, s_lo, s_hi);
        if (!proj.valid || std::fabs(proj.e_lat) > 2.0f * cfg.abort_lat_err) {
            proj = projectPolyline(state.x, state.y, path);
        }
    } else {
        proj = projectPolyline(state.x, state.y, path);
    }

    if (!proj.valid) {
        out.abort_offtrack = true;
        return out;
    }

    out.s = proj.s;
    out.s_total = proj.s_total;
    out.e_lat = proj.e_lat;
    out.dist_goal = proj.dist_goal;
    out.phi_ref = (arctan_ref != nullptr) ? wrapAngle(arctan_ref->phiAt(proj.s)) : proj.phi_ref;

    // 2. 到达判定：同时满足距终点近 & 已走完路径（防止擦过终点提前停）
    const float s_rem = proj.s_total - proj.s;
    if (proj.dist_goal < cfg.arrive_tol && s_rem < cfg.arrive_tol) {
        out.arrived = true;
        out.phi_cmd = out.phi_ref;
        return out;
    }

    // 3. C1：横向偏离超限直接中止，绝不降速进死区
    if (std::fabs(proj.e_lat) > cfg.abort_lat_err) {
        out.abort_offtrack = true;
        out.phi_cmd = out.phi_ref;
        return out;
    }

    const float v = cfg.cruise_speed;
    float phi_cmd = out.phi_ref;

    if (cfg.law == ControlLaw::FeedforwardFeedback) {
        if (s_rem <= cfg.terminal_blend_s && proj.dist_goal > 1e-3f) {
            // 末端收口：剩余弧长很短时直接朝终点收敛，防止在 s=s_total 旁侧擦过
            const Location& goal = path.back();
            phi_cmd = std::atan2(goal.y - state.y, goal.x - state.x);
        } else {
            // 折线参考在直角拐点附近稍微向前看 0.12 m 取切向，让转向提前平滑介入；
            // 解析 arctan 参考本身 C∞ 光滑，直接用 phiAt(s)。
            float phi_ff = out.phi_ref;
            if (arctan_ref == nullptr && proj.s_total > 1e-3f) {
                const float s_ff = std::min(proj.s + 0.12f, proj.s_total);
                float tan_ahead = out.phi_ref;
                (void)samplePolyline(path, s_ff, &tan_ahead);
                phi_ff = tan_ahead;
            }
            const float corr = std::clamp(
                std::atan2(cfg.k_lat * proj.e_lat, v),
                -cfg.max_corr_rad, cfg.max_corr_rad);
            phi_cmd = wrapAngle(phi_ff - corr);
        }
    } else {
        // PurePursuit（弧长前视，全向速度矢量直指前视点）
        const float ld_max = std::max(cfg.ld_min, cfg.ld_max);
        const float ld = std::clamp(cfg.ld_k * v, cfg.ld_min, ld_max);
        const float s_target = std::min(proj.s + ld, proj.s_total);
        const Location target = samplePolyline(path, s_target);
        const float dx = target.x - state.x;
        const float dy = target.y - state.y;
        if (std::hypot(dx, dy) < 1e-3f) {
            out.arrived = true;
            return out;
        }
        phi_cmd = std::atan2(dy, dx);
    }

    out.phi_cmd = phi_cmd;
    out.vx_w = v * std::cos(phi_cmd);
    out.vy_w = v * std::sin(phi_cmd);
    return out;
}

}  // namespace nav
