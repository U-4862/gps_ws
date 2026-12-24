#pragma once

/**
 * @file Supervisor.hpp
 * @brief 闭环监督状态机（header-only，不碰串口、不碰 ROS）
 *
 * 状态转移：
 *   PRECHECK -> RAMP -> TRACK -> ARRIVE -> STOP
 *     任意状态遇超时 / 断流 / 偏离超限 / 链路断开 / 外部急停 -> ABORT -> STOP
 *
 * 控制律保持纯函数（Tracker.hpp），安全边界与收尾零帧停稳由本状态机统一负责。
 */

#include <cmath>
#include <cstdint>
#include <string>

#include "Nav/Tracker.hpp"

namespace nav {

enum class FsmState {
    PRECHECK,
    RAMP,
    TRACK,
    ARRIVE,
    ABORT,
    STOP
};

inline const char* fsmStateName(FsmState st)
{
    switch (st) {
        case FsmState::PRECHECK: return "PRECHECK";
        case FsmState::RAMP:     return "RAMP";
        case FsmState::TRACK:    return "TRACK";
        case FsmState::ARRIVE:   return "ARRIVE";
        case FsmState::ABORT:    return "ABORT";
        case FsmState::STOP:     return "STOP";
    }
    return "UNKNOWN";
}

struct SupervisorConfig {
    float precheck_timeout_s {5.0f};
    float ramp_duration_s {0.3f};
    float stop_hold_s {0.3f};
    float max_run_s {30.0f};
    int64_t max_odom_age_ms {300};
    float max_start_lat_err {0.35f};
};

struct SupervisorInput {
    double t_mono_s {0.0};
    bool has_odom {false};
    int64_t odom_age_ms {0};
    bool link_ok {true};
    bool external_stop {false};
    TrackerOutput track {};
};

struct SupervisorDecision {
    FsmState state {FsmState::PRECHECK};
    bool emit_motion {false};     // true=输出闭环速度，false=发零速停车帧
    bool finished {false};        // true=进入 STOP，主循环可退出
    float ramp_scale {0.0f};      // RAMP 阶段 [0..1] 系数，TRACK=1，其余=0
    std::string abort_reason;
};

class Supervisor {
public:
    explicit Supervisor(const SupervisorConfig& cfg = {}) : cfg_(cfg) {}

    void reset(double t_mono_s = 0.0)
    {
        state_ = FsmState::PRECHECK;
        t_start_ = t_mono_s;
        t_state_enter_ = t_mono_s;
        started_ = false;
        abort_reason_.clear();
    }

    FsmState state() const { return state_; }
    const std::string& abortReason() const { return abort_reason_; }

    SupervisorDecision step(const SupervisorInput& in)
    {
        if (!started_) {
            started_ = true;
            t_start_ = in.t_mono_s;
            t_state_enter_ = in.t_mono_s;
        }

        const double dt_state = in.t_mono_s - t_state_enter_;
        const double dt_total = in.t_mono_s - t_start_;

        auto enter = [&](FsmState next, const char* reason = nullptr) {
            state_ = next;
            t_state_enter_ = in.t_mono_s;
            if (reason != nullptr && abort_reason_.empty()) {
                abort_reason_ = reason;
            }
        };

        // 外部急停最高优先级
        if (in.external_stop && state_ != FsmState::STOP && state_ != FsmState::ABORT) {
            enter(FsmState::ABORT, "external_stop");
        }

        switch (state_) {
            case FsmState::PRECHECK:
                if (!in.link_ok) {
                    enter(FsmState::ABORT, "link_down");
                } else if (dt_state > cfg_.precheck_timeout_s) {
                    enter(FsmState::ABORT, "precheck_timeout");
                } else if (in.has_odom && in.odom_age_ms <= cfg_.max_odom_age_ms) {
                    if (in.track.abort_offtrack ||
                        std::fabs(in.track.e_lat) > cfg_.max_start_lat_err) {
                        enter(FsmState::ABORT, "start_offtrack");
                    } else if (in.track.arrived) {
                        enter(FsmState::ARRIVE);
                    } else {
                        enter(cfg_.ramp_duration_s > 1e-3f ? FsmState::RAMP : FsmState::TRACK);
                    }
                }
                break;

            case FsmState::RAMP:
            case FsmState::TRACK:
                if (!in.link_ok) {
                    enter(FsmState::ABORT, "link_down");
                } else if (!in.has_odom || in.odom_age_ms > cfg_.max_odom_age_ms) {
                    enter(FsmState::ABORT, "odom_watchdog");
                } else if (dt_total > cfg_.max_run_s) {
                    enter(FsmState::ABORT, "run_timeout");
                } else if (in.track.arrived) {
                    enter(FsmState::ARRIVE);
                } else if (in.track.abort_offtrack) {
                    enter(FsmState::ABORT, "offtrack");
                } else if (state_ == FsmState::RAMP && dt_state >= cfg_.ramp_duration_s) {
                    enter(FsmState::TRACK);
                }
                break;

            case FsmState::ARRIVE:
            case FsmState::ABORT:
                if (dt_state >= cfg_.stop_hold_s) {
                    enter(FsmState::STOP);
                }
                break;

            case FsmState::STOP:
                break;
        }

        SupervisorDecision d;
        d.state = state_;
        d.abort_reason = abort_reason_;
        if (state_ == FsmState::RAMP) {
            d.emit_motion = true;
            const double elapsed_ramp = in.t_mono_s - t_state_enter_;
            const float ratio = (cfg_.ramp_duration_s > 1e-3f)
                ? static_cast<float>(elapsed_ramp / cfg_.ramp_duration_s)
                : 1.0f;
            d.ramp_scale = std::clamp(ratio, 0.0f, 1.0f);
        } else if (state_ == FsmState::TRACK) {
            d.emit_motion = true;
            d.ramp_scale = 1.0f;
        } else {
            d.emit_motion = false;
            d.ramp_scale = 0.0f;
        }
        d.finished = (state_ == FsmState::STOP);
        return d;
    }

private:
    SupervisorConfig cfg_ {};
    FsmState state_ {FsmState::PRECHECK};
    double t_start_ {0.0};
    double t_state_enter_ {0.0};
    bool started_ {false};
    std::string abort_reason_;
};

}  // namespace nav
