#include "Chassis/SerialChassis.hpp"
#include "Map/map.h"
#include "Nav/ActuatorMap.hpp"
#include "Nav/PathLib.hpp"
#include "Nav/Supervisor.hpp"
#include "Nav/Tracker.hpp"
#include "Sensor/Sensor.hpp"

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

// ── 历史路径点列（保留原名与格式，供 scripts/test-gpsnode.sh 解析）──────────
inline const std::vector<Location> tst_path_1 {
    {0.0f, 0.0f},
    {0.0f, 0.2f},
    {0.0f, 0.4f},
    {0.0f, 0.6f},
    {0.0f, 0.7f},
    {1.0f, 0.8f},
    {1.5f, 0.8f}
};

inline const std::vector<Location> tst_path_2 {
    {1.5f, 0.8f},
    {0.0f, 0.2f},
    {0.0f, 0.4f},
    {0.0f, 0.6f},
    {0.0f, 0.7f},
    {1.0f, 0.8f},
    {1.5f, 0.8f}
};

inline const std::vector<Location> tst_path_3 {
    {10.65f, 0.35f},
    {10.65f, 1.00f},
    {10.65f, 1.45f},
    {10.20f, 1.45f},
    { 9.65f, 1.45f},
    { 9.25f, 1.45f},
    { 9.25f, 1.90f}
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

// 与 tst_path_* 同级导出；点列由 PathLib.hpp 单一真相源采样生成（-y -> +x -> -y）
inline const std::vector<Location> tst_path_arctan_rev =
    nav::presetPath("arctan_rev", 1.0f);

// ── 来自 origin/main (48c7d33) 的 TST_PATH_5 原版实现（mode:=tst5 入口）───────
namespace tst5_detail {

constexpr float kPathS1   = 1.0077f;
constexpr float kPathW1   = 0.0347f;
constexpr float kPathS2   = 2.2737f;
constexpr float kPathW2   = 0.0414f;
constexpr float kPathSEnd = 2.666f;

constexpr float kLoopStep       = 0.01f;   // 参考点采样步长 m
constexpr int   kLoopRateHz     = 20;
constexpr float kLoopVMax       = 0.45f;   // m/s
constexpr float kLoopKE         = 1.0f;    // 横向修正增益 1/s
constexpr float kLoopECorrMax   = 0.20f;   // 法向修速限幅 m/s
constexpr float kLoopKEnd       = 1.5f;    // 末端减速增益 1/s
constexpr float kLoopVMin       = 0.08f;   // 末端最低切向速度 m/s
constexpr float kLoopRampS      = 0.30f;   // 起步速度斜坡 s
constexpr float kLoopSStop      = 0.05f;   // 到达判据 m
constexpr float kLoopEAbort     = 0.25f;   // 横向偏差中止阈值 m
constexpr float kLoopSBack      = 0.10f;   // 弧长回退中止阈值 m
constexpr float kLoopWinBack    = 0.30f;   // 投影窗口：向前一帧之前 m
constexpr float kLoopWinAhead   = 0.50f;   // 投影窗口：向前一帧之后 m
constexpr auto  kLoopOdomStale  = std::chrono::milliseconds(200);
constexpr auto  kLoopStaleGive  = std::chrono::milliseconds(1000);
constexpr auto  kLoopTimeout    = std::chrono::milliseconds(20000);
constexpr auto  kLoopStartWait  = std::chrono::milliseconds(5000);
constexpr int   kLoopStopFrames = 6;       // 收尾零帧数（20 Hz × 0.3 s）

inline float fitF(float u, float w)
{
    return 0.5f + std::atan(u / w) / nav::kPi;
}

inline float pathPhi(float s)
{
    return nav::kHalfPi +
           nav::kHalfPi *
               (fitF(s - kPathS1, kPathW1) - fitF(s - kPathS2, kPathW2));
}

struct RefPoint {
    float s {0.0f};
    float x {0.0f};
    float y {0.0f};
    float phi {0.0f};
};

struct RefProjection {
    bool valid {false};
    float s {0.0f};
    float e {0.0f};
    float x {0.0f};
    float y {0.0f};
};

std::vector<RefPoint> buildRefPath(float x0, float y0)
{
    const int n = static_cast<int>(std::ceil(kPathSEnd / kLoopStep));
    std::vector<RefPoint> ref;
    ref.reserve(static_cast<std::size_t>(n) + 1);
    ref.push_back({0.0f, x0, y0, pathPhi(0.0f)});
    for (int i = 1; i <= n; ++i) {
        const float s = std::min(static_cast<float>(i) * kLoopStep, kPathSEnd);
        const RefPoint& prev = ref.back();
        const float phi = pathPhi(s);
        ref.push_back({s,
                       prev.x + 0.5f * (std::cos(prev.phi) + std::cos(phi)) * (s - prev.s),
                       prev.y + 0.5f * (std::sin(prev.phi) + std::sin(phi)) * (s - prev.s),
                       phi});
    }
    return ref;
}

RefProjection projectRef(const std::vector<RefPoint>& ref, float px, float py,
                         float s_lo, float s_hi)
{
    RefProjection out;
    float best = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i + 1 < ref.size(); ++i) {
        const float seg_lo = ref[i].s;
        const float seg_hi = ref[i + 1].s;
        if (seg_hi < s_lo || seg_lo > s_hi) continue;
        const float dx = ref[i + 1].x - ref[i].x;
        const float dy = ref[i + 1].y - ref[i].y;
        const float len = std::hypot(dx, dy);
        if (len < 1e-6f) continue;
        const float tx = dx / len, ty = dy / len;
        const float t_lo = std::max(0.0f, s_lo - seg_lo);
        const float t_hi = std::min(len, s_hi - seg_lo);
        if (t_lo > t_hi) continue;
        const float t = std::clamp((px - ref[i].x) * tx + (py - ref[i].y) * ty,
                                   t_lo, t_hi);
        const float qx = ref[i].x + tx * t;
        const float qy = ref[i].y + ty * t;
        const float d = std::hypot(px - qx, py - qy);
        if (d < best) {
            best = d;
            out.valid = true;
            out.s = seg_lo + t;
            out.e = tx * (py - qy) - ty * (px - qx);
            out.x = qx;
            out.y = qy;
        }
    }
    return out;
}

inline float yawFromQuat(const PoseData& p)
{
    return static_cast<float>(
        std::atan2(2.0 * (p.ori_w * p.ori_z + p.ori_x * p.ori_y),
                   1.0 - 2.0 * (p.ori_y * p.ori_y + p.ori_z * p.ori_z)));
}

bool runTestPath5(SerialChassis& chassis,
                  Sensor& sensor,
                  rclcpp::executors::SingleThreadedExecutor& exec,
                  const std::string& csv_path)
{
    const auto log = rclcpp::get_logger("gps_pp_test");
    const auto period = std::chrono::milliseconds(1000 / kLoopRateHz);

    float x0 = 0.0f, y0 = 0.0f;
    bool have_start = false;
    const auto wait_begin = std::chrono::steady_clock::now();
    while (rclcpp::ok()) {
        exec.spin_some(std::chrono::milliseconds(2));
        if (const auto snap = sensor.lastFrame(); snap && snap->pose_stamp_ns != 0) {
            x0 = static_cast<float>(snap->pose.x);
            y0 = static_cast<float>(snap->pose.y);
            have_start = true;
            break;
        }
        if (std::chrono::steady_clock::now() - wait_begin > kLoopStartWait) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (!have_start) {
        RCLCPP_ERROR(log, "test_path_5: %lld ms 内没收到 /Odometry，未发运动帧",
                     static_cast<long long>(kLoopStartWait.count()));
        return false;
    }

    const auto ref = buildRefPath(x0, y0);

    std::ofstream csv;
    if (!csv_path.empty()) {
        csv.open(csv_path);
        if (csv) {
            csv << "t_s,x,y,yaw,s_proj,e,vt,vx,vy,stick_x,stick_y,state\n";
        } else {
            RCLCPP_WARN(log, "test_path_5: 打不开控制量日志 %s", csv_path.c_str());
        }
    }

    auto write_row = [&](double t_s, float px, float py, float yaw,
                         float s_proj, float e, float vt,
                         float vx, float vy, const radar_msg& m, const char* state) {
        if (csv) {
            csv << t_s << ',' << px << ',' << py << ',' << yaw << ','
                << s_proj << ',' << e << ',' << vt << ','
                << vx << ',' << vy << ',' << m.x << ',' << m.y << ',' << state << '\n';
        }
    };

    auto zero_and_stop = [&]() {
        for (int i = 0; i < kLoopStopFrames; ++i) {
            chassis.set_velocity(radar_msg{});
            std::this_thread::sleep_for(period);
        }
        chassis.emergency_stop();
    };

    const auto t0 = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point stale_since{};
    bool stale_active = false;
    float s_prev = 0.0f;
    float last_px = 0.0f, last_py = 0.0f, last_yaw = 0.0f, last_e = 0.0f;
    bool ok = false;
    const char* final_state = "TIMEOUT";

    while (rclcpp::ok()) {
        exec.spin_some(std::chrono::milliseconds(2));
        const auto now = std::chrono::steady_clock::now();
        const double t_s = std::chrono::duration<double>(now - t0).count();

        const auto snap = sensor.lastFrame();
        const int64_t age_ms = snap
            ? (sensor.now().nanoseconds() - snap->pose_stamp_ns) / 1'000'000
            : std::numeric_limits<int64_t>::max();

        if (!snap || age_ms > kLoopOdomStale.count()) {
            chassis.emergency_stop();
            if (!stale_active) {
                stale_active = true;
                stale_since = now;
                RCLCPP_WARN(log, "test_path_5: /Odometry 中断（age=%lld ms），急停等待",
                            static_cast<long long>(age_ms));
            }
            if (now - stale_since > kLoopStaleGive) {
                final_state = "ODOM_STALE";
                RCLCPP_ERROR(log, "test_path_5: /Odometry 中断超过 %lld ms，中止",
                             static_cast<long long>(kLoopStaleGive.count()));
                break;
            }
            std::this_thread::sleep_for(period);
            continue;
        }
        stale_active = false;

        if (now - t0 > kLoopTimeout) {
            final_state = "TIMEOUT";
            RCLCPP_ERROR(log, "test_path_5: 超过 %lld ms 未到达，中止",
                         static_cast<long long>(kLoopTimeout.count()));
            break;
        }

        const float px = static_cast<float>(snap->pose.x);
        const float py = static_cast<float>(snap->pose.y);
        const float yaw = yawFromQuat(snap->pose);
        last_px = px;
        last_py = py;
        last_yaw = yaw;

        const auto proj = projectRef(ref, px, py, s_prev - kLoopWinBack, s_prev + kLoopWinAhead);
        if (!proj.valid) {
            final_state = "NO_PROJECTION";
            RCLCPP_ERROR(log, "test_path_5: 投影窗口内没有参考段，中止");
            break;
        }
        last_e = proj.e;
        if (std::fabs(proj.e) > kLoopEAbort) {
            final_state = "LATERAL_ABORT";
            RCLCPP_ERROR(log, "test_path_5: 横向偏差 %.3f m 超过 %.2f m，中止",
                         static_cast<double>(proj.e), static_cast<double>(kLoopEAbort));
            break;
        }
        if (proj.s < s_prev - kLoopSBack) {
            final_state = "S_BACK_ABORT";
            RCLCPP_ERROR(log, "test_path_5: 弧长回退 %.3f → %.3f m，中止",
                         static_cast<double>(s_prev), static_cast<double>(proj.s));
            break;
        }

        const float remaining = std::max(0.0f, kPathSEnd - proj.s);
        const float dist_end = std::hypot(px - ref.back().x, py - ref.back().y);
        if (remaining < kLoopSStop || dist_end < kLoopSStop) {
            final_state = "ARRIVED";
            ok = true;
            s_prev = proj.s;
            write_row(t_s, px, py, yaw, proj.s, proj.e, 0.0f, 0.0f, 0.0f,
                      radar_msg{}, "ARRIVED");
            break;
        }

        const float phi = pathPhi(proj.s);
        const float tx = std::cos(phi), ty = std::sin(phi);
        const float nx = -ty, ny = tx;
        const float vt = std::clamp(kLoopKEnd * remaining, kLoopVMin, kLoopVMax);
        const float corr = std::clamp(kLoopKE * proj.e, -kLoopECorrMax, kLoopECorrMax);
        const float ramp = std::min(1.0f, static_cast<float>(t_s / kLoopRampS));
        const float vx = (vt * tx - corr * nx) * ramp;
        const float vy = (vt * ty - corr * ny) * ramp;

        const auto msg = chassis_protocol::make_world_velocity_msg(vx, vy, 0.0f, 0.0f);
        chassis.set_velocity(msg);
        write_row(t_s, px, py, yaw, proj.s, proj.e, vt, vx, vy, msg, "RUN");

        s_prev = proj.s;
        std::this_thread::sleep_for(period);
    }

    if (!ok && csv) {
        write_row(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(),
                  last_px, last_py, last_yaw, s_prev, last_e, 0.0f, 0.0f, 0.0f,
                  radar_msg{}, final_state);
    }
    zero_and_stop();
    RCLCPP_INFO(log, "test_path_5: 结束 state=%s s_proj=%.3f m",
                final_state, static_cast<double>(s_prev));
    if (csv) csv.close();
    return ok;
}

}  // namespace tst5_detail

namespace {

constexpr float kDefaultCruiseSpeedMps = 0.28f;  // stick 35 实测稳态；供测试脚本抓取

struct CtrlLogRow {
    double t_mono {0.0};
    const char* mode {"closed"};
    const char* fsm_state {"PRECHECK"};
    int64_t odom_stamp {0};
    int64_t odom_age_ms {-1};
    float x {0.0f};
    float y {0.0f};
    float theta {0.0f};
    float s {0.0f};
    float e_lat {0.0f};
    float phi_ref {0.0f};
    float phi_cmd {0.0f};
    float vx_w {0.0f};
    float vy_w {0.0f};
    float delta {0.0f};
    float stick_x {0.0f};
    float stick_y {0.0f};
    float ol_stick_x {0.0f};
    float ol_stick_y {0.0f};
    int link_ok {1};
};

class CtrlCsvLogger {
public:
    bool open(const std::string& path)
    {
        if (path.empty()) return true;
        ofs_.open(path, std::ios::out | std::ios::trunc);
        if (!ofs_.is_open()) return false;
        ofs_ << "t_mono,mode,fsm_state,odom_stamp,odom_age_ms,"
                "x,y,theta,s,e_lat,phi_ref,phi_cmd,vx_w,vy_w,delta,"
                "stick_x,stick_y,ol_stick_x,ol_stick_y,link_ok\n";
        return true;
    }

    void write(const CtrlLogRow& r)
    {
        if (!ofs_.is_open()) return;
        char buf[512];
        const int n = std::snprintf(
            buf, sizeof(buf),
            "%.4f,%s,%s,%lld,%lld,"
            "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
            "%.3f,%.3f,%.3f,%.3f,%d\n",
            r.t_mono, r.mode, r.fsm_state,
            static_cast<long long>(r.odom_stamp),
            static_cast<long long>(r.odom_age_ms),
            r.x, r.y, r.theta, r.s, r.e_lat, r.phi_ref, r.phi_cmd,
            r.vx_w, r.vy_w, r.delta,
            r.stick_x, r.stick_y, r.ol_stick_x, r.ol_stick_y, r.link_ok);
        if (n > 0) {
            ofs_.write(buf, static_cast<std::streamsize>(
                                std::min<int>(n, static_cast<int>(sizeof(buf) - 1))));
            if (++count_ % 30 == 0) {
                ofs_.flush();  // 每秒刷一次，避免逐帧 flush 引入 I/O 抖动
            }
        }
    }

    void close()
    {
        if (ofs_.is_open()) {
            ofs_.flush();
            ofs_.close();
        }
    }

private:
    std::ofstream ofs_;
    int count_ {0};
};

/// 退出前集中补发零速停车帧（总耗时 ~80 ms，确保收尾不误触发看门狗判据）
void sendStopBurst(SerialChassis& chassis, int frames = 8)
{
    const radar_msg z = nav::zeroRadarMsg();
    for (int i = 0; i < frames; ++i) {
        chassis.set_velocity(z);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    chassis.emergency_stop();
}

/// ── 开环三段时序状态机（tst_path_3 基线，保留 + 增加 rclcpp::ok() 急停检查）──
bool runOpen3(SerialChassis& chassis, float rate_hz)
{
    constexpr float kStick = 35.0f;
    constexpr float kRamp = 0.3f;
    constexpr float kHold = 1.2f;
    constexpr float kStopHold = 0.3f;

    const int rate = std::max(10, static_cast<int>(std::lround(rate_hz)));
    const auto period = std::chrono::microseconds(1'000'000 / rate);

    struct Seg { float x; float y; };
    const Seg segs[] = {
        {   0.0f, kStick },   // +y
        {-kStick,   0.0f },   // -x
        {   0.0f, kStick },   // +y
    };

    auto hold = [&](float x, float y, float secs) -> bool {
        auto next_tick = std::chrono::steady_clock::now();
        const auto end = next_tick +
                         std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                             std::chrono::duration<float>(secs));
        radar_msg m = nav::zeroRadarMsg();
        m.x = x;
        m.y = y;
        while (std::chrono::steady_clock::now() < end) {
            if (!rclcpp::ok()) return false;
            chassis.set_velocity(m);
            next_tick += period;
            std::this_thread::sleep_until(next_tick);
        }
        return true;
    };

    const int steps = std::max(1, static_cast<int>(kRamp * static_cast<float>(rate)));
    for (const auto& seg : segs) {
        for (int i = 1; i <= steps; ++i) {
            const float k = static_cast<float>(i) / static_cast<float>(steps);
            if (!hold(seg.x * k, seg.y * k, kRamp / static_cast<float>(steps))) {
                sendStopBurst(chassis);
                return false;
            }
        }
        if (!hold(seg.x, seg.y, kHold)) {
            sendStopBurst(chassis);
            return false;
        }
        for (int i = steps; i >= 1; --i) {
            const float k = static_cast<float>(i) / static_cast<float>(steps);
            if (!hold(seg.x * k, seg.y * k, kRamp / static_cast<float>(steps))) {
                sendStopBurst(chassis);
                return false;
            }
        }
        if (!hold(0.0f, 0.0f, kStopHold)) {
            sendStopBurst(chassis);
            return false;
        }
    }

    sendStopBurst(chassis);
    return true;
}

/// 根据 arctan 开环进度计算当前时刻应发的底盘世界系摇杆量
struct Open4Sample {
    float stick_x {0.0f};
    float stick_y {0.0f};
    bool done {false};
    const char* phase {"RAMP"};
};

Open4Sample evalOpen4At(float elapsed_s, const nav::ArctanPathSpec& spec,
                        float stick, float v_mps, float start_delay_s,
                        float ramp_s, float stop_hold_s)
{
    Open4Sample out;
    const float t_main_s = start_delay_s + spec.totalLength() / std::max(0.05f, v_mps);
    const float t_ramp_end = ramp_s;
    const float t_cruise_end = t_ramp_end + t_main_s;
    const float t_fall_end = t_cruise_end + ramp_s;
    const float t_total = t_fall_end + stop_hold_s;

    if (elapsed_s < t_ramp_end) {
        const float k = std::clamp(elapsed_s / std::max(1e-3f, ramp_s), 0.0f, 1.0f);
        const float phi0 = spec.phiAt(0.0f);
        out.stick_x = stick * k * std::cos(phi0);
        out.stick_y = stick * k * std::sin(phi0);
        out.phase = "RAMP";
        return out;
    }
    if (elapsed_s < t_cruise_end) {
        const float t_cruise = elapsed_s - t_ramp_end;
        const float s = std::max(0.0f, t_cruise - start_delay_s) * v_mps;
        const float phi = spec.phiAt(std::min(s, spec.totalLength()));
        out.stick_x = stick * std::cos(phi);
        out.stick_y = stick * std::sin(phi);
        out.phase = "TRACK";
        return out;
    }
    if (elapsed_s < t_fall_end) {
        const float k = std::clamp((t_fall_end - elapsed_s) / std::max(1e-3f, ramp_s), 0.0f, 1.0f);
        const float phi_end = spec.phiAt(spec.totalLength());
        out.stick_x = stick * k * std::cos(phi_end);
        out.stick_y = stick * k * std::sin(phi_end);
        out.phase = "ARRIVE";
        return out;
    }
    if (elapsed_s < t_total) {
        out.phase = "ARRIVE";
        return out;
    }
    out.done = true;
    out.phase = "STOP";
    return out;
}

/// ── 开环 arctan 平滑转角（tst_path_4 已验证基线，速度与 world_vel_to_stick 同源）──
bool runOpen4(SerialChassis& chassis, const nav::ArctanPathSpec& spec,
              float rate_hz, float v_mps, CtrlCsvLogger& csv)
{
    constexpr float kRamp = 0.3f;
    constexpr float kStopHold = 0.25f;
    constexpr float kStartDelay = 1.4f;
    const float stick = chassis_protocol::world_vel_to_stick(std::max(0.05f, v_mps));

    const int rate = std::max(10, static_cast<int>(std::lround(rate_hz)));
    const auto period = std::chrono::microseconds(1'000'000 / rate);
    const auto t0 = std::chrono::steady_clock::now();
    auto next_tick = t0;

    while (rclcpp::ok()) {
        const auto now = std::chrono::steady_clock::now();
        const float elapsed = std::chrono::duration<float>(now - t0).count();
        const Open4Sample s = evalOpen4At(elapsed, spec, stick, v_mps,
                                          kStartDelay, kRamp, kStopHold);
        radar_msg m = nav::zeroRadarMsg();
        m.x = s.stick_x;
        m.y = s.stick_y;
        chassis.set_velocity(m);

        CtrlLogRow row;
        row.t_mono = static_cast<double>(elapsed);
        row.mode = "open4";
        row.fsm_state = s.phase;
        row.ol_stick_x = s.stick_x;
        row.ol_stick_y = s.stick_y;
        csv.write(row);

        if (s.done) break;
        next_tick += period;
        std::this_thread::sleep_until(next_tick);
    }

    sendStopBurst(chassis);
    return rclcpp::ok();
}

/// 解析环境变量或参数给的 frame_delta（rad）
float resolveFrameDeltaRad(double param_deg, const rclcpp::Logger& logger)
{
    if (std::isfinite(param_deg)) {
        return static_cast<float>(param_deg) * nav::kPi / 180.0f;
    }
    if (const char* deg = std::getenv("GPS_FRAME_DELTA_DEG")) {
        if (deg[0] != '\0') {
            return static_cast<float>(std::atof(deg)) * nav::kPi / 180.0f;
        }
    }
    if (const char* rad = std::getenv("GPS_FRAME_DELTA_RAD")) {
        if (rad[0] != '\0') {
            return static_cast<float>(std::atof(rad));
        }
    }
    RCLCPP_INFO(logger, "frame_delta 未显式指定，默认使用 0.0 rad");
    return 0.0f;
}

std::string formatFrameHex(const chassis_protocol::Frame& f)
{
    std::string out;
    out.reserve(f.size() * 3);
    char buf[4];
    for (std::size_t i = 0; i < f.size(); ++i) {
        std::snprintf(buf, sizeof(buf), "%02x", static_cast<unsigned>(f[i]));
        if (i > 0) out.push_back(' ');
        out.append(buf);
    }
    return out;
}

/// 兼容 ROS 2 CLI 把 `-p distance:=1` / `-p stick:=35` 解析成 INTEGER 的情况
double declareFlexDouble(const rclcpp::Node::SharedPtr& node,
                         const std::string& name, double def_val)
{
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.dynamic_typing = true;
    const auto val = node->declare_parameter(name, rclcpp::ParameterValue(def_val), desc);
    if (val.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        return static_cast<double>(val.get<int64_t>());
    }
    if (val.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        return val.get<double>();
    }
    return std::numeric_limits<double>::quiet_NaN();
}

/// 兼容 ROS 2 YAML 1.1 把未加引号的 `-p axis:=y` 解析成 BOOL(true) 的历史坑
std::string declareAxisParam(const rclcpp::Node::SharedPtr& node)
{
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.dynamic_typing = true;
    const auto val = node->declare_parameter("axis", rclcpp::ParameterValue(std::string("")), desc);
    if (val.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
        return val.get<std::string>();
    }
    if (val.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
        return val.get<bool>() ? "y" : "n";
    }
    return "invalid";
}

/// 节点解析后的完整运行配置（避免把参数解析与控制主循环耦合在 main() 里）
struct RunConfig {
    std::string port;
    std::string odom_topic;
    std::string imu_topic;
    std::string mode;
    std::string law_str;
    std::string effective_path;
    float path_scale {1.0f};
    float speed_mps {kDefaultCruiseSpeedMps};
    float nominal_stick {0.0f};
    float rate_hz {30.0f};
    int64_t odom_timeout_ms {300};
    bool allow_full {false};
    bool dry_run {false};
    bool use_relative_start {false};
    std::string log_csv;

    std::vector<Location> base_path;
    bool use_arctan_ref {false};
    nav::ArctanPathSpec arctan_spec {};

    nav::TrackerConfig tcfg {};
    nav::ActuatorConfig acfg {};
    nav::SupervisorConfig scfg {};
};

/// 声明并校验全部 ROS 参数，生成 RunConfig（失败返回 false）
bool loadRunConfig(const rclcpp::Node::SharedPtr& node, RunConfig& cfg)
{
    // ── 全部运行参数外置（不再用 #define 切换模式，无需重编译）──────────────
    node->declare_parameter<std::string>("port", "/dev/ttyUSB0");
    node->declare_parameter<std::string>("odom_topic", "/Odometry");
    node->declare_parameter<std::string>("imu_topic", "/livox/imu");
    node->declare_parameter<std::string>("mode", "closed");          // open3 | open4 | tst5 | shadow | closed
    node->declare_parameter<std::string>("law", "ff_fb");            // ff_fb | pp
    node->declare_parameter<std::string>("path", "tst3");            // tst3 | arctan | arctan_rev | straight_{px,nx,py,ny,y} | l_turn | p1 ...
    node->declare_parameter<std::string>("dir", "");                 // 四方向直线快捷: +x | -x | +y | -y | px | nx | py | ny
    const std::string axis_param = declareAxisParam(node);           // 对标 chassis-jog: x | y（兼容 YAML 1.1 未引号 y）
    const float distance_param = static_cast<float>(declareFlexDouble(node, "distance", 1.0));
    const float stick_param = static_cast<float>(
        declareFlexDouble(node, "stick", std::numeric_limits<double>::quiet_NaN()));
    const float path_scale = static_cast<float>(declareFlexDouble(node, "path_scale", 1.0));
    const float path_yaw_deg = static_cast<float>(declareFlexDouble(node, "path_yaw_deg", 0.0));
    const float speed_mps_param = static_cast<float>(
        declareFlexDouble(node, "speed_mps", static_cast<double>(kDefaultCruiseSpeedMps)));
    const float rate_hz = static_cast<float>(declareFlexDouble(node, "rate_hz", 30.0));
    const float ramp_s = static_cast<float>(declareFlexDouble(node, "ramp_s", 0.3));
    const float hold_after_stop = static_cast<float>(declareFlexDouble(node, "hold_after_stop", 0.25));
    const float timeout_s = static_cast<float>(declareFlexDouble(node, "timeout_s", 30.0));
    const float arrive_tol = static_cast<float>(declareFlexDouble(node, "arrive_tol", 0.15));
    const float abort_lat_err = static_cast<float>(declareFlexDouble(node, "abort_lat_err", 0.35));
    node->declare_parameter<int>("odom_timeout_ms", 300);
    const float k_lat = static_cast<float>(declareFlexDouble(node, "k_lat", 1.5));
    const float ld_min = static_cast<float>(declareFlexDouble(node, "ld_min", 0.45));
    const float ld_k = static_cast<float>(declareFlexDouble(node, "ld_k", 1.6));
    const float min_stick = static_cast<float>(declareFlexDouble(node, "min_stick", 30.0));
    const float max_stick_param = static_cast<float>(
        declareFlexDouble(node, "max_stick", static_cast<double>(nav::kStickSoftCap)));
    const float ramp_rate_param = static_cast<float>(declareFlexDouble(node, "ramp_rate", 120.0));
    node->declare_parameter<bool>("allow_full", false);              // 对标 chassis-jog --allow-full（放行 >60 软上限）
    node->declare_parameter<bool>("dry_run", false);                 // 对标 chassis-jog --dry-run（只打印不碰串口）
    node->declare_parameter<bool>("relative_start", false);          // 四方向直线未显式传参时默认 true
    node->declare_parameter<bool>("vector_deadzone", true);
    const double frame_delta_deg_param =
        declareFlexDouble(node, "frame_delta_deg", std::numeric_limits<double>::quiet_NaN());
    node->declare_parameter<bool>("allow_delta_from_yaw", false);
    node->declare_parameter<std::string>("log_csv", "");
    node->declare_parameter<std::string>("ctrl_log", "");            // 兼容 48c7d33 参数名

    const auto& param_overrides =
        node->get_node_parameters_interface()->get_parameter_overrides();
    const bool relative_start_overridden =
        param_overrides.find("relative_start") != param_overrides.end();
    const bool ramp_s_overridden =
        param_overrides.find("ramp_s") != param_overrides.end();
    const bool ramp_rate_overridden =
        param_overrides.find("ramp_rate") != param_overrides.end();

    cfg.port = node->get_parameter("port").as_string();
    cfg.odom_topic = node->get_parameter("odom_topic").as_string();
    cfg.imu_topic = node->get_parameter("imu_topic").as_string();
    cfg.mode = node->get_parameter("mode").as_string();
    cfg.law_str = node->get_parameter("law").as_string();
    const std::string path_name = node->get_parameter("path").as_string();
    const std::string dir_param = node->get_parameter("dir").as_string();
    cfg.odom_timeout_ms = node->get_parameter("odom_timeout_ms").as_int();
    cfg.allow_full = node->get_parameter("allow_full").as_bool();
    cfg.dry_run = node->get_parameter("dry_run").as_bool();
    const bool relative_start_param = node->get_parameter("relative_start").as_bool();
    const bool vector_deadzone = node->get_parameter("vector_deadzone").as_bool();
    const bool allow_delta_from_yaw = node->get_parameter("allow_delta_from_yaw").as_bool();
    const std::string log_csv_raw = node->get_parameter("log_csv").as_string();
    const std::string ctrl_log_raw = node->get_parameter("ctrl_log").as_string();
    cfg.log_csv = !log_csv_raw.empty() ? log_csv_raw : ctrl_log_raw;
    cfg.path_scale = path_scale;
    cfg.rate_hz = rate_hz;

    // ── 启动断言 C4：禁止 GPS_FRAME_DELTA_FROM_YAW=1（底盘自己做 world->robot 旋转）──
    if (const char* from_yaw = std::getenv("GPS_FRAME_DELTA_FROM_YAW")) {
        if (std::atoi(from_yaw) != 0 && !allow_delta_from_yaw) {
            RCLCPP_ERROR(
                node->get_logger(),
                "启动断言失败(C4): 检测到 GPS_FRAME_DELTA_FROM_YAW=%s。"
                "底盘固件内部已用陀螺仪做 world->robot 旋转，开启该开关会导致旋转扣两次。"
                "请取消该环境变量或设为 0（对照实验请显式传 -p allow_delta_from_yaw:=true）。",
                from_yaw);
            return false;
        }
    }

    if (cfg.mode != "open3" && cfg.mode != "open4" && cfg.mode != "tst5" &&
        cfg.mode != "shadow" && cfg.mode != "closed") {
        RCLCPP_ERROR(node->get_logger(),
                     "未知 mode='%s'，可选: open3 | open4 | tst5 | shadow | closed",
                     cfg.mode.c_str());
        return false;
    }

    // ── 提前校验四方向路径与速度/摇杆量（dry_run 不开串口即可完成全部校验）──
    const nav::CardinalRequestResult card_req = nav::resolveCardinalRequest(
        dir_param, axis_param, distance_param, stick_param, speed_mps_param);
    if (!card_req.ok) {
        RCLCPP_ERROR(node->get_logger(), "四方向参数非法: %s", card_req.error.c_str());
        return false;
    }

    const float speed_mps_for_cap =
        (card_req.active && !axis_param.empty() && !std::isfinite(stick_param))
            ? std::fabs(speed_mps_param)
            : speed_mps_param;
    const nav::SpeedCapResolution speed_res = nav::resolveSpeedAndStickCap(
        speed_mps_for_cap, stick_param, min_stick, max_stick_param, cfg.allow_full);
    if (!speed_res.ok) {
        RCLCPP_ERROR(node->get_logger(), "速度/推力参数非法: %s", speed_res.error.c_str());
        return false;
    }
    if (speed_res.warn_below_min_stick) {
        RCLCPP_WARN(
            node->get_logger(),
            "目标折算摇杆量 %.1f 低于闭环 C1 下限 min_stick=%.1f；行进中将被保底到 %.1f（防掉入 1.4s 启动死区）",
            speed_res.nominal_stick, min_stick, min_stick);
    }

    cfg.speed_mps = speed_res.speed_mps;
    cfg.nominal_stick = speed_res.nominal_stick;
    const float ramp_rate = (ramp_s_overridden && !ramp_rate_overridden && ramp_s > 1e-3f)
                                ? std::max(20.0f, speed_res.nominal_stick / ramp_s)
                                : ramp_rate_param;

    cfg.effective_path =
        ((cfg.mode == "shadow" || cfg.mode == "open4") && !card_req.active && path_name == "tst3")
            ? "arctan"
            : path_name;

    if (card_req.active) {
        const float eff_dist = card_req.distance_m * path_scale;
        cfg.base_path = nav::straightPath(card_req.dir, eff_dist, 0.25f);
        cfg.effective_path = std::string("straight_") + nav::cardinalDirName(card_req.dir);
        cfg.use_arctan_ref = false;
        cfg.arctan_spec = nav::resolvePathPreset("arctan", path_scale, path_yaw_deg).arctan_spec;
    } else {
        const nav::ResolvedPath resolved =
            nav::resolvePathPreset(cfg.effective_path, path_scale, path_yaw_deg);
        cfg.base_path = resolved.points;
        cfg.use_arctan_ref = resolved.use_arctan_spec;
        cfg.arctan_spec = resolved.use_arctan_spec
                              ? resolved.arctan_spec
                              : nav::resolvePathPreset("arctan", path_scale, path_yaw_deg).arctan_spec;
    }

    if ((cfg.mode == "closed" || cfg.mode == "shadow") && cfg.base_path.size() < 2) {
        RCLCPP_ERROR(node->get_logger(), "未知或退化路径 path='%s'", cfg.effective_path.c_str());
        return false;
    }

    const bool is_cardinal_run = card_req.active || nav::isCardinalStraightPath(cfg.effective_path);
    cfg.use_relative_start = relative_start_overridden ? relative_start_param : is_cardinal_run;

    cfg.tcfg.law = (cfg.law_str == "pp") ? nav::ControlLaw::PurePursuit
                                         : nav::ControlLaw::FeedforwardFeedback;
    cfg.tcfg.cruise_speed = cfg.speed_mps;
    cfg.tcfg.arrive_tol = arrive_tol;
    cfg.tcfg.abort_lat_err = abort_lat_err;
    cfg.tcfg.k_lat = k_lat;
    cfg.tcfg.ld_min = ld_min;
    cfg.tcfg.ld_k = ld_k;

    cfg.acfg.frame_delta_rad = resolveFrameDeltaRad(frame_delta_deg_param, node->get_logger());
    cfg.acfg.min_move_stick = min_stick;
    cfg.acfg.max_stick = speed_res.effective_max_stick;
    cfg.acfg.ramp_rate_stick_per_s = ramp_rate;
    cfg.acfg.vector_deadzone = vector_deadzone;

    cfg.scfg.precheck_timeout_s = 5.0f;
    cfg.scfg.ramp_duration_s = std::max(0.0f, ramp_s);
    cfg.scfg.stop_hold_s = std::max(0.0f, hold_after_stop);
    cfg.scfg.max_run_s = timeout_s;
    cfg.scfg.max_odom_age_ms = cfg.odom_timeout_ms;
    cfg.scfg.max_start_lat_err = abort_lat_err;
    return true;
}

/// 干跑自检输出：不碰串口，只打印路径几何与首帧/停车帧 hex
void printDryRun(const RunConfig& cfg)
{
    std::printf("[dry-run] mode=%s law=%s path=%s relative_start=%s\n",
                cfg.mode.c_str(), cfg.law_str.c_str(), cfg.effective_path.c_str(),
                cfg.use_relative_start ? "true(首帧odom平移)" : "false(绝对原点)");
    std::printf("[dry-run] speed=%.3f m/s (nominal_stick=%.1f, min_stick=%.1f, max_stick=%.1f, allow_full=%d)\n",
                cfg.speed_mps, cfg.nominal_stick, cfg.acfg.min_move_stick, cfg.acfg.max_stick,
                cfg.allow_full ? 1 : 0);
    std::printf("[dry-run] delta=%.2f deg  ramp=%.2fs (rate=%.1f/s)  hold_after_stop=%.2fs  rate=%.0fHz  timeout=%.1fs\n",
                cfg.acfg.frame_delta_rad * 180.0f / nav::kPi,
                cfg.scfg.ramp_duration_s, cfg.acfg.ramp_rate_stick_per_s,
                cfg.scfg.stop_hold_s, cfg.rate_hz, cfg.scfg.max_run_s);
    if (cfg.base_path.size() >= 2) {
        const float dx = cfg.base_path[1].x - cfg.base_path[0].x;
        const float dy = cfg.base_path[1].y - cfg.base_path[0].y;
        const float phi0 = std::atan2(dy, dx);
        const auto init_act = nav::mapWorldVelocity(
            cfg.speed_mps * std::cos(phi0), cfg.speed_mps * std::sin(phi0), 0.0f, cfg.acfg);
        const auto motion_frame = chassis_protocol::encode(init_act.msg);
        const auto stop_frame = chassis_protocol::encode(nav::zeroRadarMsg());
        std::printf("[dry-run] path: (%0.3f,%0.3f) -> (%0.3f,%0.3f)  len=%.3fm  pts=%zu  phi0=%.1fdeg\n",
                    cfg.base_path.front().x, cfg.base_path.front().y,
                    cfg.base_path.back().x, cfg.base_path.back().y,
                    nav::polylineLength(cfg.base_path), cfg.base_path.size(),
                    phi0 * 180.0f / nav::kPi);
        std::printf("[dry-run] 初始运动帧 (stick x=%.2f y=%.2f |mag|=%.2f): %s\n",
                    init_act.msg.x, init_act.msg.y, init_act.stick_mag,
                    formatFrameHex(motion_frame).c_str());
        std::printf("[dry-run] 停车帧: %s\n", formatFrameHex(stop_frame).c_str());
    }
}

/// ── 闭环 / 影子控制主循环（与 runOpen3 / runOpen4 / runTestPath5 并列）──
int runClosedOrShadow(const rclcpp::Node::SharedPtr& node, SerialChassis& chassis,
                      const RunConfig& cfg, CtrlCsvLogger& csv)
{
    std::vector<Location> path = cfg.base_path;
    bool path_anchored = !cfg.use_relative_start;

    auto sensor = std::make_shared<Sensor>(cfg.odom_topic, cfg.imu_topic);
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(sensor);

    // 启动断言：防双 FAST_LIO 污染 /Odometry
    exec.spin_some(std::chrono::milliseconds(50));
    const std::size_t odom_pubs = sensor->count_publishers(cfg.odom_topic);
    if (odom_pubs >= 2) {
        RCLCPP_ERROR(node->get_logger(),
                     "启动断言失败: %s 有 %zu 个发布者（疑似双 FAST_LIO），拒绝起跑。",
                     cfg.odom_topic.c_str(), odom_pubs);
        sendStopBurst(chassis);
        return 2;
    }

    RCLCPP_INFO(
        node->get_logger(),
        "启动 mode=%s law=%s path=%s(scale=%.2f,len=%.2fm,rel=%d) v=%.2fm/s "
        "delta=%.2fdeg min_stick=%.1f max_stick=%.1f vec_dz=%d rate=%.0fHz",
        cfg.mode.c_str(), cfg.law_str.c_str(), cfg.effective_path.c_str(), cfg.path_scale,
        nav::polylineLength(path), cfg.use_relative_start ? 1 : 0, cfg.speed_mps,
        cfg.acfg.frame_delta_rad * 180.0f / nav::kPi,
        cfg.acfg.min_move_stick, cfg.acfg.max_stick,
        cfg.acfg.vector_deadzone ? 1 : 0, cfg.rate_hz);

    nav::Supervisor supervisor(cfg.scfg);
    nav::StickRamp ramp;
    float last_s = -1.0f;

    const int rate = std::max(10, static_cast<int>(std::lround(cfg.rate_hz)));
    const auto period = std::chrono::microseconds(1'000'000 / rate);
    const auto t0 = std::chrono::steady_clock::now();
    auto next_tick = t0;
    auto prev_tick = t0;

    int exit_code = 0;

    while (rclcpp::ok()) {
        const auto now = std::chrono::steady_clock::now();
        const double t_mono = std::chrono::duration<double>(now - t0).count();
        const float dt = std::clamp(
            std::chrono::duration<float>(now - prev_tick).count(),
            0.001f, 0.2f);
        prev_tick = now;

        exec.spin_some(std::chrono::milliseconds(2));

        const auto snap = sensor->lastFrame();
        const bool has_odom = snap.has_value() && snap->pose_stamp_ns != 0;
        int64_t odom_age_ms = -1;
        nav::TrackerState st;
        if (has_odom) {
            odom_age_ms = (sensor->now().nanoseconds() - snap->pose_stamp_ns) / 1'000'000;
            st.x = static_cast<float>(snap->pose.x);
            st.y = static_cast<float>(snap->pose.y);
            st.theta = static_cast<float>(sensor->currentYaw());
            if (!path_anchored && odom_age_ms <= cfg.odom_timeout_ms) {
                path = nav::translatePath(cfg.base_path, st.x, st.y);
                path_anchored = true;
                RCLCPP_INFO(
                    node->get_logger(),
                    "相对起点锚定: start=(%.3f, %.3f) -> goal=(%.3f, %.3f) len=%.2fm",
                    path.front().x, path.front().y,
                    path.back().x, path.back().y,
                    nav::polylineLength(path));
            }
        }

        nav::TrackerOutput tout;
        nav::ActuatorOutput cl_act;
        if (has_odom && path_anchored) {
            tout = nav::computeTracker(st, path, cfg.tcfg, last_s,
                                       cfg.use_arctan_ref ? &cfg.arctan_spec : nullptr);
            if (!tout.arrived && !tout.abort_offtrack) {
                cl_act = nav::mapWorldVelocity(tout.vx_w, tout.vy_w, 0.0f, cfg.acfg);
            }
        }

        CtrlLogRow row;
        row.t_mono = t_mono;
        row.mode = cfg.mode.c_str();
        row.odom_stamp = has_odom ? snap->pose_stamp_ns : 0;
        row.odom_age_ms = odom_age_ms;
        row.x = st.x;
        row.y = st.y;
        row.theta = st.theta;
        row.s = tout.s;
        row.e_lat = tout.e_lat;
        row.phi_ref = tout.phi_ref;
        row.phi_cmd = tout.phi_cmd;
        row.vx_w = tout.vx_w;
        row.vy_w = tout.vy_w;
        row.delta = cfg.acfg.frame_delta_rad;
        row.link_ok = 1;  // 待接入 0xAA 上行回执 -> ILinkStatus

        if (cfg.mode == "shadow") {
            const float ol_stick = chassis_protocol::world_vel_to_stick(std::max(0.05f, cfg.speed_mps));
            const Open4Sample ol = evalOpen4At(
                static_cast<float>(t_mono), cfg.arctan_spec, ol_stick, cfg.speed_mps, 1.4f, 0.3f, 0.25f);
            radar_msg ol_msg = nav::zeroRadarMsg();
            ol_msg.x = ol.stick_x;
            ol_msg.y = ol.stick_y;
            chassis.set_velocity(ol_msg);

            if (has_odom && !tout.abort_offtrack) {
                last_s = tout.s;
            }
            row.fsm_state = ol.phase;
            row.stick_x = cl_act.msg.x;
            row.stick_y = cl_act.msg.y;
            row.ol_stick_x = ol.stick_x;
            row.ol_stick_y = ol.stick_y;
            csv.write(row);

            if (ol.done) break;
        } else {
            nav::SupervisorInput sup_in;
            sup_in.t_mono_s = t_mono;
            sup_in.has_odom = has_odom;
            sup_in.odom_age_ms = has_odom ? odom_age_ms : (cfg.odom_timeout_ms + 1);
            sup_in.link_ok = true;
            sup_in.external_stop = !rclcpp::ok();
            sup_in.track = tout;

            const nav::SupervisorDecision dec = supervisor.step(sup_in);

            radar_msg cmd = nav::zeroRadarMsg();
            if (dec.emit_motion) {
                last_s = tout.s;
                cmd = ramp.step(cl_act.msg, dt, cfg.acfg.ramp_rate_stick_per_s, cfg.acfg.min_move_stick);
            } else if (dec.state == nav::FsmState::ABORT) {
                ramp.reset();
                cmd = nav::zeroRadarMsg();
            } else if (dec.state == nav::FsmState::ARRIVE) {
                cmd = ramp.step(nav::zeroRadarMsg(), dt, cfg.acfg.ramp_rate_stick_per_s, 0.0f);
            }

            if (dec.state != nav::FsmState::PRECHECK) {
                chassis.set_velocity(cmd);
            }

            row.fsm_state = nav::fsmStateName(dec.state);
            row.stick_x = cmd.x;
            row.stick_y = cmd.y;
            csv.write(row);

            if (dec.finished) {
                if (!dec.abort_reason.empty()) {
                    RCLCPP_WARN(node->get_logger(),
                                "闭环中止 (reason=%s, s=%.2f/%.2f, e_lat=%.3f, age=%lldms)",
                                dec.abort_reason.c_str(), tout.s, tout.s_total, tout.e_lat,
                                static_cast<long long>(odom_age_ms));
                    exit_code = 1;
                } else {
                    RCLCPP_INFO(node->get_logger(),
                                "闭环到达终点 (t=%.2fs, dist_goal=%.3fm, s=%.2f/%.2fm)",
                                t_mono, tout.dist_goal, tout.s, tout.s_total);
                    exit_code = 0;
                }
                break;
            }
        }

        next_tick += period;
        const auto after_work = std::chrono::steady_clock::now();
        if (next_tick < after_work) {
            next_tick = after_work;
        }
        std::this_thread::sleep_until(next_tick);
    }

    sendStopBurst(chassis);
    return exit_code;
}

}  // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("gps_pp_test");

    RunConfig cfg;
    if (!loadRunConfig(node, cfg)) {
        rclcpp::shutdown();
        return 2;
    }

    if (cfg.dry_run) {
        printDryRun(cfg);
        rclcpp::shutdown();
        return 0;
    }

    SerialChassis chassis(cfg.port, 115200);
    if (!chassis.isOpen()) {
        RCLCPP_ERROR(node->get_logger(), "打开串口 %s 失败: %s",
                     cfg.port.c_str(), chassis.lastError().c_str());
        rclcpp::shutdown();
        return 1;
    }

    // ── 保留 origin/main (48c7d33) 的 TST_PATH_5 原版闭环供 A/B 对照 ─────────
    if (cfg.mode == "tst5") {
        auto sensor = std::make_shared<Sensor>(cfg.odom_topic, cfg.imu_topic);
        rclcpp::executors::SingleThreadedExecutor exec;
        exec.add_node(sensor);
        RCLCPP_INFO(node->get_logger(), "启动 mode=tst5 (48c7d33 arctan 弧长域闭环原版)");
        const bool ok = tst5_detail::runTestPath5(chassis, *sensor, exec, cfg.log_csv);
        rclcpp::shutdown();
        return ok ? 0 : 1;
    }

    CtrlCsvLogger csv;
    if (!csv.open(cfg.log_csv)) {
        RCLCPP_ERROR(node->get_logger(), "无法打开日志文件: %s", cfg.log_csv.c_str());
        rclcpp::shutdown();
        return 1;
    }

    int exit_code = 0;
    if (cfg.mode == "open3") {
        RCLCPP_INFO(node->get_logger(), "启动 mode=open3 (三段开环基线)");
        exit_code = runOpen3(chassis, cfg.rate_hz) ? 0 : 1;
    } else if (cfg.mode == "open4") {
        RCLCPP_INFO(node->get_logger(),
                    "启动 mode=open4 (arctan 连续转角开环基线, path=%s, v=%.2fm/s, scale=%.2f)",
                    cfg.effective_path.c_str(), cfg.speed_mps, cfg.path_scale);
        exit_code = runOpen4(chassis, cfg.arctan_spec, cfg.rate_hz, cfg.speed_mps, csv) ? 0 : 1;
    } else {
        exit_code = runClosedOrShadow(node, chassis, cfg, csv);
    }

    csv.close();
    rclcpp::shutdown();
    return exit_code;
}
