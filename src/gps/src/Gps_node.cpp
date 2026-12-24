#include "Chassis/SerialChassis.hpp"
#include "Nav/PurePursuit.hpp"
#include "Sensor/Sensor.hpp"
#include "Map/map.h"

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>
#include <string>
#include <thread>
#include <vector>
#include <memory>


#define TST_PATH_3  0
#define TST_PATH_4  0
#define TST_PATH_5  1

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

namespace {

// ── tst_path_5：arctan 参考路径的弧长域闭环（读 /Odometry）───────────────────
// 与 test_path_4 同一曲线与速度口径；参考点列、投影、控制律都只在本文件内，
// 不改 PurePursuit 的私有接口。参数含义与取值见 AGENTS.md「arctan 路径闭环」。
constexpr float kPathS1   = 1.0077f;
constexpr float kPathW1   = 0.0347f;
constexpr float kPathS2   = 2.2737f;
constexpr float kPathW2   = 0.0414f;
constexpr float kPathSEnd = 2.666f;

constexpr float  kLoopStep       = 0.01f;   // 参考点采样步长 m
constexpr int    kLoopRateHz     = 20;
constexpr float  kLoopVMax       = 0.45f;   // m/s，与 TST_PATH_4 的 V 一致
constexpr float  kLoopKE         = 1.0f;    // 横向修正增益 1/s
constexpr float  kLoopECorrMax   = 0.20f;   // 法向修速限幅 m/s
constexpr float  kLoopKEnd       = 1.5f;    // 末端减速增益 1/s
constexpr float  kLoopVMin       = 0.08f;   // 末端最低切向速度 m/s
constexpr float  kLoopRampS      = 0.30f;   // 起步速度斜坡 s
constexpr float  kLoopSStop      = 0.05f;   // 到达判据 m
constexpr float  kLoopEAbort     = 0.25f;   // 横向偏差中止阈值 m
constexpr float  kLoopSBack      = 0.10f;   // 弧长回退中止阈值 m
constexpr float  kLoopWinBack    = 0.30f;   // 投影窗口：向前一帧之前 m
constexpr float  kLoopWinAhead   = 0.50f;   // 投影窗口：向前一帧之后 m
constexpr auto   kLoopOdomStale  = std::chrono::milliseconds(200);
constexpr auto   kLoopStaleGive  = std::chrono::milliseconds(1000);
constexpr auto   kLoopTimeout    = std::chrono::milliseconds(20000);
constexpr auto   kLoopStartWait  = std::chrono::milliseconds(5000);
constexpr int    kLoopStopFrames = 6;       // 收尾零帧数（20 Hz × 0.3 s）

inline float fitF(float u, float w)
{
    return 0.5f + std::atan(u / w) / static_cast<float>(M_PI);
}

inline float pathPhi(float s)
{
    return static_cast<float>(M_PI_2) +
           static_cast<float>(M_PI_2) *
               (fitF(s - kPathS1, kPathW1) - fitF(s - kPathS2, kPathW2));
}

struct RefPoint
{
    float s {0.0f};
    float x {0.0f};
    float y {0.0f};
    float phi {0.0f};
};

struct PathProjection
{
    bool  valid {false};
    float s {0.0f};
    float e {0.0f};   // 有符号横向偏差：> 0 在路径左侧
    float x {0.0f};   // 垂足
    float y {0.0f};
};

// φ(s) 是单位切向，按梯形积分从 (x0,y0) 起积分；s 就是弧长。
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

// 在弧长窗口 [s_lo, s_hi] 内投影到参考点列（单调约束，防跨段跳变）。
PathProjection projectRef(const std::vector<RefPoint>& ref, float px, float py,
                          float s_lo, float s_hi)
{
    PathProjection out;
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
        // 沿切向的弧长偏移 t，夹在段内且夹进窗口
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
            out.e = tx * (py - qy) - ty * (px - qx);   // n = (−ty, tx)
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

}  // namespace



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
// 开环：s = V·(t − START_DELAY)，V=0.45 m/s，S_END=2.666 m
// 30 Hz，拐角不停车，按 φ(s) 连续旋转底盘世界系 x/y 摇杆量。
bool test_path_4(SerialChassis& chassis)
{
    constexpr float V           = 0.45f;   // m/s（目标速度）
    // 与 world_vel_to_stick 同一换算：0.45 → 10.9 + 0.45·150/1.571 ≈ 53.9
    constexpr float STICK       = chassis_protocol::kStickDeadzone
                                + V * (chassis_protocol::kStickFullScale /
                                       chassis_protocol::kWorldVelFullScale);
    constexpr float RAMP        = 0.3f;    // 起坡/落坡 s
    constexpr float STOP_HOLD   = 0.3f;    // 收尾零帧 s
    constexpr float START_DELAY = 1.4f;    // 发满 STICK 到起步的延迟 s（待复核）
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

// ── arctan 参考路径闭环（tst_path_5，读 /Odometry）────────────────────────────
// 控制律：切向 v_t = clamp(K_END·(S_END−s), V_MIN, V_MAX)，法向 −K_E·e，
// 世界系合成后经 make_world_velocity_msg(..., delta=0) 发摇杆；z 恒 0，不闭环航向。
bool test_path_5(SerialChassis& chassis,
                 Sensor& sensor,
                 rclcpp::executors::SingleThreadedExecutor& exec,
                 const std::string& csv_path)
{
    const auto log = rclcpp::get_logger("gps_pp_test");
    const auto period = std::chrono::milliseconds(1000 / kLoopRateHz);

    // 1) 等第一帧 odom（最多 5 s），以它为参考原点（只平移不旋转）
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
        // 切向 v_t·t，法向 −corr·n（e>0 在左侧 → 往右修）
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

    if (TST_PATH_5 == 1) {
        node->declare_parameter<std::string>("ctrl_log", "");
        const auto csv_path = node->get_parameter("ctrl_log").as_string();
        auto sensor = std::make_shared<Sensor>("/Odometry", "/livox/imu");
        rclcpp::executors::SingleThreadedExecutor exec;
        exec.add_node(sensor);
        const bool ok = test_path_5(chassis, *sensor, exec, csv_path);
        rclcpp::shutdown();
        return ok ? 0 : 1;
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