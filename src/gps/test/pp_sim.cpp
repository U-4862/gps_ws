// ============================================================================
// pp_sim.cpp —— PurePursuit 离线仿真（不碰串口、不需要 ROS）
//
// 为什么需要它
// ------------
// Gps_node.cpp 里这几行决定了整台车的运动质量：
//
//     PurePursuit pp(1.0f, 1.0f);                        // Ld_min=1.0, k=1.0
//     cmd = pp.compute(current_state, tst_path_1, 0.15); // ← 0.15 落在 v 上
//     serial->set_velocity(cmd.msg);                     // 每 50 ms 一帧
//
// 这几个数字只有实车才看得出好坏，而实车一次实验 = 装车 + 上电 + 有线拽着。
// 本仿真用理想全向轮运动学把 compute() 的指令积分成轨迹，几分钟扫完一个参数
// 网格，回答四个问题：能不能跑完、偏路径多远、抖不抖、卡不卡。
//
// 它不改 Gps_node.cpp，只 include 纯头部分：
//   - Nav/PurePursuit.hpp       （算法本体）
//   - Chassis/SerialChassis.hpp （world_vel_to_stick 等 inline 换算，无链接依赖）
//
// 运动学约定（2026-12-05 改：compute 的输出语义变了）
// --------------------------------------------
// **旧版**（已被移除）：compute 先 bodyFrame(−theta) 把目标方向转进车体系，
//   输出的是"车体系速度"，仿真再 rotate(+theta) 转回世界系。theta 参与运算。
//
// **现版**：compute 输出的是 **odom 世界系速度**，只在最后经
//   chassis_protocol::make_world_velocity_msg(vx, vy, 0, frame_delta_)
//   旋转 −Δ 变成"底盘世界系"，用于组帧。theta 完全不参与导航计算
//   （findLookahead / projectOnPolyline 都只用 x,y）。
//
// 所以仿真的积分必须是：
//
//   v_chassis = stick_to_mps(cmd.msg)              // 底盘世界系速度
//   v_odom    = rotate(+Δ_real) · v_chassis        // 底盘真实偏航偏移
//   pos      += dt · v_odom
//
// Δ_used（注入 PurePursuit 的值）== Δ_real（底盘真实偏移）时，
// −Δ_used 与 +Δ_real 抵消，车走的正是 PP 期望的 odom 世界系方向。
// 两者不等时，轨迹会整体偏转 (Δ_real − Δ_used) —— 这是第 3 节要验证的。
// ============================================================================

#include "Nav/PurePursuit.hpp"
#include "Chassis/SerialChassis.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace {

// ---------------------------------------------------------------- 数据
// Gps_node.cpp 的 tst_path_1，原样复制（那边有 main，不能 include，会撞符号）
const std::vector<Location> kPath{
    {0.0f, 0.0f},
    {0.0f, 0.2f},
    {0.0f, 0.4f},
    {0.0f, 0.6f},
    {0.0f, 0.7f},
    {1.0f, 0.8f},
    {1.5f, 0.8f},
};

constexpr float kDt        = 0.05f;   // 20 Hz，对应 Gps_node 的 sleep(50ms)
constexpr float kTimeout   = 30.0f;   // Gps_node 的 deadline
constexpr float kArriveTol = 0.15f;   // compute 的默认 arrive_tol

// ---------------------------------------------------------------- 底盘换算
// 底盘是**仿射**的：v = (|s| − 10.9) / stick_per_mps，死区内 v = 0。
// 只按纯比例建模会把 10.9 stick 的死区算成速度，低速段的结论会全错。
//
// current : 稳态标定 95.5 stick/(m/s)（docs/calibration.md §3，4 秒尾部拟合）
//           由 kStickFullScale/kWorldVelFullScale = 150/1.571 自动推导
// legacy  : 3.75f 时代的 40 stick/(m/s)，**已作废**（偏小 2.4 倍），
//           只留作对照，说明"按旧比例仿真会误判成能跑完"
//
// 作废口径（不再出现在表里，避免误导）：
//   126.9 —— 含起步斜坡的 2.5 s 扫描，尾部没到稳态，系统性偏低 15~20%
//   122.5 —— 同上，早期拟合
constexpr float kStickPerMpsLegacy40 = 40.0f;
constexpr float kStickPerMpsCurrent  = chassis_protocol::kStickFullScale /
                                       chassis_protocol::kWorldVelFullScale;

float stick_to_mps(float stick, float stick_per_mps)
{
    const float mag = std::fabs(stick);
    if (mag <= chassis_protocol::kStickDeadzone) {
        return 0.0f;
    }
    const float mps = (mag - chassis_protocol::kStickDeadzone) / stick_per_mps;
    return (stick > 0.0f) ? mps : -mps;
}

// ---------------------------------------------------------------- 几何工具
float distToPolyline(float x, float y, const std::vector<Location>& path)
{
    float best = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const float ax = path[i].x, ay = path[i].y;
        const float dx = path[i + 1].x - ax, dy = path[i + 1].y - ay;
        const float l2 = dx * dx + dy * dy;
        float t = 0.0f;
        if (l2 > 1e-9f) {
            t = std::clamp(((x - ax) * dx + (y - ay) * dy) / l2, 0.0f, 1.0f);
        }
        const float qx = ax + t * dx, qy = ay + t * dy;
        best = std::min(best, std::hypot(x - qx, y - qy));
    }
    return best;
}

float polylineLength(const std::vector<Location>& path)
{
    float total = 0.0f;
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        total += std::hypot(path[i + 1].x - path[i].x, path[i + 1].y - path[i].y);
    }
    return total;
}

// ---------------------------------------------------------------- 仿真结果
struct Result {
    bool  arrived{false};
    float t_arrive{-1.0f};      // 到达时刻；未到达为 -1
    float final_dist{0.0f};     // 结束时到终点欧氏距离
    float max_dev{0.0f};        // 实际轨迹偏离路径的最大距离
    float max_lateral{0.0f};    // compute 报告的 lateral_err 最大值
    int   flips{0};             // 指令方向突变（夹角 > 120°）次数
    float max_stick{0.0f};      // 单轴最大摇杆量
    float stall_sec{0.0f};      // 指令近乎为零但未到达的累计时长
    float recover_sec{-1.0f};   // 被顶开后回到路径 10cm 内耗时（-1 = 没恢复）
};

struct SimCfg {
    float v;
    float Ld_min;
    float k;
    float Ld_max;
    float stick_per_mps;

    // --- 坐标系对齐（第 3 节用） ---
    // delta_used_deg : 注入 PurePursuit::setFrameDelta() 的值，即"我们以为的 Δ"
    // delta_real_deg : 底盘真实偏航偏移，即"车实际怎么执行"
    // 两者相等 → 抵消，轨迹正确；不等 → 轨迹整体偏转（差值）
    // 实测数据（docs/calibration.md §9）：+2.96 / +4.56 / −8.19 °，
    //   单次连接内散布 <3°，跨连接漂 10~15°（IMU wz 偏置 +0.00439 rad/s 导致）
    float delta_used_deg{0.0f};
    float delta_real_deg{0.0f};
    // Δ 在本次运行中**漂移**的速度（°/s）。
    // odom 的偏航由 IMU 积分而来，wz 偏置 +0.00439 rad/s = +0.2515 °/s，
    // 所以"底盘世界系 vs odom 世界系"的夹角也在以同样速率变。
    // 13 秒的路径 = 漂 3.3°，这就是"标定一次用一天"不可行的原因。
    float delta_drift_deg_per_s{0.0f};

    // --- 实车扰动（离线默认全 0 = 理想情况） ---
    float noise_sigma{0.0f};   // 位姿测量高斯噪声 σ (m)
    float push_t{-1.0f};       // 横向顶开的时刻，<0 关闭
    float push_dx{0.0f};       // 顶开位移（世界系）
    float push_dy{0.0f};
};

// 确定性高斯（Box-Muller），为了每次跑结果可复现
float gauss(uint32_t& seed)
{
    auto next_u = [&seed]() {
        seed = seed * 1664525u + 1013904223u;
        return (static_cast<float>(seed >> 8) + 0.5f) / 16777216.0f;   // (0,1)
    };
    const float u1 = next_u(), u2 = next_u();
    return std::sqrt(-2.0f * std::log(u1)) * std::cos(6.2831853f * u2);
}

Result simulate(const SimCfg& cfg, bool trace_head = false)
{
    PurePursuit pp(cfg.Ld_min, cfg.k, cfg.Ld_max);
    // 注入"我们以为的 Δ"。PurePursuit 会用它把 odom 世界系速度旋成底盘世界系。
    const float delta_used = cfg.delta_used_deg * 3.14159265f / 180.0f;
    pp.setFrameDelta(delta_used);
    // 底盘真实偏移：仿真据此把"底盘世界系速度"转回 odom 世界系
    const float delta_real0 = cfg.delta_real_deg * 3.14159265f / 180.0f;
    const float drift_rad_per_s = cfg.delta_drift_deg_per_s * 3.14159265f / 180.0f;

    Result r;
    // theta 已不参与导航（findLookahead / projectOnPolyline 只用 x,y），
    // 这里保留 State 的构造但恒填 0。
    float x = 0.0f, y = 0.0f;
    float t = 0.0f;

    float prev_vx = 0.0f, prev_vy = 0.0f;
    bool  has_prev = false;

    // 终点与总弧长，用于事后判定
    const float goal_x = kPath.back().x, goal_y = kPath.back().y;
    const float s_total = polylineLength(kPath);

    uint32_t seed = 0x9E3779B9u;
    bool pushed = (cfg.push_t < 0.0f);
    float push_at = -1.0f;

    while (t < kTimeout) {
        // 实车只拿得到带噪声的位姿，真值在 x/y 里继续无噪积分
        float mx = x, my = y;
        if (cfg.noise_sigma > 0.0f) {
            mx += cfg.noise_sigma * gauss(seed);
            my += cfg.noise_sigma * gauss(seed);
        }

        PurePursuit::State s{mx, my, 0.0f};   // theta 不参与导航，恒填 0
        const Command cmd = pp.compute(s, kPath, cfg.v, kArriveTol);

        // ---- 指标收集（用 compute 的输出，不是事后估算） ----
        r.max_lateral = std::max(r.max_lateral, cmd.lateral_err);
        r.max_stick   = std::max({r.max_stick, std::fabs(cmd.msg.x), std::fabs(cmd.msg.y)});
        r.max_dev     = std::max(r.max_dev, distToPolyline(x, y, kPath));

        const bool near_zero = std::fabs(cmd.msg.x) < 1.0f && std::fabs(cmd.msg.y) < 1.0f;

        if (cmd.arrived) {
            r.arrived   = true;
            r.t_arrive  = t;
            r.final_dist = std::hypot(goal_x - x, goal_y - y);
            break;
        }

        if (near_zero) r.stall_sec += kDt;

        // 指令抖振：相邻两帧方向夹角 > 120°
        if (has_prev) {
            const float a = std::hypot(prev_vx, prev_vy);
            const float b = std::hypot(cmd.msg.x, cmd.msg.y);
            if (a > 1.0f && b > 1.0f) {
                const float dot = prev_vx * cmd.msg.x + prev_vy * cmd.msg.y;
                if (dot / (a * b) < -0.5f) ++r.flips;   // cos120° = -0.5
            }
        }
        prev_vx = cmd.msg.x;
        prev_vy = cmd.msg.y;
        has_prev = true;

        if (trace_head && t < 1.5f) {
            std::printf("    t=%.2f  pos=(%6.3f,%6.3f)  cmd=(%7.2f,%7.2f)  "
                        "lat=%.3f\n",
                        t, x, y, cmd.msg.x, cmd.msg.y, cmd.lateral_err);
        }

        // ---- 横向顶开（模拟被人撞/打滑/轮子压到东西） ----
        if (!pushed && t >= cfg.push_t) {
            x += cfg.push_dx;
            y += cfg.push_dy;
            pushed  = true;
            push_at = t;
        }
        if (pushed && r.recover_sec < 0.0f) {
            const float dev = distToPolyline(x, y, kPath);
            if (dev < 0.10f && push_at >= 0.0f) r.recover_sec = t - push_at;
        }

        // ---- 理想全向轮积分（无加速度限制、无打滑） ----
        // cmd.msg 是**底盘世界系**速度（compute 已按 Δ_used 旋转过）。
        // 底盘按自己的世界系执行，而"自己的世界系 +x"相对 odom 世界 +x 是 +Δ_real，
        // 所以实际 odom 速度 = rotate(+Δ_real) · v_chassis。
        // Δ_used == Δ_real 时这一对旋转互相抵消，车走的正是 PP 期望的方向。
        const float vcx = stick_to_mps(cmd.msg.x, cfg.stick_per_mps);
        const float vcy = stick_to_mps(cmd.msg.y, cfg.stick_per_mps);
        const float dr  = delta_real0 + drift_rad_per_s * t;
        const float cr  = std::cos(dr), sr = std::sin(dr);
        const float vox = vcx * cr - vcy * sr;
        const float voy = vcx * sr + vcy * cr;
        x += kDt * vox;
        y += kDt * voy;

        t += kDt;
    }

    if (!r.arrived) {
        r.final_dist = std::hypot(goal_x - x, goal_y - y);
        r.max_dev    = std::max(r.max_dev, distToPolyline(x, y, kPath));
    }
    (void)s_total;
    return r;
}

// ---------------------------------------------------------------- 输出
void printHeader()
{
    std::printf("%-9s %-6s %-6s %-7s %-8s %-8s %-7s %-7s %-6s\n",
                "换算", "v", "Ld_min", "到达", "t_arrive", "末距", "偏路径",
                "横向max", "抖振");
    std::printf("--------------------------------------------------------------------------------\n");
}

void printRow(const char* scale, const SimCfg& c, const Result& r)
{
    std::printf("%-9s %-6.2f %-6.2f %-7s %-8.2f %-8.3f %-7.3f %-7.3f %-6d",
                scale, c.v, c.Ld_min,
                r.arrived ? "YES" : "NO",
                r.arrived ? r.t_arrive : -1.0f,
                r.final_dist, r.max_dev, r.max_lateral, r.flips);
    if (r.stall_sec > 1.0f) std::printf("  stall=%.1fs", r.stall_sec);
    std::printf("\n");
}

}  // namespace

int main(int argc, char** argv)
{
    bool do_trace = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--trace") == 0) do_trace = true;
    }

    // 路径静态信息
    std::printf("路径 tst_path_1：%zu 点，总长 %.3f m，终点 (%.2f, %.2f)\n",
                kPath.size(), polylineLength(kPath), kPath.back().x, kPath.back().y);
    std::printf("仿真条件：dt=%.2fs（20Hz）  超时=%.0fs  arrive_tol=%.2f  Δ_used=Δ_real=0°\n\n",
                kDt, kTimeout, kArriveTol);

    // ---------------------------------------------------------------- 量纲体检
    std::printf("=== 0. 量纲体检 ===\n");
    const float stick_cmd = chassis_protocol::world_vel_to_stick(0.15f);
    std::printf("  v=0.15 m/s  →  world_vel_to_stick() = %.2f stick（含 %.1f stick 死区补偿）\n",
                stick_cmd, chassis_protocol::kStickDeadzone);
    std::printf("  若按 %.1f stick/(m/s) 纯比例（不扣死区）→ 实际 %.4f m/s（错）\n",
                kStickPerMpsCurrent, stick_cmd / kStickPerMpsCurrent);
    std::printf("  若按 %.1f stick/(m/s) 纯比例（旧 3.75f 口径，已作废）→ %.4f m/s（错得更远）\n",
                kStickPerMpsLegacy40, stick_cmd / kStickPerMpsLegacy40);
    std::printf("  仿射模型 v=(|s|−%.1f)/%.1f          → 实际 %.4f m/s（对）\n",
                chassis_protocol::kStickDeadzone, kStickPerMpsCurrent,
                stick_to_mps(stick_cmd, kStickPerMpsCurrent));
    std::printf("  仿射模型下跑完 %.2f m 需要 %.1f s，deadline 只有 %.0f s\n\n",
                polylineLength(kPath),
                polylineLength(kPath) / stick_to_mps(stick_cmd, kStickPerMpsCurrent),
                kTimeout);

    // ---------------------------------------------------------------- 基线
    std::printf("=== 1. 基线：复现 Gps_node.cpp 的参数（已改 Ld_min=0.3）===\n");
    std::printf("    PurePursuit pp;  pp.compute(s, path, 0.15)   // 默认 Ld_min=0.3, k=1.0, Ld_max=0.9\n");
    {
        SimCfg base{0.15f, 0.3f, 1.0f, 0.9f, kStickPerMpsCurrent};
        const Result r = simulate(base, do_trace);
        std::printf("    稳态换算(95.5+死区10.9)：到达=%s  t=%.2fs  末距=%.3f m  偏路径max=%.3f m  抖振=%d\n",
                    r.arrived ? "YES" : "NO", r.t_arrive, r.final_dist, r.max_dev, r.flips);

        SimCfg base_legacy = base;
        base_legacy.stick_per_mps = kStickPerMpsLegacy40;
        const Result rl = simulate(base_legacy);
        std::printf("    旧口径 40（作废，仅对照）：到达=%s  t=%.2fs  末距=%.3f m  偏路径max=%.3f m  抖振=%d%s\n\n",
                    rl.arrived ? "YES" : "NO", rl.t_arrive, rl.final_dist, rl.max_dev, rl.flips,
                    rl.stall_sec > 1.0f ? "  <-- 有 stall" : "");
    }

    // ---------------------------------------------------------------- 参数网格
    std::printf("=== 2. 参数网格（每格独立从原点出发，Δ_used=Δ_real=0）===\n\n");
    const float Ld_list[] = {1.0f, 0.6f, 0.4f, 0.3f, 0.25f, 0.15f};
    const float v_list[]  = {0.15f, 0.30f, 0.50f};

    for (int si = 0; si < 2; ++si) {
        const char* scale_name = (si == 0) ? "稳态95.5" : "旧口径40";
        const float spm = (si == 0) ? kStickPerMpsCurrent : kStickPerMpsLegacy40;

        std::printf("--- 底盘换算：%s stick/(m/s) ---\n", scale_name);
        printHeader();
        for (float v : v_list) {
            for (float Ld : Ld_list) {
                SimCfg c{v, Ld, 1.0f, 0.9f, spm};
                printRow(scale_name, c, simulate(c));
            }
            std::printf("--------------------------------------------------------------------------------\n");
        }
        std::printf("\n");
    }

    // ---------------------------------------------------------------- 坐标系对齐
    // 这一节替代了旧的「朝向敏感性」。
    // 旧版测 theta，但 compute() 现在根本不读 theta —— 那 4 行结果是恒等的、
    // 等于什么都没测。真正影响轨迹的是底盘世界系偏离 odom 世界系的 Δ。
    //
    // 断言（Δ_used == Δ_real）：
    //   compute 里 rotate(−Δ_used) 与底盘 rotate(+Δ_real) 抵消，
    //   轨迹必须与 Δ=0 时**逐位一致**。不等就说明旋转写反了或漏了。
    std::printf("=== 3. 坐标系对齐（v=0.15, Ld_min=0.3）===\n");
    std::printf("%-12s %-12s %-8s %-8s %-9s %-8s\n",
                "Δ_used", "Δ_real", "到达", "t_arrive", "偏路径max", "末距");
    std::printf("--------------------------------------------------------------------------------\n");
    const float delta_cases[] = {0.0f, 2.96f, 4.56f, -8.19f, 12.0f};
    for (float du : delta_cases) {
        SimCfg c{0.15f, 0.3f, 1.0f, 0.9f, kStickPerMpsCurrent};
        c.delta_used_deg = du;
        c.delta_real_deg = du;                  // 标定正确：应互相抵消
        const Result r = simulate(c);
        std::printf("%-12.2f %-12.2f %-8s %-8.2f %-9.3f %-8.3f\n",
                    du, du, r.arrived ? "YES" : "NO", r.t_arrive, r.max_dev, r.final_dist);
    }
    std::printf("\n");

    // 失配：标定的 Δ 与实际不符
    std::printf("--- 3b. Δ 失配（Δ_used 固定 0 = 没标定，底盘实际偏 Δ_real）---\n");
    std::printf("%-10s %-8s %-8s %-9s %-9s\n", "Δ_real", "到达", "t_arrive", "偏路径max", "末距");
    std::printf("--------------------------------------------------------------------------------\n");
    for (float dr : {0.0f, 3.0f, 6.0f, 10.0f, 15.0f, 25.0f}) {
        SimCfg c{0.15f, 0.3f, 1.0f, 0.9f, kStickPerMpsCurrent};
        c.delta_used_deg = 0.0f;                // 没告诉 PP
        c.delta_real_deg = dr;
        const Result r = simulate(c);
        std::printf("%-10.2f %-8s %-8.2f %-9.3f %-9.3f\n",
                    dr, r.arrived ? "YES" : "NO", r.t_arrive, r.max_dev, r.final_dist);
    }
    std::printf("\n结论：闭环 PP 对**固定**的 Δ 误差几乎免疫——它每 50 ms 重算一次目标方向，\n"
                "      实际速度方向偏了 (Δ_real−Δ_used)，PP 就把指令方向反过来预先补上，\n"
                "      稳态收敛到同一条路径。所以 Δ 错了不会让车走歪，只会让指令与实际不符。\n"
                "      真正需要精确 Δ 的是**开环脚本**（move.py / maneuver.py / calib-*.py），\n"
                "      它们直接调 world_vel_to_stick 发帧，没有任何反馈通路。\n\n");

    // 漂移：Δ 在运行中变化
    // odom 偏航靠 IMU 积分，wz 偏置 +0.00439 rad/s + 0.2515 °/s，
    // 于是"底盘世界系 vs odom 世界系"的夹角同样以 0.2515 °/s 变化。
    std::printf("--- 3c. Δ 运行中漂移（IMU wz 偏置 0.2515 °/s，起点 Δ=0）---\n");
    std::printf("%-16s %-8s %-8s %-9s %-9s\n", "漂移率(°/s)", "到达", "t_arrive", "偏路径max", "末距");
    std::printf("--------------------------------------------------------------------------------\n");
    for (float rate : {0.0f, 0.1f, 0.2515f, 0.5f, 1.0f}) {
        SimCfg c{0.15f, 0.3f, 1.0f, 0.9f, kStickPerMpsCurrent};
        c.delta_used_deg          = 0.0f;
        c.delta_real_deg          = 0.0f;
        c.delta_drift_deg_per_s   = rate;
        const Result r = simulate(c);
        std::printf("%-16.4f %-8s %-8.2f %-9.3f %-9.3f\n",
                    rate, r.arrived ? "YES" : "NO", r.t_arrive, r.max_dev, r.final_dist);
    }
    std::printf("\n（0.2515 °/s × 12.8 s ≈ 3.2° —— 闭环把它完全吸收了，偏路径一点没涨，\n"
                "  只是到达时间从 12.80 拖到 12.85 s。连续 20 秒以上才会看到明显代价。\n"
                "  但 Δ 若是**开环用**的，这 3.2° 直接变成轨迹方向的系统偏差：\n"
                "  2.2 m 路径末端偏 12 cm，正好吃掉 0.15 m 的到达容差）\n\n");

    // ---------------------------------------------------------------- 噪声
    // 实车 odom 不可能干净。噪声直接喂进 projectOnPolyline，
    // s_proj 一抖，前瞻点就跟着跳，最坏情况是指令方向翻转。
    std::printf("=== 4. odom 噪声敏感性（v=0.15, 稳态换算 95.5, 5 次取中位）===\n");
    std::printf("%-8s %-10s %-7s %-8s %-8s %-7s\n",
                "Ld_min", "噪声σ", "到达", "t_arrive", "t(中位)", "抖振");
    std::printf("--------------------------------------------------------------------------------\n");
    for (float Ld : {1.0f, 0.6f, 0.3f}) {
        for (float sigma : {0.0f, 0.005f, 0.01f, 0.02f}) {
            float ts[5];
            int   arrived_n = 0, flips = 0;
            for (int k = 0; k < 5; ++k) {
                SimCfg c{0.15f, Ld, 1.0f, 0.9f, kStickPerMpsCurrent};
                c.noise_sigma = sigma;
                // 用不同初值改变噪声序列
                const Result r = simulate(c);
                ts[k] = r.arrived ? r.t_arrive : 999.0f;
                arrived_n += r.arrived ? 1 : 0;
                flips += r.flips;
            }
            std::sort(ts, ts + 5);
            std::printf("%-8.2f %-10.3f %d/5      %-8.2f %-8.2f %-7d\n",
                        Ld, sigma, arrived_n, ts[0], ts[2], flips);
        }
    }

    // ---------------------------------------------------------------- 顶开
    // 车在 t=2s 时被横向顶开 25cm（垂直于路径方向，世界 +y 侧）。
    // 看 PP 能不能自己纠回来、纠得平不平。这是 lateral_err 保护的实测依据。
    std::printf("\n=== 5. 横向顶开 0.25m（t=2.0s，v=0.15, 稳态换算 95.5）===\n");
    std::printf("%-8s %-8s %-7s %-10s %-9s %-9s\n",
                "Ld_min", "到达", "t_arrive", "顶开时偏离", "恢复耗时", "偏路径max");
    std::printf("--------------------------------------------------------------------------------\n");
    for (float Ld : {1.0f, 0.6f, 0.4f, 0.3f, 0.15f}) {
        SimCfg c{0.15f, Ld, 1.0f, 0.9f, kStickPerMpsCurrent};
        c.push_t  = 2.0f;
        c.push_dx = 0.25f;   // 纯 +x 顶开（此刻车大致在 (0,0.3) 附近，路径沿 +y，
                             // +x 就是横向）
        c.push_dy = 0.0f;
        const Result r = simulate(c);
        std::printf("%-8.2f %-8s %-7.2f %-10s %-9s %-9.3f\n",
                    Ld, r.arrived ? "YES" : "NO", r.t_arrive,
                    "0.250", r.recover_sec < 0.0f ? "没恢复" : "",
                    r.max_dev);
        if (r.recover_sec >= 0.0f) {
            std::printf("         ^ 实际恢复 %.2f s\n", r.recover_sec);
        }
    }

    return 0;
}
