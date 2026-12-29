// ============================================================================
// test_closed_loop.cpp —— 闭环框架 L0 纯函数测试 + V1 真实执行器 SIL 扫描
//
// 不碰串口、不碰 ROS，直接由 scripts/test-closed-loop.sh 用 g++ -std=c++17 编译运行。
// 覆盖 closed_loop_plan.md 的 V0 与 V1 核心断言：
//   1. PathLib：弧长投影、四方向有符号横向误差（左正右负）、单调窗防回跳、
//      ArctanPathSpec 曲线积分、路径缩比
//   2. ActuatorMap：Δ 旋转、C5 矢量模长映射保方向 vs 逐轴死区扭曲量化、
//      C1 最低推力下限、max_stick 限幅、NaN/Inf 拒发、StickRamp 斜坡
//   3. Tracker：FF+FB 在路径上/偏左/偏右纠偏、C1 偏离超限中止、末端收敛、
//      PurePursuit 稀疏死锁路径回归
//   4. Supervisor FSM：PRECHECK -> RAMP -> TRACK -> ARRIVE -> STOP 及超时/偏离/急停 ABORT
//   5. V1 真实执行器 SIL 扫描：静止死时间 1.4 s、启动阈值 28 stick、稳态斜率 95.5、
//      odom 10 Hz + 延迟(50/100/150 ms) + 噪声 + Δ 误差(0/±5°/±10°) + 起点偏置
// ============================================================================

#include "Nav/ActuatorMap.hpp"
#include "Nav/PathLib.hpp"
#include "Nav/Supervisor.hpp"
#include "Nav/Tracker.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <limits>
#include <string>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

void check(bool cond, const char* name, const char* detail = nullptr)
{
    if (cond) {
        ++g_pass;
    } else {
        ++g_fail;
        if (detail != nullptr) {
            std::printf("  FAIL  %s  (%s)\n", name, detail);
        } else {
            std::printf("  FAIL  %s\n", name);
        }
    }
}

void checkNear(float got, float want, float tol, const char* name)
{
    const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
    if (ok) {
        ++g_pass;
    } else {
        ++g_fail;
        std::printf("  FAIL  %-42s got=%8.4f want=%8.4f tol=%.4f\n",
                    name, got, want, tol);
    }
}

float angleDiffDeg(float a_rad, float b_rad)
{
    const float d = nav::wrapAngle(a_rad - b_rad);
    return std::fabs(d) * (180.0f / nav::kPi);
}

// ----------------------------------------------------------------------------
// 1. PathLib
// ----------------------------------------------------------------------------
void testPathLib()
{
    std::printf("[1/5] PathLib 投影 / 有符号横偏 / ArctanPathSpec\n");

    // 四方向有符号横向误差：左正右负
    {
        // +x 路径：车在 +y 为左(+)
        const std::vector<Location> px{{0.0f, 0.0f}, {2.0f, 0.0f}};
        const auto p_left = nav::projectPolyline(1.0f, 0.25f, px);
        const auto p_right = nav::projectPolyline(1.0f, -0.25f, px);
        checkNear(p_left.s, 1.0f, 1e-4f, "+x proj s");
        checkNear(p_left.e_lat, +0.25f, 1e-4f, "+x left is +e_lat");
        checkNear(p_right.e_lat, -0.25f, 1e-4f, "+x right is -e_lat");

        // +y 路径：车在 -x 为左(+)
        const std::vector<Location> py{{0.0f, 0.0f}, {0.0f, 2.0f}};
        checkNear(nav::projectPolyline(-0.20f, 0.8f, py).e_lat, +0.20f, 1e-4f, "+y left(-x) is +e_lat");
        checkNear(nav::projectPolyline(+0.20f, 0.8f, py).e_lat, -0.20f, 1e-4f, "+y right(+x) is -e_lat");

        // -x 路径：车在 -y 为左(+)
        const std::vector<Location> pnx{{2.0f, 0.0f}, {0.0f, 0.0f}};
        checkNear(nav::projectPolyline(1.0f, -0.15f, pnx).e_lat, +0.15f, 1e-4f, "-x left(-y) is +e_lat");
        checkNear(nav::projectPolyline(1.0f, +0.15f, pnx).e_lat, -0.15f, 1e-4f, "-x right(+y) is -e_lat");

        // -y 路径：车在 +x 为左(+)
        const std::vector<Location> pny{{0.0f, 2.0f}, {0.0f, 0.0f}};
        checkNear(nav::projectPolyline(+0.30f, 1.0f, pny).e_lat, +0.30f, 1e-4f, "-y left(+x) is +e_lat");
        checkNear(nav::projectPolyline(-0.30f, 1.0f, pny).e_lat, -0.30f, 1e-4f, "-y right(-x) is -e_lat");
    }

    // 拐点优先切入后续段 & 局部窗口防回跳
    {
        const auto tst3 = nav::presetPath("tst3", 1.0f);
        checkNear(nav::polylineLength(tst3), 2.95f, 1e-3f, "tst3 total length 2.95m");
        const auto at_corner = nav::projectPolyline(0.0f, 1.10f, tst3);
        checkNear(at_corner.s, 1.10f, 1e-3f, "tst3 corner s=1.10");
        check(angleDiffDeg(at_corner.phi_ref, nav::kPi) < 1.0f, "tst3 corner tangent switches to -x");

        // 缩比 0.65
        const auto tst3_s = nav::presetPath("tst3", 0.65f);
        checkNear(nav::polylineLength(tst3_s), 2.95f * 0.65f, 1e-3f, "tst3 scale 0.65 length");
    }

    // ArctanPathSpec 曲线与 tst_path_4 参数一致性
    {
        nav::ArctanPathSpec spec;
        const auto pts = spec.sampleToPolyline(0.02f);
        check(pts.size() > 100, "arctan polyline has >100 points");
        checkNear(pts.front().x, 0.0f, 1e-5f, "arctan starts at x=0");
        checkNear(pts.front().y, 0.0f, 1e-5f, "arctan starts at y=0");
        checkNear(nav::polylineLength(pts), spec.totalLength(), 0.02f, "arctan length ~= 2.666m");
        // 首段指向 +y，中段指向 -x，末段指向 +y
        check(angleDiffDeg(spec.phiAt(0.1f), nav::kHalfPi) < 3.0f, "arctan s=0.1 ~ +90 deg");
        check(angleDiffDeg(spec.phiAt(1.6f), nav::kPi) < 5.0f, "arctan s=1.6 ~ 180 deg");
        check(angleDiffDeg(spec.phiAt(2.6f), nav::kHalfPi) < 10.0f, "arctan s=2.6 ~ +90 deg");
    }

    // arctan_rev 预设、rotatePath 与 resolvePathPreset 单一真相源验证
    {
        const auto fwd = nav::presetPath("arctan", 1.0f);
        const auto rev = nav::presetPath("arctan_rev", 1.0f);
        check(rev.size() == fwd.size() && rev.size() > 100, "arctan_rev point count matches arctan");
        checkNear(rev.front().x, 0.0f, 1e-5f, "arctan_rev starts at x=0");
        checkNear(rev.front().y, 0.0f, 1e-5f, "arctan_rev starts at y=0");
        checkNear(rev.back().x, -fwd.back().x, 1e-3f, "arctan_rev goal x = -arctan goal x");
        checkNear(rev.back().y, -fwd.back().y, 1e-3f, "arctan_rev goal y = -arctan goal y");
        checkNear(nav::polylineLength(rev), 2.666f, 0.02f, "arctan_rev length ~= 2.666m");

        const auto res_rev = nav::resolvePathPreset("arctan_rev", 1.0f, 0.0f);
        check(res_rev.use_arctan_spec, "resolvePathPreset(arctan_rev) enables arctan_spec");
        // 首段 -y (-90°)，中段 +x (0°)，末段 -y (-90°)
        check(angleDiffDeg(res_rev.arctan_spec.phiAt(0.1f), -nav::kHalfPi) < 3.0f, "arctan_rev s=0.1 ~ -90 deg");
        check(angleDiffDeg(res_rev.arctan_spec.phiAt(1.6f), 0.0f) < 5.0f, "arctan_rev s=1.6 ~ 0 deg");
        check(angleDiffDeg(res_rev.arctan_spec.phiAt(2.6f), -nav::kHalfPi) < 10.0f, "arctan_rev s=2.6 ~ -90 deg");

        // arctan + 180° 旋转与 arctan_rev 完全重合
        const auto res_rot180 = nav::resolvePathPreset("arctan", 1.0f, 180.0f);
        checkNear(res_rot180.points.back().x, res_rev.points.back().x, 1e-3f, "arctan+180deg x == arctan_rev x");
        checkNear(res_rot180.points.back().y, res_rev.points.back().y, 1e-3f, "arctan+180deg y == arctan_rev y");

        // rotatePath 与普通折线预设（l_turn 逆时针转 90°: +y->-x 变为 -x->-y）
        const auto l_rot = nav::resolvePathPreset("l_turn", 1.0f, 90.0f);
        check(!l_rot.use_arctan_spec, "resolvePathPreset(l_turn) does not enable arctan_spec");
        checkNear(l_rot.points.back().x, -0.8f, 1e-4f, "l_turn +90deg goal x = -0.8");
        checkNear(l_rot.points.back().y, -0.8f, 1e-4f, "l_turn +90deg goal y = -0.8");

        const auto unit_rot = nav::rotatePath({{1.0f, 0.0f}}, nav::kHalfPi);
        checkNear(unit_rot.front().x, 0.0f, 1e-5f, "rotatePath (1,0) +90deg x=0");
        checkNear(unit_rot.front().y, 1.0f, 1e-5f, "rotatePath (1,0) +90deg y=1");
    }

    // 四方向直线路径生成、预设名、平移与 chassis-jog 参数解析
    {
        const struct {
            const char* preset;
            nav::CardinalDir dir;
            float gx;
            float gy;
        } kDirs[] = {
            {"straight_px", nav::CardinalDir::PosX, +1.0f,  0.0f},
            {"straight_nx", nav::CardinalDir::NegX, -1.0f,  0.0f},
            {"straight_py", nav::CardinalDir::PosY,  0.0f, +1.0f},
            {"straight_ny", nav::CardinalDir::NegY,  0.0f, -1.0f},
        };
        for (const auto& d : kDirs) {
            check(nav::isCardinalStraightPath(d.preset), "preset recognized as cardinal");
            const auto p = nav::presetPath(d.preset, 1.2f);
            check(p.size() >= 3, "cardinal straight has >=3 waypoints");
            checkNear(p.front().x, 0.0f, 1e-5f, "cardinal starts at x=0");
            checkNear(p.front().y, 0.0f, 1e-5f, "cardinal starts at y=0");
            checkNear(p.back().x, d.gx * 1.2f, 1e-4f, "cardinal goal x");
            checkNear(p.back().y, d.gy * 1.2f, 1e-4f, "cardinal goal y");
            checkNear(nav::polylineLength(p), 1.2f, 1e-4f, "cardinal length");

            const auto shifted = nav::translatePath(p, 0.45f, -0.80f);
            checkNear(shifted.front().x, 0.45f, 1e-5f, "translate start x");
            checkNear(shifted.front().y, -0.80f, 1e-5f, "translate start y");
            checkNear(shifted.back().x, 0.45f + d.gx * 1.2f, 1e-4f, "translate goal x");
            checkNear(shifted.back().y, -0.80f + d.gy * 1.2f, 1e-4f, "translate goal y");
        }
        check(!nav::isCardinalStraightPath("tst3"), "tst3 is not cardinal straight");
        check(!nav::isCardinalStraightPath("arctan"), "arctan is not cardinal straight");

        const float qnan = std::numeric_limits<float>::quiet_NaN();
        const auto r_dir = nav::resolveCardinalRequest("-y", "", 0.8f, qnan, 0.28f);
        check(r_dir.active && r_dir.ok && r_dir.dir == nav::CardinalDir::NegY, "resolve dir=-y");
        checkNear(r_dir.distance_m, 0.8f, 1e-5f, "resolve dir=-y distance");

        const auto r_ax_dist = nav::resolveCardinalRequest("", "x", -1.5f, qnan, 0.28f);
        check(r_ax_dist.active && r_ax_dist.ok && r_ax_dist.dir == nav::CardinalDir::NegX,
              "resolve axis=x distance=-1.5 -> -x");
        checkNear(r_ax_dist.distance_m, 1.5f, 1e-5f, "resolve axis=x abs distance");

        const auto r_ax_stick = nav::resolveCardinalRequest("", "y", 1.0f, -35.0f, 0.28f);
        check(r_ax_stick.active && r_ax_stick.ok && r_ax_stick.dir == nav::CardinalDir::NegY,
              "resolve axis=y stick=-35 -> -y");

        const auto r_ax_spd = nav::resolveCardinalRequest("", "x", 1.0f, qnan, -0.28f);
        check(r_ax_spd.active && r_ax_spd.ok && r_ax_spd.dir == nav::CardinalDir::NegX,
              "resolve axis=x speed=-0.28 -> -x");

        check(!nav::resolveCardinalRequest("", "z", 1.0f, qnan, 0.28f).ok,
              "axis=z rejected in 2D closed-loop");
        check(!nav::resolveCardinalRequest("+x", "x", 1.0f, qnan, 0.28f).ok,
              "dir + axis together rejected");
        check(!nav::resolveCardinalRequest("", "x", -1.0f, -35.0f, 0.28f).ok,
              "double-negative distance+stick rejected");
        check(!nav::resolveCardinalRequest("+x", "", -1.0f, qnan, 0.28f).ok,
              "dir=+x with negative distance rejected");
    }
}

// ----------------------------------------------------------------------------
// 2. ActuatorMap (C1 / C3 / C5 / NaN / Ramp)
// ----------------------------------------------------------------------------
void testActuatorMap()
{
    std::printf("[2/5] ActuatorMap C1下限 / C3旋转 / C5方向扭曲量化 / NaN防护\n");

    // C5 矢量映射在任意斜向角保持方向无扭曲
    {
        nav::ActuatorConfig cfg;
        cfg.frame_delta_rad = 0.0f;
        cfg.min_move_stick = 30.0f;
        cfg.max_stick = 60.0f;
        cfg.vector_deadzone = true;

        const float angles_deg[] = {0.0f, 15.0f, 30.0f, 45.0f, 60.0f, 135.0f, -120.0f};
        for (float deg : angles_deg) {
            const float rad = deg * nav::kPi / 180.0f;
            const auto out = nav::mapWorldVelocity(0.28f * std::cos(rad),
                                                   0.28f * std::sin(rad),
                                                   0.0f, cfg);
            const float err = angleDiffDeg(out.dir_chassis_rad, rad);
            check(err < 0.05f, "vector_deadzone preserves direction");
            check(out.stick_mag >= 30.0f - 1e-3f && out.stick_mag <= 60.0f + 1e-3f,
                  "vector_deadzone stick within [30,60]");
        }
    }

    // 量化 C5：逐轴死区在斜向 15°/30° 下的方向扭曲（打印数据供报告参考）
    {
        const float d15 = nav::axisDeadzoneDistortionDeg(15.0f * nav::kPi / 180.0f, 0.28f);
        const float d30 = nav::axisDeadzoneDistortionDeg(30.0f * nav::kPi / 180.0f, 0.28f);
        const float d45 = nav::axisDeadzoneDistortionDeg(45.0f * nav::kPi / 180.0f, 0.28f);
        std::printf("  [C5 量化 @ 0.28 m/s] 逐轴死区方向扭曲: 15°→%.2f°, 30°→%.2f°, 45°→%.2f° (矢量映射=0.00°)\n",
                    d15, d30, d45);
        check(d15 > 5.0f, "C5 confirmed: per-axis deadzone distorts 15 deg > 5 deg");
        check(d45 < 0.05f, "C5 symmetry: per-axis distortion is 0 at 45 deg");
    }

    // C3 Δ 旋转：Δ=-90° 时，世界 +x 应映射到底盘 +y
    {
        nav::ActuatorConfig cfg;
        cfg.frame_delta_rad = -nav::kHalfPi;
        cfg.min_move_stick = 30.0f;
        cfg.max_stick = 60.0f;
        cfg.vector_deadzone = true;
        const auto out = nav::mapWorldVelocity(0.28f, 0.0f, 0.0f, cfg);
        checkNear(out.msg.x, 0.0f, 1e-3f, "delta=-90 world +x -> chassis x=0");
        check(out.msg.y > 35.0f, "delta=-90 world +x -> chassis y>35");
    }

    // C1 最低推力下限 & max_stick 限幅
    {
        nav::ActuatorConfig cfg;
        cfg.min_move_stick = 30.0f;
        cfg.max_stick = 60.0f;
        cfg.vector_deadzone = true;

        const auto low = nav::mapWorldVelocity(0.05f, 0.0f, 0.0f, cfg);
        check(low.clamped_min, "C1 low speed triggers min_move_stick");
        checkNear(low.stick_mag, 30.0f, 1e-3f, "C1 stick floored at 30");

        const auto hi = nav::mapWorldVelocity(1.5f, 2.0f, 0.0f, cfg);
        check(hi.clamped_max, "high speed triggers max_stick");
        checkNear(hi.stick_mag, 60.0f, 1e-3f, "stick capped at 60");
        checkNear(hi.msg.x / hi.msg.y, 1.5f / 2.0f, 1e-3f, "cap preserves direction ratio");
    }

    // NaN / Inf 防护
    {
        nav::ActuatorConfig cfg;
        const float qnan = std::numeric_limits<float>::quiet_NaN();
        const float inf = std::numeric_limits<float>::infinity();
        const auto r1 = nav::mapWorldVelocity(qnan, 0.2f, 0.0f, cfg);
        const auto r2 = nav::mapWorldVelocity(0.2f, inf, 0.0f, cfg);
        check(r1.rejected_nan && r1.msg.x == 0.0f && r1.msg.y == 0.0f, "NaN outputs zero frame");
        check(r2.rejected_nan && r2.msg.x == 0.0f && r2.msg.y == 0.0f, "Inf outputs zero frame");
    }

    // StickRamp 速率限制 + 直角转向保模长下限
    {
        nav::StickRamp ramp;
        radar_msg tgt = nav::zeroRadarMsg();
        tgt.y = 36.0f;
        const auto s1 = ramp.step(tgt, 0.1f, 120.0f, 30.0f);  // 起坡：一步最多 +12
        const auto s2 = ramp.step(tgt, 0.1f, 120.0f, 30.0f);
        const auto s3 = ramp.step(tgt, 0.1f, 120.0f, 30.0f);
        checkNear(s1.y, 12.0f, 1e-3f, "StickRamp step 1 = 12");
        checkNear(s2.y, 24.0f, 1e-3f, "StickRamp step 2 = 24");
        checkNear(s3.y, 36.0f, 1e-3f, "StickRamp step 3 = 36");

        // 行进中直角切向 (-36, 0)：中途模长不得掉到 30 以下
        radar_msg turn_tgt = nav::zeroRadarMsg();
        turn_tgt.x = -36.0f;
        for (int i = 0; i < 6; ++i) {
            const auto st = ramp.step(turn_tgt, 0.05f, 120.0f, 30.0f);
            check(std::hypot(st.x, st.y) >= 29.99f, "StickRamp 90-deg turn keeps stick >= 30");
        }
    }

    // chassis-jog 风格 stick/speed 换算与 60 软上限闸门（唯一真值源）
    {
        const float qnan = std::numeric_limits<float>::quiet_NaN();
        const auto s35 = nav::resolveSpeedAndStickCap(0.28f, 35.0f, 30.0f, 60.0f, false);
        check(s35.ok && s35.used_stick && !s35.warn_below_min_stick, "stick=35 valid");
        checkNear(s35.speed_mps, chassis_protocol::stick_to_world_vel(35.0f), 1e-5f,
                  "stick=35 uses SerialChassis truth source");

        // 低于死区 10.9 拒发
        check(!nav::resolveSpeedAndStickCap(0.28f, 10.0f, 30.0f, 60.0f, false).ok,
              "stick<=10.9 rejected");

        // 低于 C1 下限 30 但高于死区：允许并置 warn_below_min_stick
        const auto s25 = nav::resolveSpeedAndStickCap(0.28f, 25.0f, 30.0f, 60.0f, false);
        check(s25.ok && s25.warn_below_min_stick, "stick=25 warns below C1 min_stick=30");

        // 超过软上限 60：默认拒发，allow_full:=true 放行并自动抬高 effective_max_stick
        check(!nav::resolveSpeedAndStickCap(0.28f, 75.0f, 30.0f, 60.0f, false).ok,
              "stick=75 rejected without allow_full");
        const auto s75 = nav::resolveSpeedAndStickCap(0.28f, 75.0f, 30.0f, 60.0f, true);
        check(s75.ok && s75.effective_max_stick >= 74.99f, "stick=75 allowed with allow_full");

        // speed_mps 折算超 60 同样受软上限拦下
        check(!nav::resolveSpeedAndStickCap(0.80f, qnan, 30.0f, 60.0f, false).ok,
              "high speed_mps rejected without allow_full");
        check(nav::resolveSpeedAndStickCap(0.80f, qnan, 30.0f, 60.0f, true).ok,
              "high speed_mps allowed with allow_full");
    }
}

// ----------------------------------------------------------------------------
// 3. Tracker (FF+FB & PurePursuit)
// ----------------------------------------------------------------------------
void testTracker()
{
    std::printf("[3/5] Tracker FF+FB 纠偏 / C1 偏离中止 / PurePursuit 死锁回归\n");

    const std::vector<Location> line{{0.0f, 0.0f}, {0.0f, 2.0f}};
    nav::TrackerConfig cfg;
    cfg.law = nav::ControlLaw::FeedforwardFeedback;
    cfg.cruise_speed = 0.28f;
    cfg.abort_lat_err = 0.35f;
    cfg.k_lat = 1.5f;

    // 路径上：e_lat=0，方向应严格沿 +y
    {
        const auto out = nav::computeTracker({0.0f, 0.5f, 0.0f}, line, cfg);
        check(!out.arrived && !out.abort_offtrack, "on-path normal");
        checkNear(out.e_lat, 0.0f, 1e-4f, "on-path e_lat=0");
        checkNear(out.vx_w, 0.0f, 1e-4f, "on-path vx=0");
        checkNear(out.vy_w, 0.28f, 1e-4f, "on-path vy=0.28");
    }

    // 偏左（x = -0.15）：e_lat > 0，应向右侧(+x)纠偏
    {
        const auto out = nav::computeTracker({-0.15f, 0.5f, 0.0f}, line, cfg);
        check(out.e_lat > 0.14f, "left offset gives +e_lat");
        check(out.vx_w > 0.05f && out.vy_w > 0.10f, "left offset steers right (+x) while advancing");
        checkNear(std::hypot(out.vx_w, out.vy_w), 0.28f, 1e-3f, "C1 constant speed magnitude");
    }

    // 偏右（x = +0.15）：e_lat < 0，应向左侧(-x)纠偏
    {
        const auto out = nav::computeTracker({+0.15f, 0.5f, 0.0f}, line, cfg);
        check(out.e_lat < -0.14f, "right offset gives -e_lat");
        check(out.vx_w < -0.05f && out.vy_w > 0.10f, "right offset steers left (-x)");
    }

    // C1 偏离超限：必须 abort 停车，绝不降速
    {
        const auto out = nav::computeTracker({+0.40f, 0.5f, 0.0f}, line, cfg);
        check(out.abort_offtrack, "C1 offtrack > 0.35 triggers abort");
        checkNear(out.vx_w, 0.0f, 1e-5f, "abort vx=0");
        checkNear(out.vy_w, 0.0f, 1e-5f, "abort vy=0");
    }

    // 末端擦边收口：在 s=s_total 但距终点 0.20 m（> arrive_tol）时应朝终点走
    {
        const auto out = nav::computeTracker({+0.20f, 2.0f, 0.0f}, line, cfg);
        check(!out.arrived && !out.abort_offtrack, "near end outside tol still active");
        check(out.vx_w < -0.20f, "terminal blend steers directly toward goal");
    }

    // 死锁回归：docs/pure_pursuit_deadlock.md 的 4 点稀疏路径（1.9 m 长段无中间点）
    {
        const std::vector<Location> sparse{{0.0f, 0.1f}, {0.1f, 0.1f}, {0.3f, 0.1f}, {2.0f, 1.0f}};
        nav::TrackerConfig pp_cfg;
        pp_cfg.law = nav::ControlLaw::PurePursuit;
        pp_cfg.cruise_speed = 0.28f;
        pp_cfg.ld_min = 0.30f;
        pp_cfg.ld_k = 1.0f;
        pp_cfg.arrive_tol = 0.15f;
        pp_cfg.abort_lat_err = 0.50f;

        nav::TrackerState st{0.0f, 0.0f, 0.0f};
        float last_s = -1.0f;
        bool arrived = false;
        const float dt = 0.05f;
        for (int step = 0; step < 400; ++step) {
            const auto out = nav::computeTracker(st, sparse, pp_cfg, last_s);
            if (out.arrived) {
                arrived = true;
                break;
            }
            if (out.abort_offtrack) break;
            last_s = out.s;
            st.x += out.vx_w * dt;
            st.y += out.vy_w * dt;
        }
        check(arrived, "PurePursuit sparse 4-point deadlock regression arrives");
    }
}

// ----------------------------------------------------------------------------
// 4. Supervisor FSM
// ----------------------------------------------------------------------------
void testSupervisor()
{
    std::printf("[4/5] Supervisor FSM 正常到达 / 超时 / 偏离 / 急停\n");

    nav::SupervisorConfig cfg;
    cfg.precheck_timeout_s = 2.0f;
    cfg.ramp_duration_s = 0.3f;
    cfg.stop_hold_s = 0.3f;
    cfg.max_run_s = 10.0f;
    cfg.max_odom_age_ms = 300;

    // 正常全流程：PRECHECK -> RAMP -> TRACK -> ARRIVE -> STOP
    {
        nav::Supervisor sup(cfg);
        nav::SupervisorInput in;
        in.t_mono_s = 0.0;
        in.has_odom = false;
        auto d = sup.step(in);
        check(d.state == nav::FsmState::PRECHECK && !d.emit_motion, "FSM stays PRECHECK without odom");

        in.t_mono_s = 0.1;
        in.has_odom = true;
        in.odom_age_ms = 20;
        d = sup.step(in);
        check(d.state == nav::FsmState::RAMP && d.emit_motion, "FSM enters RAMP when odom ready");

        in.t_mono_s = 0.45;
        d = sup.step(in);
        check(d.state == nav::FsmState::TRACK && d.emit_motion && d.ramp_scale == 1.0f,
              "FSM enters TRACK after ramp_duration");

        in.t_mono_s = 2.0;
        in.track.arrived = true;
        d = sup.step(in);
        check(d.state == nav::FsmState::ARRIVE && !d.emit_motion && !d.finished,
              "FSM enters ARRIVE on arrival");

        in.t_mono_s = 2.35;
        d = sup.step(in);
        check(d.state == nav::FsmState::STOP && d.finished, "FSM enters STOP after stop_hold");
    }

    // odom 看门狗触发 ABORT
    {
        nav::Supervisor sup(cfg);
        nav::SupervisorInput in;
        in.t_mono_s = 0.0;
        in.has_odom = true;
        in.odom_age_ms = 20;
        (void)sup.step(in);  // -> RAMP
        in.t_mono_s = 0.4;
        (void)sup.step(in);  // -> TRACK
        in.t_mono_s = 1.0;
        in.odom_age_ms = 350;
        const auto d = sup.step(in);
        check(d.state == nav::FsmState::ABORT && !d.emit_motion && d.abort_reason == "odom_watchdog",
              "FSM aborts on odom watchdog");
    }

    // 偏离超限 & 外部急停
    {
        nav::Supervisor sup(cfg);
        nav::SupervisorInput in;
        in.t_mono_s = 0.0;
        in.has_odom = true;
        (void)sup.step(in);
        in.t_mono_s = 0.5;
        in.track.abort_offtrack = true;
        const auto d = sup.step(in);
        check(d.state == nav::FsmState::ABORT && d.abort_reason == "offtrack",
              "FSM aborts on offtrack");
    }
    {
        nav::Supervisor sup(cfg);
        nav::SupervisorInput in;
        in.t_mono_s = 0.0;
        in.has_odom = true;
        (void)sup.step(in);
        in.t_mono_s = 0.1;
        in.external_stop = true;
        const auto d = sup.step(in);
        check(d.state == nav::FsmState::ABORT && d.abort_reason == "external_stop",
              "FSM aborts on external stop");
    }
}

// ----------------------------------------------------------------------------
// 5. V1 真实执行器 SIL 扫描
// ----------------------------------------------------------------------------
struct SilScenario {
    const char* name;
    nav::ControlLaw law;
    bool use_arctan_ref;
    float delta_err_deg;     // Δ_real - Δ_used
    float odom_delay_ms;     // odom 传输/解算延迟
    float start_x_err;       // 起点横向偏置 (m)
    float start_y_err;       // 起点纵向偏置 (m)
    float deadtime_s;        // 从静止起步的死时间 (s)
    float start_thresh_stick;// 启动阈值 (stick)
};

struct SilResult {
    bool arrived {false};
    bool aborted {false};
    std::string abort_reason;
    float duration_s {0.0f};
    float end_err_m {0.0f};
    float lat_rms_m {0.0f};
    float lat_max_m {0.0f};
    float min_track_stick {999.0f};
};

// 确定性伪随机噪声（±1 cm 级），保证 CI 100% 可复现
float deterministicNoise(int tick, int salt)
{
    std::uint32_t h = static_cast<std::uint32_t>(tick * 73856093 ^ salt * 19349663);
    h ^= h >> 13;
    h *= 1274126177u;
    h ^= h >> 16;
    const float u = static_cast<float>(h & 0xFFFFu) / 65535.0f;  // [0, 1]
    return (u * 2.0f - 1.0f) * 0.008f;                           // ±8 mm
}

SilResult runSil(const SilScenario& sc)
{
    nav::ArctanPathSpec arctan_spec;
    const std::vector<Location> path = sc.use_arctan_ref
        ? arctan_spec.sampleToPolyline(0.02f)
        : nav::presetPath("tst3", 1.0f);

    nav::TrackerConfig tcfg;
    tcfg.law = sc.law;
    tcfg.cruise_speed = 0.28f;
    tcfg.arrive_tol = 0.15f;
    tcfg.abort_lat_err = 0.35f;
    tcfg.k_lat = 1.5f;
    tcfg.ld_min = 0.45f;
    tcfg.ld_k = 1.6f;

    nav::ActuatorConfig acfg;
    acfg.frame_delta_rad = -82.1f * nav::kPi / 180.0f;  // 模拟真实批次 Δ
    acfg.min_move_stick = 30.0f;
    acfg.max_stick = 60.0f;
    acfg.vector_deadzone = true;

    nav::SupervisorConfig scfg;
    scfg.ramp_duration_s = 0.3f;
    scfg.stop_hold_s = 0.3f;
    scfg.max_run_s = 30.0f;
    scfg.max_odom_age_ms = 300;

    nav::Supervisor sup(scfg);
    nav::StickRamp ramp;

    const float delta_real = acfg.frame_delta_rad + sc.delta_err_deg * nav::kPi / 180.0f;
    const float dt = 1.0f / 30.0f;   // 30 Hz 控制周期
    const int odom_div = 3;          // 10 Hz odom
    const int delay_ticks = std::max(0, static_cast<int>(std::lround(sc.odom_delay_ms / (dt * 1000.0f))));

    // 真实车体状态 + 延迟队列
    float true_x = sc.start_x_err;
    float true_y = sc.start_y_err;
    float vx_act = 0.0f;
    float vy_act = 0.0f;
    bool moving_state = false;
    float deadtime_acc = 0.0f;

    struct OdomSample {
        double t;
        float x;
        float y;
    };
    std::deque<OdomSample> odom_pipe;
    OdomSample last_odom{0.0, true_x, true_y};

    float last_s = -1.0f;
    double lat_sq_sum = 0.0;
    int lat_cnt = 0;

    SilResult res;

    for (int tick = 0; tick < 1000; ++tick) {
        const double t = tick * static_cast<double>(dt);

        // 10 Hz 产生带噪声的 odom 并入延迟管
        if (tick % odom_div == 0) {
            odom_pipe.push_back({
                t,
                true_x + deterministicNoise(tick, 1),
                true_y + deterministicNoise(tick, 2)
            });
        }
        while (!odom_pipe.empty() && (t - odom_pipe.front().t) >= delay_ticks * dt - 1e-5) {
            last_odom = odom_pipe.front();
            odom_pipe.pop_front();
        }

        const int64_t age_ms = static_cast<int64_t>((t - last_odom.t) * 1000.0);
        const nav::TrackerState st{last_odom.x, last_odom.y, 0.0f};
        const nav::TrackerOutput tout = nav::computeTracker(
            st, path, tcfg, last_s, sc.use_arctan_ref ? &arctan_spec : nullptr);

        nav::SupervisorInput sup_in;
        sup_in.t_mono_s = t;
        sup_in.has_odom = true;
        sup_in.odom_age_ms = age_ms;
        sup_in.link_ok = true;
        sup_in.track = tout;
        const nav::SupervisorDecision dec = sup.step(sup_in);

        radar_msg cmd = nav::zeroRadarMsg();
        if (dec.emit_motion) {
            last_s = tout.s;
            const auto act = nav::mapWorldVelocity(tout.vx_w, tout.vy_w, 0.0f, acfg);
            cmd = ramp.step(act.msg, dt, acfg.ramp_rate_stick_per_s, acfg.min_move_stick);
            if (dec.state == nav::FsmState::TRACK) {
                const float smag = std::hypot(cmd.x, cmd.y);
                res.min_track_stick = std::min(res.min_track_stick, smag);
            }
        } else {
            if (dec.state == nav::FsmState::ABORT) {
                ramp.reset();
                cmd = nav::zeroRadarMsg();
            } else {
                cmd = ramp.step(nav::zeroRadarMsg(), dt, acfg.ramp_rate_stick_per_s);
            }
        }

        // 记录真实位姿到参考路径的横向误差
        if (dec.state == nav::FsmState::TRACK) {
            const auto true_proj = nav::projectPolyline(true_x, true_y, path);
            const float ae = std::fabs(true_proj.e_lat);
            res.lat_max_m = std::max(res.lat_max_m, ae);
            lat_sq_sum += static_cast<double>(ae) * static_cast<double>(ae);
            ++lat_cnt;
        }

        if (dec.finished) {
            res.duration_s = static_cast<float>(t);
            res.arrived = dec.abort_reason.empty();
            res.aborted = !dec.abort_reason.empty();
            res.abort_reason = dec.abort_reason;
            break;
        }

        // --- 真实执行器模型（死时间 + 启动阈值 + 一阶惯性 + Δ_real 旋转）---
        const float smag = std::hypot(cmd.x, cmd.y);
        float target_vx_w = 0.0f;
        float target_vy_w = 0.0f;
        if (smag >= sc.start_thresh_stick) {
            if (!moving_state) {
                deadtime_acc += dt;
                if (deadtime_acc >= sc.deadtime_s) {
                    moving_state = true;
                }
            }
            if (moving_state) {
                const float speed = chassis_protocol::stick_to_world_vel(smag);
                const float vx_c = speed * (cmd.x / smag);
                const float vy_c = speed * (cmd.y / smag);
                // 底盘世界系 -> odom 世界系：旋转 +delta_real
                const float c = std::cos(delta_real);
                const float s = std::sin(delta_real);
                target_vx_w = c * vx_c - s * vy_c;
                target_vy_w = s * vx_c + c * vy_c;
            }
        } else {
            // 掉到启动阈值以下：车停并重置死时间（复现停-走极限环风险！）
            moving_state = false;
            deadtime_acc = 0.0f;
        }

        // 一阶响应（时间常数 0.12 s）
        const float alpha = dt / (0.12f + dt);
        vx_act += alpha * (target_vx_w - vx_act);
        vy_act += alpha * (target_vy_w - vy_act);
        true_x += vx_act * dt;
        true_y += vy_act * dt;
    }

    const Location& goal = path.back();
    res.end_err_m = std::hypot(true_x - goal.x, true_y - goal.y);
    res.lat_rms_m = (lat_cnt > 0) ? static_cast<float>(std::sqrt(lat_sq_sum / lat_cnt)) : 0.0f;
    return res;
}

void testSilSweep()
{
    std::printf("[5/5] V1 真实执行器 SIL 参数扫描（1.4s 死时间 / 阈值28 / 10Hz+延迟+噪声）\n");
    std::printf("  %-32s | 到达 |  时长  | 末距cm | RMS cm | MAX cm | minStick\n", "场景");
    std::printf("  ---------------------------------+------+--------+--------+--------+--------+---------\n");

    const SilScenario cases[] = {
        {"FF+FB(arctan) 标称 Δ=0 d=100ms",     nav::ControlLaw::FeedforwardFeedback, true,   0.0f, 100.0f,  0.00f, 0.00f, 1.4f, 28.0f},
        {"FF+FB(arctan) Δ=+5° d=100ms",        nav::ControlLaw::FeedforwardFeedback, true,  +5.0f, 100.0f,  0.00f, 0.00f, 1.4f, 28.0f},
        {"FF+FB(arctan) Δ=-5° d=150ms",        nav::ControlLaw::FeedforwardFeedback, true,  -5.0f, 150.0f,  0.00f, 0.00f, 1.4f, 28.0f},
        {"FF+FB(arctan) Δ=+10° d=100ms",       nav::ControlLaw::FeedforwardFeedback, true, +10.0f, 100.0f,  0.00f, 0.00f, 1.4f, 28.0f},
        {"FF+FB(arctan) Δ=-10° d=100ms",       nav::ControlLaw::FeedforwardFeedback, true, -10.0f, 100.0f,  0.00f, 0.00f, 1.4f, 28.0f},
        {"FF+FB(arctan) 起点偏+10cm",          nav::ControlLaw::FeedforwardFeedback, true,   0.0f, 100.0f, +0.10f, 0.00f, 1.4f, 28.0f},
        {"FF+FB(tst3折线) Δ=+5° d=100ms",      nav::ControlLaw::FeedforwardFeedback, false, +5.0f, 100.0f,  0.00f, 0.00f, 1.4f, 28.0f},
        {"PP(tst3折线) 标称 Δ=0 d=100ms",      nav::ControlLaw::PurePursuit,         false,  0.0f, 100.0f,  0.00f, 0.00f, 1.4f, 28.0f},
        {"PP(tst3折线) Δ=+5° d=150ms",         nav::ControlLaw::PurePursuit,         false, +5.0f, 150.0f,  0.00f, 0.00f, 1.4f, 28.0f},
        {"PP(tst3折线) 起点偏-10cm",           nav::ControlLaw::PurePursuit,         false,  0.0f, 100.0f, -0.10f, 0.00f, 1.4f, 28.0f},
    };

    for (const auto& sc : cases) {
        const SilResult r = runSil(sc);
        std::printf("  %-32s | %-4s | %5.2fs | %6.1f | %6.1f | %6.1f | %7.1f%s\n",
                    sc.name,
                    r.arrived ? "YES" : "NO",
                    r.duration_s,
                    r.end_err_m * 100.0f,
                    r.lat_rms_m * 100.0f,
                    r.lat_max_m * 100.0f,
                    r.min_track_stick,
                    r.aborted ? ("  [ABORT:" + r.abort_reason + "]").c_str() : "");

        check(r.arrived, sc.name, "SIL arrived");
        check(r.end_err_m <= 0.15f, sc.name, "SIL end_err <= 15 cm");
        check(r.min_track_stick >= 29.9f, sc.name, "SIL C1 min_track_stick >= 30");
        // 标称及 ±5° 场景验收更严（对标计划 V1 判据）
        if (std::fabs(sc.delta_err_deg) <= 5.0f && std::fabs(sc.start_x_err) < 1e-3f && sc.use_arctan_ref) {
            check(r.lat_rms_m <= 0.06f, sc.name, "SIL lat_rms <= 6 cm");
            check(r.lat_max_m <= 0.15f, sc.name, "SIL lat_max <= 15 cm");
        }
    }
}

void testCardinalFourDirSil()
{
    std::printf("[6/6] V1 四方向闭环真实执行器 SIL（+y → -y → +x → -x 相对起点连续往返）\n");
    std::printf("  %-24s | 到达 |  时长  | 末距cm | RMS cm | MAX cm | minStick\n", "方向段");
    std::printf("  -------------------------+------+--------+--------+--------+--------+---------\n");

    const struct {
        const char* label;
        nav::CardinalDir dir;
        float dist_m;
        float delta_err_deg;
    } legs[] = {
        {"1) +y 1.0m (Δ=+5°)", nav::CardinalDir::PosY, 1.0f, +5.0f},
        {"2) -y 1.0m (Δ=-5°)", nav::CardinalDir::NegY, 1.0f, -5.0f},
        {"3) +x 1.0m (Δ=+5°)", nav::CardinalDir::PosX, 1.0f, +5.0f},
        {"4) -x 1.0m (Δ=-5°)", nav::CardinalDir::NegX, 1.0f, -5.0f},
    };

    float robot_x = 0.0f;
    float robot_y = 0.0f;
    const float dt = 1.0f / 30.0f;
    const int odom_div = 3;
    const int delay_ticks = 3;  // 100 ms @ 30 Hz

    for (const auto& leg : legs) {
        // 相对当前首帧位置平移路径（模拟 Gps_node relative_start:=true）
        const auto base = nav::straightPath(leg.dir, leg.dist_m, 0.25f);
        const auto path = nav::translatePath(base, robot_x, robot_y);

        nav::TrackerConfig tcfg;
        tcfg.law = nav::ControlLaw::FeedforwardFeedback;
        tcfg.cruise_speed = 0.28f;
        tcfg.arrive_tol = 0.15f;
        tcfg.abort_lat_err = 0.35f;
        tcfg.k_lat = 1.5f;

        nav::ActuatorConfig acfg;
        acfg.frame_delta_rad = -82.1f * nav::kPi / 180.0f;
        acfg.min_move_stick = 30.0f;
        acfg.max_stick = 60.0f;
        acfg.vector_deadzone = true;

        nav::SupervisorConfig scfg;
        scfg.ramp_duration_s = 0.3f;
        scfg.stop_hold_s = 0.3f;
        scfg.max_run_s = 20.0f;
        scfg.max_odom_age_ms = 300;

        nav::Supervisor sup(scfg);
        nav::StickRamp ramp;

        const float delta_real = acfg.frame_delta_rad + leg.delta_err_deg * nav::kPi / 180.0f;
        float vx_act = 0.0f;
        float vy_act = 0.0f;
        bool moving = false;
        float deadtime_acc = 0.0f;

        struct OdomSample { double t; float x; float y; };
        std::deque<OdomSample> pipe;
        OdomSample last_odom{0.0, robot_x, robot_y};

        float last_s = -1.0f;
        float min_track_stick = 999.0f;
        float lat_max = 0.0f;
        double lat_sq = 0.0;
        int lat_cnt = 0;
        bool arrived = false;
        float dur_s = 0.0f;
        std::string abort_reason;

        for (int tick = 0; tick < 800; ++tick) {
            const double t = tick * static_cast<double>(dt);
            if (tick % odom_div == 0) {
                pipe.push_back({t, robot_x + deterministicNoise(tick, 3),
                                robot_y + deterministicNoise(tick, 4)});
            }
            while (!pipe.empty() && (t - pipe.front().t) >= delay_ticks * dt - 1e-5) {
                last_odom = pipe.front();
                pipe.pop_front();
            }

            const int64_t age_ms = static_cast<int64_t>((t - last_odom.t) * 1000.0);
            const nav::TrackerState st{last_odom.x, last_odom.y, 0.0f};
            const nav::TrackerOutput tout = nav::computeTracker(st, path, tcfg, last_s);

            nav::SupervisorInput sin;
            sin.t_mono_s = t;
            sin.has_odom = true;
            sin.odom_age_ms = age_ms;
            sin.link_ok = true;
            sin.track = tout;
            const nav::SupervisorDecision dec = sup.step(sin);

            radar_msg cmd = nav::zeroRadarMsg();
            if (dec.emit_motion) {
                last_s = tout.s;
                const auto act = nav::mapWorldVelocity(tout.vx_w, tout.vy_w, 0.0f, acfg);
                cmd = ramp.step(act.msg, dt, acfg.ramp_rate_stick_per_s, acfg.min_move_stick);
                if (dec.state == nav::FsmState::TRACK) {
                    min_track_stick = std::min(min_track_stick, std::hypot(cmd.x, cmd.y));
                }
            } else if (dec.state == nav::FsmState::ABORT) {
                ramp.reset();
            } else {
                cmd = ramp.step(nav::zeroRadarMsg(), dt, acfg.ramp_rate_stick_per_s);
            }

            if (dec.state == nav::FsmState::TRACK) {
                const auto p = nav::projectPolyline(robot_x, robot_y, path);
                const float ae = std::fabs(p.e_lat);
                lat_max = std::max(lat_max, ae);
                lat_sq += static_cast<double>(ae) * static_cast<double>(ae);
                ++lat_cnt;
            }

            if (dec.finished) {
                dur_s = static_cast<float>(t);
                arrived = dec.abort_reason.empty();
                abort_reason = dec.abort_reason;
                break;
            }

            const float smag = std::hypot(cmd.x, cmd.y);
            float tvx = 0.0f, tvy = 0.0f;
            if (smag >= 28.0f) {
                if (!moving) {
                    deadtime_acc += dt;
                    if (deadtime_acc >= 1.4f) moving = true;
                }
                if (moving) {
                    const float spd = chassis_protocol::stick_to_world_vel(smag);
                    const float vxc = spd * (cmd.x / smag);
                    const float vyc = spd * (cmd.y / smag);
                    const float c = std::cos(delta_real), s = std::sin(delta_real);
                    tvx = c * vxc - s * vyc;
                    tvy = s * vxc + c * vyc;
                }
            } else {
                moving = false;
                deadtime_acc = 0.0f;
            }
            const float alpha = dt / (0.12f + dt);
            vx_act += alpha * (tvx - vx_act);
            vy_act += alpha * (tvy - vy_act);
            robot_x += vx_act * dt;
            robot_y += vy_act * dt;
        }

        const float end_err = std::hypot(robot_x - path.back().x, robot_y - path.back().y);
        const float lat_rms = (lat_cnt > 0) ? static_cast<float>(std::sqrt(lat_sq / lat_cnt)) : 0.0f;
        std::printf("  %-24s | %-4s | %5.2fs | %6.1f | %6.1f | %6.1f | %7.1f%s\n",
                    leg.label, arrived ? "YES" : "NO", dur_s,
                    end_err * 100.0f, lat_rms * 100.0f, lat_max * 100.0f, min_track_stick,
                    abort_reason.empty() ? "" : ("  [ABORT:" + abort_reason + "]").c_str());

        check(arrived, leg.label, "cardinal SIL arrived");
        check(end_err <= 0.15f, leg.label, "cardinal SIL end_err <= 15 cm");
        check(lat_rms <= 0.06f, leg.label, "cardinal SIL lat_rms <= 6 cm");
        check(min_track_stick >= 29.9f, leg.label, "cardinal SIL C1 min_track_stick >= 30");
    }

    // 四方向往返后应回到原点附近
    const float return_err = std::hypot(robot_x, robot_y);
    std::printf("  [四方向往返闭环落点] (%.3f, %.3f), 距原点 %.1f cm\n",
                robot_x, robot_y, return_err * 100.0f);
    check(return_err <= 0.25f, "4-dir round-trip returns near origin");
}

}  // namespace

int main()
{
    testPathLib();
    testActuatorMap();
    testTracker();
    testSupervisor();
    testSilSweep();
    testCardinalFourDirSil();

    std::printf("\n============================================================\n");
    std::printf("closed_loop L0+V1: %d/%d passed (%d failed)\n",
                g_pass, g_pass + g_fail, g_fail);
    std::printf("============================================================\n");
    return (g_fail == 0) ? 0 : 1;
}
