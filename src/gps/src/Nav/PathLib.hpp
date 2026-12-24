#pragma once
// 测试用例库（tst 分支用）：多条测试路径并存，靠名字索引。
//
// 这里只放「数据」：路径点 + 该用例的巡航线速度 / 到达容差。
// 不含 PurePursuit、不含串口、不写 main —— 谁跑、跑哪条、发到哪个口，
// 由 Gps_node.cpp 自己决定（那是你的练手区，本文件不碰）。
//
// 用法（Gps_node.cpp 里典型四行）：
//
//   const tst::Case* c = tst::find("p1");          // 选哪条
//   if (!c) { /* 报错退出 */ }
//   PurePursuit pp(c->Ld_min, c->k);               // 用例自己的前瞻参数
//   Command cmd = pp.compute(state, *c->path, c->v, c->tol);
//
// 想加用例：下面加一条 path_xxx，再在 kCases 里加一行。

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

#include "Map/map.h"

namespace tst {

// ---------------------------------------------------------------- 路径数据
// 全部是文件作用域常量，编译期就固定；不要在 main 里二次拼接。

// 原 tst_path_1：斜向约 1.5m，混合 x/y
inline const std::vector<Location> path_slanted{
    {0.0f, 0.1f},
    {0.1f, 0.2f},
    {0.2f, 0.4f},
    {0.4f, 0.6f},
    {1.4f, 1.0f},
};

// 正前方 2m 直线：只走 x 通道，用来单独验证 Vx 方向/比例
inline const std::vector<Location> path_straight_x{
    {0.0f, 0.0f},
    {0.5f, 0.0f},
    {1.0f, 0.0f},
    {1.5f, 0.0f},
    {2.0f, 0.0f},
};

// 带横向偏移：路径斜着偏 -y，验证 Vy 纠偏（lateral_err 是否回落）
inline const std::vector<Location> path_offset_y{
    {0.0f, 0.0f},
    {0.8f, -0.3f},
    {1.6f, -0.6f},
};

// 1m 直角折线（口字形但不闭合）：验证换向与终点判定。
// 注意别写成首尾同点 —— 现在的到达判据是 nearest == 最后一个点，
// 闭合路径回到起点时 nearest 会是第 0 点，永远判不到达。
inline const std::vector<Location> path_square{
    {0.0f, 0.0f},
    {1.0f, 0.0f},
    {1.0f, 1.0f},
    {0.0f, 1.0f},
};

// ---------------------------------------------------------------- 用例表

/// 一条测试用例：名字 + 路径 + 该用例自己的运行参数
struct Case {
    std::string_view name;              // 命令行/参数里用这个选
    const std::vector<Location>* path;  // 指向上面某条静态路径
    float v;                            // 巡航线速度 (m/s)
    float tol;                          // 到达容差 (m)
    float Ld_min;                       // 最小前瞻距离 (m)
    float k;                            // Ld = max(Ld_min, k * v)
};

inline const std::array<Case, 4> kCases{{
    // name        path              v      tol    Ld_min  k
    {"p1",       &path_slanted,    0.15f, 0.15f, 1.0f,  1.0f},  // 原基线
    {"straight", &path_straight_x, 0.15f, 0.15f, 0.5f,  1.0f},  // 短前瞻，贴线走
    {"offset",   &path_offset_y,   0.12f, 0.15f, 0.5f,  1.5f},  // 前瞻放大，纠偏更平缓
    {"square",   &path_square,     0.12f, 0.10f, 0.6f,  1.0f},
}};

/// 按名字查用例；找不到返回 nullptr（调用方负责报错，不要在这里 exit）
inline const Case* find(std::string_view name)
{
    for (const auto& c : kCases) {
        if (c.name == name) return &c;
    }
    return nullptr;
}

}  // namespace tst

// ============================================================================
// 闭环路径参考纯函数（供 Tracker.hpp 与 Gps_node.cpp 复用）
// ============================================================================
namespace nav {

inline constexpr float kPi = 3.14159265358979323846f;
inline constexpr float kHalfPi = 1.57079632679489661923f;

/// 角度归一化到 (-pi, pi]；输入非有限数返回 0
inline float wrapAngle(float a)
{
    if (!std::isfinite(a)) {
        return 0.0f;
    }
    a = std::fmod(a + kPi, 2.0f * kPi);
    if (a <= 0.0f) {
        a += 2.0f * kPi;
    }
    return a - kPi;
}

inline float segmentLength(const Location& a, const Location& b)
{
    return std::hypot(b.x - a.x, b.y - a.y);
}

inline float polylineLength(const std::vector<Location>& path)
{
    float total = 0.0f;
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        total += segmentLength(path[i], path[i + 1]);
    }
    return total;
}

/// 按弧长 s 在折线上线性插值取点，可选输出该段切向角 (rad)
inline Location samplePolyline(const std::vector<Location>& path, float s,
                               float* out_tangent_phi = nullptr)
{
    if (path.empty()) {
        if (out_tangent_phi != nullptr) *out_tangent_phi = 0.0f;
        return {};
    }
    if (path.size() == 1) {
        if (out_tangent_phi != nullptr) *out_tangent_phi = 0.0f;
        return path.front();
    }

    const float s_clamped = std::max(0.0f, s);
    float acc = 0.0f;
    float last_valid_phi = 0.0f;

    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const float dx = path[i + 1].x - path[i].x;
        const float dy = path[i + 1].y - path[i].y;
        const float len = std::hypot(dx, dy);
        if (len < 1e-6f) {
            continue;
        }
        last_valid_phi = std::atan2(dy, dx);
        if (acc + len >= s_clamped) {
            const float t = std::clamp((s_clamped - acc) / len, 0.0f, 1.0f);
            if (out_tangent_phi != nullptr) {
                *out_tangent_phi = last_valid_phi;
            }
            return {path[i].x + t * dx, path[i].y + t * dy};
        }
        acc += len;
    }

    if (out_tangent_phi != nullptr) {
        *out_tangent_phi = last_valid_phi;
    }
    return path.back();
}

struct PathProjection {
    float s {0.0f};            // 投影弧长 (m)
    float s_total {0.0f};      // 路径总长 (m)
    float e_lat {0.0f};        // 有符号横向误差 (m)：路径切向左侧为正，右侧为负
    float phi_ref {0.0f};      // 投影点切向角 (rad)
    Location closest {};       // 投影点坐标
    float dist_goal {0.0f};    // 到终点的欧氏距离 (m)
    std::size_t seg_idx {0};
    bool valid {false};
};

/**
 * @brief 点 (x, y) 到折线的正交投影
 *
 * 若 s_lo >= 0 且 s_hi > s_lo，则只在弧长区间 [s_lo, s_hi] 内搜索投影，
 * 防止拐角或接近段出现弧长回跳；默认全路径投影。
 */
inline PathProjection projectPolyline(float x, float y,
                                      const std::vector<Location>& path,
                                      float s_lo = -1.0f,
                                      float s_hi = -1.0f)
{
    PathProjection out;
    if (path.empty() || !std::isfinite(x) || !std::isfinite(y)) {
        return out;
    }

    out.s_total = polylineLength(path);
    out.dist_goal = std::hypot(x - path.back().x, y - path.back().y);

    if (path.size() == 1) {
        out.closest = path.front();
        out.e_lat = out.dist_goal;
        out.valid = true;
        return out;
    }

    const bool use_win = (s_lo >= 0.0f && s_hi > s_lo);
    float acc = 0.0f;
    float best_d = std::numeric_limits<float>::infinity();

    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const float ax = path[i].x;
        const float ay = path[i].y;
        const float dx = path[i + 1].x - ax;
        const float dy = path[i + 1].y - ay;
        const float l2 = dx * dx + dy * dy;
        if (l2 < 1e-12f) {
            continue;
        }
        const float seg_len = std::sqrt(l2);
        const float seg_start = acc;
        const float seg_end = acc + seg_len;
        acc = seg_end;

        float t_lo = 0.0f;
        float t_hi = 1.0f;
        if (use_win) {
            if (seg_end < s_lo || seg_start > s_hi) {
                continue;
            }
            t_lo = std::clamp((s_lo - seg_start) / seg_len, 0.0f, 1.0f);
            t_hi = std::clamp((s_hi - seg_start) / seg_len, 0.0f, 1.0f);
        }

        const float t_raw = ((x - ax) * dx + (y - ay) * dy) / l2;
        const float t = std::clamp(t_raw, t_lo, t_hi);
        const float qx = ax + t * dx;
        const float qy = ay + t * dy;
        const float d = std::hypot(x - qx, y - qy);

        // 拐点处相邻两段同距时优先选后续段，避免切向滞后；best_d 严格取 min 防止多段漂移
        if (!out.valid || d <= best_d + 1e-6f) {
            best_d = out.valid ? std::min(best_d, d) : d;
            const float tx = dx / seg_len;
            const float ty = dy / seg_len;
            out.s = std::min(seg_start + t * seg_len, out.s_total);
            out.e_lat = tx * (y - qy) - ty * (x - qx);
            out.phi_ref = std::atan2(dy, dx);
            out.closest = {qx, qy};
            out.seg_idx = i;
            out.valid = true;
        }
    }

    if (!out.valid) {
        // 全部线段退化或窗口落空：兜底指向终点
        out.closest = path.back();
        out.e_lat = out.dist_goal;
        out.valid = true;
    }
    return out;
}

/// 围绕起点对路径做等比缩放（例如 scale=0.65 适配实测净空）
inline std::vector<Location> scalePath(const std::vector<Location>& path, float scale)
{
    if (path.empty() || !std::isfinite(scale) || std::fabs(scale - 1.0f) < 1e-5f) {
        return path;
    }
    const Location origin = path.front();
    std::vector<Location> out;
    out.reserve(path.size());
    for (const auto& p : path) {
        out.push_back({
            origin.x + (p.x - origin.x) * scale,
            origin.y + (p.y - origin.y) * scale
        });
    }
    return out;
}

/**
 * @brief 已验证的 tst_path_4 arctan 光滑转角参考曲线
 *
 * 与 Gps_node.cpp test_path_4() 保持严格同源：
 *   φ(s) = 90° + 90°·[F(s − s1; w1) − F(s − s2; w2)]
 *   F(u; w) = 0.5 + atan(u / w) / π
 */
struct ArctanPathSpec {
    float s1 {1.0077f};
    float w1 {0.0347f};
    float s2 {2.2737f};
    float w2 {0.0414f};
    float s_end {2.666f};
    float phi0 {kHalfPi};
    float dphi {kHalfPi};
    float scale {1.0f};

    float totalLength() const { return s_end * scale; }

    float phiAt(float s) const
    {
        const float sc = (scale > 1e-4f) ? scale : 1.0f;
        const auto F = [](float u, float w) {
            return 0.5f + std::atan(u / w) / kPi;
        };
        return phi0 + dphi * (F(s - s1 * sc, w1 * sc) - F(s - s2 * sc, w2 * sc));
    }

    /// 用中点法（RK2）按弧长 ds 从 (0,0) 积分生成折线参考点列
    std::vector<Location> sampleToPolyline(float ds = 0.02f) const
    {
        const float step_nom = std::max(0.005f, ds);
        const float total = totalLength();
        std::vector<Location> pts;
        pts.reserve(static_cast<std::size_t>(total / step_nom) + 2);

        float x = 0.0f;
        float y = 0.0f;
        float s = 0.0f;
        pts.push_back({x, y});

        while (s < total - 1e-5f) {
            const float step = std::min(step_nom, total - s);
            const float phi_mid = phiAt(s + 0.5f * step);
            x += step * std::cos(phi_mid);
            y += step * std::sin(phi_mid);
            s += step;
            pts.push_back({x, y});
        }
        return pts;
    }
};

/// 预设参考路径表（odom 相对坐标，起点 (0,0)）
inline std::vector<Location> presetPath(const std::string& name, float scale = 1.0f)
{
    if (name == "tst3" || name == "tst_path_3_odom") {
        const std::vector<Location> base{
            { 0.00f, 0.00f},
            { 0.00f, 0.65f},
            { 0.00f, 1.10f},
            {-0.45f, 1.10f},
            {-1.00f, 1.10f},
            {-1.40f, 1.10f},
            {-1.40f, 1.55f}
        };
        return scalePath(base, scale);
    }
    if (name == "arctan" || name == "tst4") {
        ArctanPathSpec spec;
        spec.scale = scale;
        return spec.sampleToPolyline(0.02f);
    }
    if (name == "straight_y") {
        const std::vector<Location> base{
            {0.0f, 0.0f},
            {0.0f, 0.5f},
            {0.0f, 1.0f}
        };
        return scalePath(base, scale);
    }
    if (name == "l_turn") {
        const std::vector<Location> base{
            { 0.0f, 0.0f},
            { 0.0f, 0.4f},
            { 0.0f, 0.8f},
            {-0.4f, 0.8f},
            {-0.8f, 0.8f}
        };
        return scalePath(base, scale);
    }
    if (const tst::Case* c = tst::find(name)) {
        return scalePath(*c->path, scale);
    }
    return {};
}

}  // namespace nav
