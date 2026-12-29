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
#include <cctype>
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
        }
            t_lo = std::clamp((s_lo - seg_start) / seg_len, 0.0f, 1.0f);
            t_hi = std::clamp((s_hi - seg_start) / seg_len, 0.0f, 1.0f);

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

/// 整体平移路径（用于相对首帧 /Odometry 锚定起点，实现原地四方向连续往返）
inline std::vector<Location> translatePath(const std::vector<Location>& path,
                                           float dx, float dy)
{
    if (path.empty() || !std::isfinite(dx) || !std::isfinite(dy)) {
        return path;
    }
    std::vector<Location> out;
    out.reserve(path.size());
    for (const auto& p : path) {
        out.push_back({p.x + dx, p.y + dy});
    }
    return out;
}

/// 围绕原点 (0,0) 逆时针旋转路径点列 (rad)
inline std::vector<Location> rotatePath(const std::vector<Location>& path, float rad)
{
    if (path.empty() || !std::isfinite(rad) || std::fabs(rad) < 1e-6f) {
        return path;
    }
    const float c = std::cos(rad);
    const float s = std::sin(rad);
    std::vector<Location> out;
    out.reserve(path.size());
    for (const auto& pt : path) {
        out.push_back({c * pt.x - s * pt.y, s * pt.x + c * pt.y});
    }
    return out;
}

/// 2D 平动四方向（与 chassis-jog x/y 正负轴口径对应）
enum class CardinalDir {
    PosX,
    NegX,
    PosY,
    NegY
};

inline const char* cardinalDirName(CardinalDir dir)
{
    switch (dir) {
        case CardinalDir::PosX: return "+x";
        case CardinalDir::NegX: return "-x";
        case CardinalDir::PosY: return "+y";
        case CardinalDir::NegY: return "-y";
    }
    return "+x";
}

inline void cardinalUnitVec(CardinalDir dir, float& ux, float& uy)
{
    switch (dir) {
        case CardinalDir::PosX: ux =  1.0f; uy =  0.0f; return;
        case CardinalDir::NegX: ux = -1.0f; uy =  0.0f; return;
        case CardinalDir::PosY: ux =  0.0f; uy =  1.0f; return;
        case CardinalDir::NegY: ux =  0.0f; uy = -1.0f; return;
    }
    ux = 1.0f;
    uy = 0.0f;
}

inline bool parseCardinalDir(std::string_view token, CardinalDir& out)
{
    std::string s;
    s.reserve(token.size());
    for (unsigned char c : token) {
        if (!std::isspace(c)) {
            s.push_back(static_cast<char>(std::tolower(c)));
        }
    }
    if (s == "+x" || s == "x+" || s == "px" || s == "pos_x" ||
        s == "straight_px" || s == "straight_+x" || s == "straight_x") {
        out = CardinalDir::PosX;
        return true;
    }
    if (s == "-x" || s == "x-" || s == "nx" || s == "neg_x" ||
        s == "straight_nx" || s == "straight_-x") {
        out = CardinalDir::NegX;
        return true;
    }
    if (s == "+y" || s == "y+" || s == "py" || s == "pos_y" ||
        s == "straight_py" || s == "straight_+y" || s == "straight_y") {
        out = CardinalDir::PosY;
        return true;
    }
    if (s == "-y" || s == "y-" || s == "ny" || s == "neg_y" ||
        s == "straight_ny" || s == "straight_-y") {
        out = CardinalDir::NegY;
        return true;
    }
    return false;
}

inline bool isCardinalStraightPath(std::string_view name)
{
    CardinalDir dummy {};
    return parseCardinalDir(name, dummy);
}

/// 生成从 (0,0) 出发的单轴直线参考路径（distance_m > 0）
inline std::vector<Location> straightPath(CardinalDir dir, float distance_m,
                                          float step_m = 0.25f)
{
    if (!std::isfinite(distance_m) || distance_m <= 1e-4f) {
        return {};
    }
    float ux = 0.0f;
    float uy = 0.0f;
    cardinalUnitVec(dir, ux, uy);

    const float step = std::max(0.05f, std::isfinite(step_m) ? step_m : 0.25f);
    const int segs = std::max(2, static_cast<int>(std::ceil(distance_m / step)));
    std::vector<Location> pts;
    pts.reserve(static_cast<std::size_t>(segs) + 1);
    for (int i = 0; i <= segs; ++i) {
        const float d = distance_m * static_cast<float>(i) / static_cast<float>(segs);
        pts.push_back({ux * d, uy * d});
    }
    return pts;
}

/// 解析 chassis-jog 风格的 dir / axis + distance + stick 符号，确定四方向与正距离
struct CardinalRequestResult {
    bool active {false};      // true=使用四方向直线参数；false=走原 path 预设
    bool ok {true};
    CardinalDir dir {CardinalDir::PosX};
    float distance_m {0.0f};
    std::string error;
};

inline CardinalRequestResult resolveCardinalRequest(std::string_view dir_param,
                                                    std::string_view axis_param,
                                                    float distance_m,
                                                    float stick_opt,
                                                    float speed_mps_opt = 0.0f)
{
    CardinalRequestResult res;
    if (dir_param.empty() && axis_param.empty()) {
        return res;
    }
    res.active = true;

    if (!std::isfinite(distance_m) || std::fabs(distance_m) <= 1e-4f) {
        res.ok = false;
        res.error = "distance 必须为非零有限数 (m)";
        return res;
    }

    const bool stick_given = std::isfinite(stick_opt);
    const bool stick_neg = stick_given && (stick_opt < 0.0f);
    const bool speed_neg = !stick_given && std::isfinite(speed_mps_opt) && (speed_mps_opt < 0.0f);

    if (!dir_param.empty()) {
        if (!axis_param.empty()) {
            res.ok = false;
            res.error = "dir 与 axis 不能同时指定，请二选一";
            return res;
        }
        if (!parseCardinalDir(dir_param, res.dir)) {
            res.ok = false;
            res.error = "未知 dir（可选: +x | -x | +y | -y | px | nx | py | ny）";
            return res;
        }
        if (distance_m < 0.0f || stick_neg || speed_neg) {
            res.ok = false;
            res.error = "已显式指定 dir 时，distance/stick/speed 必须为正数（避免符号歧义）";
            return res;
        }
        res.distance_m = distance_m;
        return res;
    }

    // axis 模式（对标 chassis-jog --axis x|y，符号由 distance、stick 或 speed 之一提供）
    std::string ax;
    for (unsigned char c : axis_param) {
        if (!std::isspace(c)) {
            ax.push_back(static_cast<char>(std::tolower(c)));
        }
    }
    if (ax == "z") {
        res.ok = false;
        res.error = "闭环路径跟踪仅支持 2D 平动四方向（axis:=x 或 y），不支持 z 自转";
        return res;
    }
    if (ax != "x" && ax != "y") {
        res.ok = false;
        res.error = "未知 axis（可选: x | y）";
        return res;
    }
    const int neg_count = (distance_m < 0.0f ? 1 : 0) + (stick_neg ? 1 : 0) + (speed_neg ? 1 : 0);
    if (neg_count > 1) {
        res.ok = false;
        res.error = "distance 与 stick/speed 不能同时为负（方向歧义，请仅在一处给负号）";
        return res;
    }
    const bool neg = (neg_count == 1);
    if (ax == "x") {
        res.dir = neg ? CardinalDir::NegX : CardinalDir::PosX;
    } else {
        res.dir = neg ? CardinalDir::NegY : CardinalDir::PosY;
    }
    res.distance_m = std::fabs(distance_m);
    return res;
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
    if (name == "arctan_rev") {
        ArctanPathSpec spec;
        spec.scale = scale;
        spec.phi0 = -kHalfPi;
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
    CardinalDir card_dir {};
    if (parseCardinalDir(name, card_dir)) {
        const float dist = (std::isfinite(scale) && scale > 1e-4f) ? scale : 1.0f;
        return straightPath(card_dir, dist, 0.25f);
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

/// 预设路径解析结果（单一真相源：折线点列 + 可选解析 arctan 曲线规格）
struct ResolvedPath {
    std::vector<Location> points;
    bool use_arctan_spec {false};
    ArctanPathSpec arctan_spec {};
};

/// 解析命名路径（支持 scale 缩放与附加旋转 yaw_deg）
inline ResolvedPath resolvePathPreset(const std::string& name,
                                      float scale = 1.0f,
                                      float yaw_deg = 0.0f)
{
    ResolvedPath out;
    const float yaw_rad = std::isfinite(yaw_deg) ? (yaw_deg * kPi / 180.0f) : 0.0f;
    if (name == "arctan" || name == "tst4" || name == "arctan_rev") {
        out.use_arctan_spec = true;
        out.arctan_spec.scale = scale;
        const float base_phi0 = (name == "arctan_rev") ? -kHalfPi : kHalfPi;
        out.arctan_spec.phi0 = wrapAngle(base_phi0 + yaw_rad);
        out.points = out.arctan_spec.sampleToPolyline(0.02f);
        return out;
    }
    out.points = rotatePath(presetPath(name, scale), yaw_rad);
    return out;
}

}  // namespace nav
