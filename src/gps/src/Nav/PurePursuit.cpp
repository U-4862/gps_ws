#include "PurePursuit.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
constexpr float kEps = 1e-6f;
constexpr float kArriveTol = 0.15f;   // computeOmega 没有 arrive_tol 参数，沿用默认值
}

// PurePursuit.cpp
// Command PurePursuit::compute(const State& s, const std::vector<Location>& path,
//                              float v, float arrive_tol) const
// {
//     Command out;
//     if (path.empty()) { out.arrived = true;return out; }

//     if (path.size() == 1 ) {};

//     const Lookahead la = findLookahead( s, path ,computeLd(v));

//     la.s_target = std::min(la.s_proj + Ld, la.s_total);
//     
//     if(!la.valid ){out.arrived= true; return out;}

//     out.lateral_err = la.lateral_err;

//     if(la.dist_goal < arrive_tol && (la.s_total - la.s_proj) < arrive_tol){
//         out.arrived = true;
//         return out;
//     }


//     // 1. 最近点 + 横向偏差
//     float min_dist = std::numeric_limits<float>::infinity(); 

//     std::size_t nearest = 0;
//     for (std::size_t i = 0; i < path.size(); ++i)/*从前向后遍历*/ { 
//         const float d = std::hypot(path[i].x - s.x, path[i].y - s.y);//这里算的是distance 绝对距离 
        
//         if (d < min_dist) { min_dist = d; nearest = i; }
//     }

//     out.lateral_err = min_dist;

//     // 2. 到达判断（终点 + 容差），放在算速度之前
//     if (nearest == path.size() - 1 && min_dist < arrive_tol) {
//         out.arrived = true;
//         return out;                     // msg 全零 = 停车帧
//     }

//     3. 前瞻点
//     const float Ld = std::max(Ld_min_, k_ * v);
//     Location target = path.back();
//     for (std::size_t i = nearest; i < path.size(); ++i) {
//         if (std::hypot(path[i].x - s.x, path[i].y - s.y) >= Ld) { target = path[i]; break; }
//     }


//     // 4. 车体系
//     const float dx = target.x - s.x, dy = target.y - s.y;
//     const float lx =  dx * std::cos(s.theta) + dy * std::sin(s.theta);
//     const float ly = -dx * std::sin(s.theta) + dy * std::cos(s.theta);

//     const float Ld_act = std::hypot(lx, ly);
//     if (Ld_act < 1e-3f) return out;     // 退化，保持零帧

//     // 5. 全向轮：速度矢量指向前瞻点（不是 ω！ 输出 vx , vy )
//     out.msg.x = chassis_protocol::world_vel_to_stick(v * lx / Ld_act);
//     out.msg.y = chassis_protocol::world_vel_to_stick(v * ly / Ld_act);
//     out.msg.z = 0.0f;


//     return out;
// }

PurePursuit::Lookahead PurePursuit::findLookahead(const State& s,
                                                  const std::vector<Location>& path,
                                                  float Ld) const
{
    Lookahead la;
    if (path.empty()) return la;

    la.s_total = polylineLength(path);
    la.dist_goal = std::hypot(s.x - path.back().x, s.y - path.back().y);

    std::size_t seg = 0;
    float t = 0.0f, lateral = 0.0f;

    // 单点路径 / 所有段都退化：没有弧长可言，直接朝最后一个点走
    if (path.size() == 1 || !projectOnPolyline(s, path, seg, t, lateral)) {
        la.target = path.back();
        la.s_proj = 0.0f;
        la.s_target = 0.0f;
        la.lateral_err = la.dist_goal;
        la.valid = true;
        return la;
    }

    float s_proj = 0.0f;
    for (std::size_t i = 0; i < seg; ++i) {
        s_proj += segmentLength(path[i], path[i + 1]);
    }
    s_proj += t * segmentLength(path[seg], path[seg + 1]);

    la.s_proj = std::min(s_proj, la.s_total);
    la.lateral_err = lateral;
    // 只许往前看：s_target >= s_proj，且不越过终点
    la.s_target = std::min(la.s_proj + Ld, la.s_total);
    la.target = insertPoint(path, la.s_target);
    la.valid = true;
    return la;
}


Location PurePursuit::insertPoint(const std::vector<Location>& path, float s)
{
    if (path.empty()) return {};
    if (path.size() == 1 || s <= 0.0f) return path.front();

    float acc = 0.0f;
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const float len = segmentLength(path[i], path[i + 1]);
        if (len < kEps) continue;
        if (acc + len >= s) {
            const float tt = std::clamp((s - acc) / len, 0.0f, 1.0f);
            return {path[i].x + tt * (path[i + 1].x - path[i].x),
                    path[i].y + tt * (path[i + 1].y - path[i].y)};
        }
        acc += len;
    }
    return path.back();
}

float PurePursuit::segmentLength(const Location& a, const Location& b)
{
    return std::hypot(b.x - a.x, b.y - a.y);
}

float PurePursuit::polylineLength(const std::vector<Location>& path)
{
    float total = 0.0f;
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        total += segmentLength(path[i], path[i + 1]);
    }
    return total;
}


bool PurePursuit::projectOnPolyline(const State& s, const std::vector<Location>& path,
                                    std::size_t& seg, float& t, float& lateral)
{
    float best = std::numeric_limits<float>::infinity();
    bool found = false;

    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const float ax = path[i].x, ay = path[i].y;
        const float dx = path[i + 1].x - ax, dy = path[i + 1].y - ay;
        const float l2 = dx * dx + dy * dy;
        if (l2 < kEps) continue;                     // 重复点，跳过

        float tt = ((s.x - ax) * dx + (s.y - ay) * dy) / l2;
        tt = std::clamp(tt, 0.0f, 1.0f);             // 夹在线段内
        const float qx = ax + tt * dx, qy = ay + tt * dy;
        const float d = std::hypot(s.x - qx, s.y - qy);

        if (d < best) {
            best = d;
            seg = i;
            t = tt;
            lateral = d;
            found = true;
        }
    }
    return found;
}

float PurePursuit::computeLd( float v) const {
    return std::clamp( k_ * std::fabs(v), Ld_min_ ,Ld_max_);
}

// 已删除 bodyFrame()（2026-12-05）。它用 State::theta（车的朝向）把目标方向转进
// 车体系，但 State::theta 记录的是 odom 的绝对朝向，不是「两个世界系之间的固定夹角
// Δ」。compute() 现在直接输出 odom 世界系下的方向向量，坐标系旋转统一由
// chassis_protocol::make_world_velocity_msg(..., frame_delta_) 承担一次。
// 恢复这个函数会让旋转被扣两次，不要加回来。

Command PurePursuit::compute(const State& s, const std::vector<Location>& path,
                             float v, float arrive_tol) const
{
    Command out;
    if (path.empty()) {
        out.arrived = true;
        return out;
    }

    const Lookahead la = findLookahead(s, path, computeLd(v));
    if (!la.valid) {
        out.arrived = true;
        return out;
    }
    out.lateral_err = la.lateral_err;

    // 到达：既在终点附近，也确实走到了路径末尾（防止从旁边擦过就停车）
    if (la.dist_goal < arrive_tol && (la.s_total - la.s_proj) < arrive_tol) {
        out.arrived = true;
        return out;                          // msg 全零 = 停车帧
    }

    // 世界系方向向量（odom 坐标）
    const float dx = la.target.x - s.x;
    const float dy = la.target.y - s.y;
    const float L  = std::hypot(dx, dy);
    if (L < 1e-3f) return out;               // 退化：保持零帧

    // 直接用世界系单位向量乘以速度，经 make_world_velocity_msg 旋转到底盘系。
    // 旧版先 bodyFrame（−theta）再发出，底盘再应用 Δ，等于旋转扣了两次。
    // 现在 PurePursuit 只在纯导航层（odom 系）工作，frame_delta_ 由外部注入。
    // delta 的两部分：装配偏角（常量）+ 机头偏航（可选，逐帧变）。
    const float delta = frame_delta_ + (delta_follows_yaw_ ? s.theta : 0.0f);
    out.msg = chassis_protocol::make_world_velocity_msg(
        v * dx / L, v * dy / L, 0.0f, delta);
    return out;
}












/* 废弃的实现 */
float PurePursuit::computeOmega(const State& state,
                                const std::vector<Location>& path,
                                float v) const
{
    if (path.empty()) {
        return 0.0f;
    }

    const float x = state.x;
    const float y = state.y;
    const float theta = state.theta;

    // 1. 找到路径上离车最近的点
    float min_dist = std::numeric_limits<float>::infinity();
    

    std::size_t nearest_idx = 0;
    for (std::size_t i = 0; i < path.size(); ++i) {
        const float d = std::hypot(path[i].x - x, path[i].y - y); //这里算的是distance 距离

        if (d < min_dist) //验证是否小于0.3 
        { 
            min_dist = d;
            nearest_idx = i;
        }
    }

    
    const float Ld = std::max(Ld_min_, k_ * v); // 当Ld正比于v时 这一步防御是防止v 与 Ld 同时趋近于零

    Location target = path.back();
    /* 
        2. 从最近点往前搜索，找到距离 >= Ld 的前瞻点
        默认用终点
        vector.back() 方法 取最后一个元素
    */

    for (std::size_t i = nearest_idx; i < path.size(); ++i) {
        const float d = std::hypot(path[i].x - x, path[i].y - y);
        if (d >= Ld) {
            target = path[i];
            break;
        }
    }

    // 3. 把前瞻点转换到车体坐标系
    const float dx = target.x - x;
    const float dy = target.y - y;
    const float local_x =  dx * std::cos(theta) + dy * std::sin(theta);
    const float local_y = -dx * std::sin(theta) + dy * std::cos(theta);


    // 4. 算曲率和角速度
    const float Ld_actual = std::hypot(local_x, local_y);
    if (Ld_actual < 0.01f) {
        return 0.0f;
    }
    const float curvature = 2.0f * local_y / (Ld_actual * Ld_actual);
    const float omega = v * curvature;

    return omega;

    
}



