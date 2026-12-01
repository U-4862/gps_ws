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

#include <array>
#include <cstddef>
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
