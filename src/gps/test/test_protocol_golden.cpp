// L0 协议金标准测试：不碰串口、不碰 ROS、不需要 colcon。
// 真值来源：Docs/xcom_测试报文.txt 第四节的 8 组报文 + 协议字段表。
//
// 构建运行：scripts/test-protocol.sh
// 判定：退出码 0 才通过。

#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <limits>

#include "Chassis/SerialChassis.hpp"

namespace {

int g_fail = 0;
int g_total = 0;

void report(bool ok, const char* name, const char* detail = "")
{
    ++g_total;
    if (!ok) ++g_fail;
    std::printf("%s  %-42s %s\n", ok ? "PASS" : "FAIL", name, detail);
}

// 逐字节比对，失败时打印两边十六进制
void expect_frame(const char* name, const radar_msg& m, const std::uint8_t* want)
{
    const auto f = chassis_protocol::encode(m);
    const bool ok = std::memcmp(f.data(), want, f.size()) == 0;
    char detail[256] = {0};
    if (!ok) {
        std::size_t p = 0;
        p += std::snprintf(detail + p, sizeof(detail) - p, "got ");
        for (auto b : f) p += std::snprintf(detail + p, sizeof(detail) - p, "%02X", b);
        p += std::snprintf(detail + p, sizeof(detail) - p, " want ");
        for (std::size_t i = 0; i < f.size(); ++i)
            p += std::snprintf(detail + p, sizeof(detail) - p, "%02X", want[i]);
    }
    report(ok, name, detail);
}

}  // namespace

int main()
{
    // ---------------- 1. 文档金标准 8 帧 ----------------
    // 1) 停车
    const std::uint8_t g1[30] = {
        0xFF, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0, 0x00, 0xFE};
    // 2) 世界 +X 满速  vx=+150
    const std::uint8_t g2[30] = {
        0xFF, 0x00,0x00,0x16,0x43, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0, 0x59, 0xFE};
    // 3) 世界 -X 满速  vx=-150
    const std::uint8_t g3[30] = {
        0xFF, 0x00,0x00,0x16,0xC3, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0, 0xD9, 0xFE};
    // 4) 世界 +Y 满速  vy=+150
    const std::uint8_t g4[30] = {
        0xFF, 0,0,0,0, 0x00,0x00,0x16,0x43, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0, 0x59, 0xFE};
    // 5) 世界 -Y 满速  vy=-150
    const std::uint8_t g5[30] = {
        0xFF, 0,0,0,0, 0x00,0x00,0x16,0xC3, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0, 0xD9, 0xFE};
    // 6) 原地左转  wz=+100
    const std::uint8_t g6[30] = {
        0xFF, 0,0,0,0, 0,0,0,0, 0x00,0x00,0xC8,0x42, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0, 0x0A, 0xFE};
    // 7) 原地右转  wz=-100
    const std::uint8_t g7[30] = {
        0xFF, 0,0,0,0, 0,0,0,0, 0x00,0x00,0xC8,0xC2, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0, 0x8A, 0xFE};
    // 8) 慢速 +X  vx=+50
    const std::uint8_t g8[30] = {
        0xFF, 0x00,0x00,0x48,0x42, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0, 0x8A, 0xFE};

    {
        radar_msg m{};
        expect_frame("golden 1  stop (all zero)", m, g1);
        m = radar_msg{}; m.x =  150.0f; expect_frame("golden 2  vx=+150", m, g2);
        m = radar_msg{}; m.x = -150.0f; expect_frame("golden 3  vx=-150", m, g3);
        m = radar_msg{}; m.y =  150.0f; expect_frame("golden 4  vy=+150", m, g4);
        m = radar_msg{}; m.y = -150.0f; expect_frame("golden 5  vy=-150", m, g5);
        m = radar_msg{}; m.z =  100.0f; expect_frame("golden 6  wz=+100", m, g6);
        m = radar_msg{}; m.z = -100.0f; expect_frame("golden 7  wz=-100", m, g7);
        m = radar_msg{}; m.x =   50.0f; expect_frame("golden 8  vx=+50", m, g8);
    }

    // ---------------- 2. 帧头/帧尾/长度 ----------------
    {
        const auto f = chassis_protocol::encode(radar_msg{});
        report(f.size() == 30, "frame length == 30");
        report(f[0] == 0xFF, "head [0] == 0xFF");
        report(f[29] == 0xFE, "tail [29] == 0xFE");
        report(f[28] == chassis_protocol::check_sum_of(f),
               "checksum field == recomputed Σ[1..27]");
    }

    // ---------------- 3. 标志位映射：协议序 route/transmit/error ----------------
    {
        for (int route = 0; route < 2; ++route)
        for (int block = 0; block < 2; ++block)
        for (int err   = 0; err   < 2; ++err) {
            radar_msg m{};
            m.route_flag = static_cast<std::uint8_t>(route);
            m.transmit_block_flag = static_cast<std::uint8_t>(block);
            m.error_flag = static_cast<std::uint8_t>(err);
            const auto f = chassis_protocol::encode(m);
            const bool ok = f[25] == route && f[26] == block && f[27] == err;
            char name[96];
            std::snprintf(name, sizeof(name),
                          "flag map route=%d block=%d err=%d", route, block, err);
            report(ok, name);
        }
    }

    // ---------------- 4. 校验和覆盖范围与进位 ----------------
    {
        // [0] 与 [29] 不参与校验：改帧头帧尾不应影响 check_sum_of
        auto f = chassis_protocol::encode(radar_msg{});
        const auto before = chassis_protocol::check_sum_of(f);
        f[0] = 0x00; f[29] = 0x00;
        report(chassis_protocol::check_sum_of(f) == before,
               "checksum ignores head/tail bytes");

        // 逐字节 +1 全置 0xFF：Σ[1..27] = 27*255 = 6885 → 低 8 位 = 6885 & 0xFF = 0xE5
        chassis_protocol::Frame all_ff;
        all_ff.fill(0xFF);
        report(chassis_protocol::check_sum_of(all_ff) == static_cast<std::uint8_t>(27 * 255),
               "checksum wraps modulo 256");

        // 单字节翻转必须改变校验
        auto g = chassis_protocol::encode(radar_msg{});
        const auto c0 = g[28];
        g[10] ^= 0x01;
        report(g[28] == c0 && chassis_protocol::check_sum_of(g) != c0,
               "single-byte flip is detectable");
    }

    // ---------------- 5. 小端浮点：位模式 ----------------
    {
        // 1.0f = 0x3F800000 → 小端 00 00 80 3F
        radar_msg m{}; m.x = 1.0f;
        const auto f = chassis_protocol::encode(m);
        report(f[1] == 0x00 && f[2] == 0x00 && f[3] == 0x80 && f[4] == 0x3F,
               "float 1.0f encoded little-endian at [1..4]");

        // 负零：-0.0f 位模式 0x80000000，语义上等价 0，字节上必须是 00 00 00 80
        radar_msg z{}; z.x = -0.0f;
        const auto fz = chassis_protocol::encode(z);
        report(fz[1] == 0x00 && fz[2] == 0x00 && fz[3] == 0x00 && fz[4] == 0x80,
               "negative zero keeps sign bit (documented behaviour)");
    }

    // ---------------- 6. 结构体大小：禁止 memcpy 直发的静态保证 ----------------
    {
        // 已知坑：结构体 32 字节 ≠ 帧 30 字节。这里把事实钉死，
        // 谁哪天加了字段改了布局，测试立刻炸。
        report(sizeof(radar_msg) == 32, "sizeof(radar_msg) == 32 (not the 30-byte wire frame)");
        report(sizeof(radar_msg) != chassis_protocol::kRadarFrameLen,
               "struct size != wire size (memcpy would be a bug)");
    }

    // ---------------- 7. 量纲换算 ----------------
    {
        const float stick = chassis_protocol::world_vel_to_stick(0.197f);
        const float back  = chassis_protocol::stick_to_world_vel(stick);

        // 往返一致
        report(std::fabs(back - 0.197f) < 1e-5f, "stick<->mps round trip");
        // 但绝对比例与实测不符：实测 25 stick = 0.197 m/s ↔ 126.9 stick/(m/s)，
        // chassis_protocol 给的是 40 stick/(m/s)，差 3.17 倍。
        // 这条现在是 FAIL —— 它就是要暴露的缺陷，不是测试写错。
        const bool matches_measured = std::fabs(stick - 25.0f) < 0.2f;
        char detail[128];
        std::snprintf(detail, sizeof(detail),
                      "got %.2f stick, measured hardware says 25.0 (ratio %.1fx)",
                      stick, 25.0f / stick);
        report(matches_measured, "world_vel_to_stick matches measured 126.9 stick/(m/s)", detail);
    }

    // ---------------- 8. 编码幂等 / 无隐藏状态 ----------------
    {
        radar_msg m{};
        m.x = 33.0f; m.z = -7.0f; m.route_flag = 1;
        const auto a = chassis_protocol::encode(m);
        const auto b = chassis_protocol::encode(m);
        report(a == b, "encode is pure (same input -> same bytes)");
    }

    std::printf("\n%d/%d passed, %d failed\n", g_total - g_fail, g_total, g_fail);
    return g_fail == 0 ? 0 : 1;
}
