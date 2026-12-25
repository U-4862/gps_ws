// ============================================================================
// test_xbox_logic.cpp —— XboxLogic 纯逻辑 + 30 字节底盘帧编码 L0 单元测试
//
// 不依赖 ROS 运行时、不碰串口、不需要真实手柄，由 scripts/test-xbox.sh 编译运行。
// ============================================================================

#include "XboxController/XboxLogic.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

void check(bool cond, const char* name)
{
    if (cond) {
        ++g_pass;
    } else {
        ++g_fail;
        std::printf("  FAIL  %s\n", name);
    }
}

void checkNear(float got, float want, float tol, const char* name)
{
    const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
    if (ok) {
        ++g_pass;
    } else {
        ++g_fail;
        std::printf("  FAIL  %-44s got=%8.4f want=%8.4f tol=%.4f\n",
                    name, got, want, tol);
    }
}

std::vector<float> restAxes()
{
    // 本机实测：LT/RT 静止值为 +1.0
    return {0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
}

std::vector<int32_t> restButtons()
{
    return std::vector<int32_t>(xbox::kBtnCount, 0);
}

constexpr int64_t ms(int64_t v) { return v * 1'000'000LL; }

void testDeadzoneAndTrigger()
{
    std::printf("[1/5] 死区线性重映射 & RT 扳机归一化\n");

    checkNear(xbox::applyDeadzone(0.0f, 0.12f), 0.0f, 1e-6f, "deadzone zero");
    checkNear(xbox::applyDeadzone(0.12f, 0.12f), 0.0f, 1e-6f, "deadzone exact boundary +");
    checkNear(xbox::applyDeadzone(-0.12f, 0.12f), 0.0f, 1e-6f, "deadzone exact boundary -");
    checkNear(xbox::applyDeadzone(1.0f, 0.12f), 1.0f, 1e-6f, "deadzone full +1");
    checkNear(xbox::applyDeadzone(-1.0f, 0.12f), -1.0f, 1e-6f, "deadzone full -1");
    checkNear(xbox::applyDeadzone(0.56f, 0.12f), 0.5f, 1e-5f, "deadzone midpoint linear");
    checkNear(xbox::applyDeadzone(std::numeric_limits<float>::quiet_NaN(), 0.12f),
              0.0f, 1e-6f, "deadzone NaN -> 0");
    checkNear(xbox::applyDeadzone(std::numeric_limits<float>::infinity(), 0.12f),
              0.0f, 1e-6f, "deadzone Inf -> 0");

    // 本机实测 RT：静止 +1.0 -> 0，半按 0.0 -> 0.5，按到底 -1.0 -> 1.0
    checkNear(xbox::normalizeTrigger(1.0f, true), 0.0f, 1e-6f, "RT rest (+1.0) -> 0.0");
    checkNear(xbox::normalizeTrigger(0.0f, true), 0.5f, 1e-6f, "RT half (0.0) -> 0.5");
    checkNear(xbox::normalizeTrigger(-1.0f, true), 1.0f, 1e-6f, "RT full (-1.0) -> 1.0");
    checkNear(xbox::normalizeTrigger(std::numeric_limits<float>::quiet_NaN(), true),
              0.0f, 1e-6f, "RT NaN -> 0.0");
    // 反向驱动模式
    checkNear(xbox::normalizeTrigger(-1.0f, false), 0.0f, 1e-6f, "RT alt rest (-1.0) -> 0.0");
    checkNear(xbox::normalizeTrigger(1.0f, false), 1.0f, 1e-6f, "RT alt full (+1.0) -> 1.0");
}

void testEnableEstopPriority()
{
    std::printf("[2/5] A 键上升沿切换 & B 键急停优先\n");

    xbox::XboxConfig cfg;
    cfg.ramp_rate = 0.0f;  // 关闭斜坡便于检查瞬时值
    xbox::XboxControllerLogic logic(cfg);

    // 初始未收到 /joy
    auto out = logic.step(ms(100), 0.05f);
    check(!out.enabled && out.stale, "initial no joy -> disabled & stale");
    checkNear(out.msg.x, 0.0f, 1e-6f, "initial x == 0");

    // 收到静止帧，默认仍未使能
    auto ax = restAxes();
    auto bt = restButtons();
    ax[xbox::kAxisLX] = -1.0f;
    check(logic.onJoy(ax, bt, ms(100)) == xbox::XboxEvent::None, "rest frame no event");
    out = logic.step(ms(120), 0.05f);
    check(!out.enabled && !out.stale, "disabled even when stick deflected");
    checkNear(out.msg.x, 0.0f, 1e-6f, "disabled x == 0");

    // A 键按下上升沿 -> 使能 ON
    bt[xbox::kBtnA] = 1;
    check(logic.onJoy(ax, bt, ms(150)) == xbox::XboxEvent::Enabled, "A rising -> Enabled");
    // 长按 A 不重复触发
    check(logic.onJoy(ax, bt, ms(170)) == xbox::XboxEvent::None, "A held -> no re-trigger");
    out = logic.step(ms(180), 0.05f);
    check(out.enabled, "enabled after A press");
    // LX = -1.0, sign_x = -1.0, max_stick = 60 -> +60
    checkNear(out.msg.x, 60.0f, 1e-4f, "LX=-1 with sign_x=-1 -> +60");

    // 释放 A 后再按一次 -> 使能 OFF
    bt[xbox::kBtnA] = 0;
    check(logic.onJoy(ax, bt, ms(200)) == xbox::XboxEvent::None, "A release -> None");
    bt[xbox::kBtnA] = 1;
    check(logic.onJoy(ax, bt, ms(220)) == xbox::XboxEvent::Disabled, "A second rising -> Disabled");
    out = logic.step(ms(240), 0.05f);
    check(!out.enabled, "disabled after second A");
    checkNear(out.msg.x, 0.0f, 1e-6f, "disabled zeros output");

    // 重新使能，再同时按 A 和 B -> B 急停优先
    bt[xbox::kBtnA] = 0;
    logic.onJoy(ax, bt, ms(260));
    bt[xbox::kBtnA] = 1;
    logic.onJoy(ax, bt, ms(280));
    bt[xbox::kBtnA] = 0;
    logic.onJoy(ax, bt, ms(300));
    bt[xbox::kBtnA] = 1;
    bt[xbox::kBtnB] = 1;
    check(logic.onJoy(ax, bt, ms(320)) == xbox::XboxEvent::EmergencyStop,
          "A+B simultaneous rising -> B estop wins");
    out = logic.step(ms(340), 0.05f);
    check(!out.enabled, "estop clears enabled");
    checkNear(out.msg.x, 0.0f, 1e-6f, "estop zeros x");
}

void testBoostClampAndRamp()
{
    std::printf("[3/5] RT 提速、±150 满量程硬限幅与斜率限制\n");

    // RT 满按 ×1.8 & ±150 硬限幅
    {
        xbox::XboxConfig cfg;
        cfg.max_stick = 100.0f;
        cfg.boost_gain = 0.8f;  // 100 * 1.8 = 180 -> 应钳位到 150
        cfg.ramp_rate = 0.0f;
        xbox::XboxControllerLogic logic(cfg);

        auto ax = restAxes();
        auto bt = restButtons();
        bt[xbox::kBtnA] = 1;
        logic.onJoy(ax, bt, ms(100));

        bt[xbox::kBtnA] = 0;
        ax[xbox::kAxisLX] = -1.0f;  // * (-1) => +
        ax[xbox::kAxisLY] = 1.0f;   // * (-1) => -
        ax[xbox::kAxisRX] = -0.5f;  // after dz(0.12): -(0.38/0.88) * (-1)
        ax[xbox::kAxisRT] = -1.0f;  // RT 按到底 => boost 1.8
        logic.onJoy(ax, bt, ms(120));

        const auto out = logic.step(ms(140), 0.05f);
        checkNear(out.msg.x, 150.0f, 1e-4f, "boosted x clamped to +150");
        checkNear(out.msg.y, -150.0f, 1e-4f, "boosted y clamped to -150");
        const float want_z = ((0.5f - 0.12f) / (1.0f - 0.12f)) * 100.0f * 1.8f;
        checkNear(out.msg.z, want_z, 1e-3f, "boosted z matches deadzone*100*1.8");
    }

    // 斜坡限幅：300/s 在 dt=0.05s 每步最多变化 15 stick
    {
        xbox::XboxConfig cfg;
        cfg.max_stick = 60.0f;
        cfg.ramp_rate = 300.0f;
        xbox::XboxControllerLogic logic(cfg);

        auto ax = restAxes();
        auto bt = restButtons();
        bt[xbox::kBtnA] = 1;
        ax[xbox::kAxisLX] = -1.0f;  // target = +60
        logic.onJoy(ax, bt, ms(100));

        const auto s1 = logic.step(ms(150), 0.05f);
        const auto s2 = logic.step(ms(200), 0.05f);
        const auto s3 = logic.step(ms(250), 0.05f);
        const auto s4 = logic.step(ms(300), 0.05f);
        const auto s5 = logic.step(ms(350), 0.05f);
        checkNear(s1.msg.x, 15.0f, 1e-4f, "ramp step 1 -> 15");
        checkNear(s2.msg.x, 30.0f, 1e-4f, "ramp step 2 -> 30");
        checkNear(s3.msg.x, 45.0f, 1e-4f, "ramp step 3 -> 45");
        checkNear(s4.msg.x, 60.0f, 1e-4f, "ramp step 4 -> 60");
        checkNear(s5.msg.x, 60.0f, 1e-4f, "ramp step 5 holds 60");
    }
}

void testWatchdogAndResilience()
{
    std::printf("[4/5] 500 ms 断流保护、重连防蹿车与短数组/NaN 防御\n");

    xbox::XboxConfig cfg;
    cfg.timeout_ms = 500;
    cfg.ramp_rate = 0.0f;
    xbox::XboxControllerLogic logic(cfg);

    auto ax = restAxes();
    auto bt = restButtons();
    bt[xbox::kBtnA] = 1;
    ax[xbox::kAxisLX] = -1.0f;
    logic.onJoy(ax, bt, ms(1000));

    // 499 ms 未超时
    auto out = logic.step(ms(1499), 0.05f);
    check(out.enabled && !out.stale, "499ms not stale");
    checkNear(out.msg.x, 60.0f, 1e-4f, "499ms still outputs 60");

    // 501 ms 超时 -> 停车 + WatchdogTimeout
    out = logic.step(ms(1501), 0.05f);
    check(!out.enabled && out.stale, "501ms stale & disabled");
    check(out.event == xbox::XboxEvent::WatchdogTimeout, "501ms emits WatchdogTimeout");
    checkNear(out.msg.x, 0.0f, 1e-6f, "501ms zeros x");

    // 断线重连（未按 A）-> 必须保持未使能，防止摇杆偏置直接蹿车
    bt[xbox::kBtnA] = 0;
    logic.onJoy(ax, bt, ms(2000));
    out = logic.step(ms(2020), 0.05f);
    check(!out.enabled && !out.stale, "reconnect stays disabled until A pressed");
    checkNear(out.msg.x, 0.0f, 1e-6f, "reconnect x remains 0");

    // 短数组（不含 RT）不得误触发半程 boost；NaN 轴不得污染输出
    std::vector<float> short_axes = {-1.0f, std::numeric_limits<float>::quiet_NaN()};
    std::vector<int32_t> short_btns = {1};  // 仅包含 A 键
    check(logic.onJoy(short_axes, short_btns, ms(2100)) == xbox::XboxEvent::Enabled,
          "short arrays safe & A enables");
    out = logic.step(ms(2120), 0.05f);
    checkNear(out.msg.x, 60.0f, 1e-4f, "missing RT defaults to rest (no boost)");
    checkNear(out.msg.y, 0.0f, 1e-6f, "NaN LY sanitized to 0");
    checkNear(out.msg.z, 0.0f, 1e-6f, "missing RX defaults to 0");
}

void testProtocolEncodeRoundTrip()
{
    std::printf("[5/5] 30 字节底盘帧编码与校验和\n");

    xbox::XboxConfig cfg;
    cfg.ramp_rate = 0.0f;
    xbox::XboxControllerLogic logic(cfg);

    auto ax = restAxes();
    auto bt = restButtons();
    bt[xbox::kBtnA] = 1;
    ax[xbox::kAxisLX] = -1.0f;
    ax[xbox::kAxisLY] = 1.0f;
    logic.onJoy(ax, bt, ms(100));

    const auto out = logic.step(ms(120), 0.05f);
    const auto frame = chassis_protocol::encode(out.msg);

    check(frame.size() == chassis_protocol::kRadarFrameLen, "frame length == 30");
    check(frame[0] == chassis_protocol::kRadarFrameHead, "frame head == 0xFF");
    check(frame[29] == chassis_protocol::kRadarFrameTail, "frame tail == 0xFE");
    check(chassis_protocol::is_valid_frame(frame), "encoded frame passes checksum");
    check(frame[25] == 0 && frame[26] == 0 && frame[27] == 0, "flags stay zero");
}

}  // namespace

int main()
{
    testDeadzoneAndTrigger();
    testEnableEstopPriority();
    testBoostClampAndRamp();
    testWatchdogAndResilience();
    testProtocolEncodeRoundTrip();

    std::printf("\nSummary: %d/%d passed (%d failed)\n",
                g_pass, g_pass + g_fail, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
