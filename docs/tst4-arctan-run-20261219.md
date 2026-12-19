# tst_path_4 arctan 开环实车结果（2026-12-19）

> **结论**：用户确认本轮路线测试成功（原话「这一次 路线成功」）。这是 TST_PATH_4（arctan 连续转角开环）首次通过。
> **证据等级**：用户口述；本轮未落盘 odom / 发送帧 / 日志文件，是否有车体旋转用户未说明。

## 当时代码状态

- 实现：`src/gps/src/Gps_node.cpp` 的 `test_path_4(SerialChassis& chassis)`（约 L151），开关 `TST_PATH_4 1` / `TST_PATH_3 0`。
- 开环，不读 odom；30 Hz，STICK 35，0.3 s 起坡到满量，之后按时间推进弧长
  `s = max(0, t − START_DELAY) × V`，`V = 0.28 m/s`，`START_DELAY = 1.4 s`；
  方向 `φ(s) = 90° + 90°·[F(s;s1,w1) − F(s;s2,w2)]`，`F(u;w) = 0.5 + atan(u/w)/π`。
- 拟合参数（位置残差 RMS 9.0 mm / max 20.3 mm，来源 2026-12-13 tst3 仿真 odom）：
  s1=1.0077 m、w1=0.0347 m、s2=2.2737 m、w2=0.0414 m、S_END=2.666 m。
- 到点后 0.3 s 落坡 + 0.3 s 零帧，收尾 `emergency_stop()`。

## 前一版本与历史

- 2026-12-18 三段写死开环（+y → −x → +y，`test_path_3`）已通过，为当前基线（代码保留，宏切回即可）。
- 2026-12-18 首次实跑 TST_PATH_4 时出现车体旋转，原因未确认（待查：麦轮斜向平移力矩 + yaw 锁头是否生效/固件是否为 12-15 `c02a007` 之后版本）。本轮成功记录不覆盖该问题的根因结论。

## 回滚

把 `#define TST_PATH_4 1` 改回 0、`#define TST_PATH_3 0` 改回 1，重新 `colcon build --packages-select gps`。

## 后续

- 补录本轮 odom / 关键帧日志（若有）到 `/home/w/projects/projects/tmp_data/gps_runs/<日期>_arctan/`。
- 复现结论前先确认串口未被占用、USART10 RX 已 arm。
