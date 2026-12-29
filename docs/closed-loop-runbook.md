# 闭环验证与上车操作手册（Runbook）

> **一句话原则**：**下层不绿，上层不上。** 从离线纯函数（V0）→ 真实执行器 SIL（V1）→ 开环基线留证（V2a）→ 影子模式只算不发（V2b）→ 分段闭环上车（V3）→ 扰动验证（V4），逐级放行。
>
> **对应代码**：`src/gps/src/Gps_node.cpp`（唯一可执行目标 `gps_pp_test`）、`src/gps/src/Nav/{PathLib,ActuatorMap,Tracker,Supervisor}.hpp`、`src/gps/test/test_closed_loop.cpp`。
>
> **状态**：待 Linux 端首次执行并回填 §10 验收表。

---

## 0. 一次性准备（同步到 Linux 后先做）

```bash
cd /home/w/projects/projects/gps_ws

# 补齐新脚本可执行权限（Windows 编辑同步后可能丢 +x）
chmod +x scripts/test-closed-loop.sh scripts/hooks/pre-commit

# 启用本地提交前门禁（只跑秒级离线套件：protocol + closed_loop + static + audit）
git config core.hooksPath scripts/hooks
```

---

## 1. V0 + V1：离线单测与 C++ 真实执行器 SIL（无 ROS / 无硬件）

```bash
# 1a. L0 纯函数（PathLib/ActuatorMap/Tracker/Supervisor）+ V1 10 场景 SIL 扫描
scripts/test-closed-loop.sh

# 1b. 离线综合回归（协议层 + 闭环 L0/V1 + py/sh/C 语法 + 一致性/头文件零警告审计）
scripts/run-tests.sh --quick --filter protocol,closed_loop,static,audit
```

**通过判据**：
- `closed_loop L0+V1 PASS`（0 failed）；
- `[C5 量化 @ 0.28 m/s]` 输出正常，逐轴死区在 15° 扭曲 > 5°，矢量映射扭曲 = 0.00°；
- V1 10 组真实执行器场景（1.4 s 死时间 / 阈值 28 / 10 Hz odom + 100~150 ms 延迟 + ±8 mm 噪声 / Δ 误差 ±5°~±10° / 起点偏置 ±10 cm）**到达率 100%**，行进中 `minStick >= 30.0`（无掉入死区极限环）；
- `run-tests.sh` 退出码 `0`，所有新增头文件通过 `g++ -std=c++17 -fsyntax-only -Wall -Wextra -Wpedantic`。

---

## 2. ROS 2 零警告全量构建 + 真二进制 SIL（无硬件）

```bash
# 2a. 删 build/gps 全量重编（唯一的真·零警告检查）+ 全套离线回归
scripts/run-tests.sh --fresh-build

# 2b. 真二进制 gps_pp_test 硬件在环替身（理想执行器，默认 closed + ff_fb）
scripts/test-gpsnode.sh --sim

# 2c. 真二进制 + 真实执行器模型（1.4 s 死时间 / 阈值 28 / 100 ms 延迟 / 8 mm 噪声 / 10 Hz）
scripts/test-gpsnode.sh --sim --realistic

# 2d. 可选：对照组 PurePursuit（不改代码，仅切换参数）
scripts/test-gpsnode.sh --sim --realistic --node-args "--ros-args -p law:=pp"
```

**通过判据**：
- `colcon build --packages-select gps` **0 error, 0 warning**；
- `ros2 pkg executables gps` 只输出 `gps gps_pp_test`；
- `test-gpsnode.sh --sim` 与 `--sim --realistic` 均 `PASS`：进程退出码 `0`、帧率 `20–30 Hz`、零脏字节、`zeros_before_end == 0`、到达终点且 `dist_to_target <= 0.15 m`。

---

## 3. 上车前硬门禁（V2a–V4 每次上车必检）

> **任一条不满足禁止发车**，先查清楚再动。

1. **环境与驱动**：先 `source /opt/ros/humble/setup.bash`，再 `ws_livox`，再 `fastlio`，最后本仓 `install/setup.bash`。启动雷达驱动与 `fast_lio`（使用本仓 `config/fastlio_mid360.yaml`）。
2. **单源检查**：`ros2 topic info /Odometry` 必须 **`Publisher count: 1`**（≥2 会被 `gps_pp_test` 启动断言直接拒跑）。
3. **C4 断言**：确保环境变量 `GPS_FRAME_DELTA_FROM_YAW` 未设置或为 `0`（底盘固件自己做 world→robot 旋转，设 `1` 会被启动断言拒跑）。
4. **串口独占**：`scripts/check-serial.sh` 只读确认 `/dev/ttyUSB0` 存在、可读写、无其它进程占用。
5. **四周净空**：`scripts/clearance.py --frames 60 --out /tmp/clearance.png` 确认安全；场地净空不足 `1.40 × 1.55 m` 时，必须传 `-p path_scale:=0.65`（需 `0.91 × 1.01 m`）。
6. **当次上电 Δ 标定**：底盘断电或断帧 >200 ms 会重锚世界系，Δ 仅对**当次上电**有效（详见 `docs/chassis-frames-verified.md` §4–§5）。标定后显式 `export GPS_FRAME_DELTA_DEG=<当次Δ>`，同时通过 `-p frame_delta_deg:=<当次Δ>` 传入。
7. **急停就位 & 同步录 bag**：每轮上车另开终端同步录制原始数据（遵守 `AGENTS.md`「实测数据保留」）：

```bash
# 另开终端，跑前启动、跑完 Ctrl-C 结束：
STAMP=$(date +%Y%m%d-%H%M%S)
BAG_DIR=/tmp/gps_bag_${STAMP}
ros2 bag record -o "$BAG_DIR" /livox/lidar /livox/imu /Odometry /tf /tf_static
```

---

## 4. V2a：开环基线补录数据（零闭环风险）

> 2026-12-19 `tst_path_4` arctan 开环通过但未落盘；**先补录一轮带完整 bag 的开环基线**，作为后续闭环对比基准。

```bash
# 确认雷达 + FAST_LIO + bag 录制已启动后：
ros2 run gps gps_pp_test --ros-args \
  -p mode:=open4 \
  -p path_scale:=1.0 \
  -p log_csv:=/tmp/open4_ctrl.csv
```

*(净空不够时把 `path_scale` 改为 `0.65`。)*

**通过判据**：
- 车体按 arctan 路线平稳走完；Ctrl-C 随时可立即停车；
- `ros2 bag info "$BAG_DIR"` 中 `/livox/lidar`、`/livox/imu`、`/Odometry` 条数均 > 0；
- 用 `scripts/judge-run.py` / `scripts/bag-odom-check.py` 记下开环的 `end_err`、`lat_rms`、`lat_max` 基线值。

---

## 5. V2b：影子模式上车（开环驱动，闭环只算不发）

> **目的**：在完全不承担闭环失控风险的前提下，用真车真实 `/Odometry` 验证两件高风险事项：① `odom_age_ms` 时间戳口径是否正确（排查未同步时钟）；② 闭环算出的指令方向与开环实发指令是否一致。

```bash
ros2 run gps gps_pp_test --ros-args \
  -p mode:=shadow \
  -p law:=ff_fb \
  -p path:=arctan \
  -p path_scale:=1.0 \
  -p frame_delta_deg:=<当次标定Δ> \
  -p log_csv:=/tmp/shadow_ctrl.csv
```

**通过判据（看 `/tmp/shadow_ctrl.csv`）**：
- `odom_age_ms` 稳定在 `0 ~ 200 ms`（若出现负数秒级或上万毫秒，说明雷达/LIO 时钟与系统时钟不同步，**先修时间戳再进 V3**）；
- 直线段上闭环 `(stick_x, stick_y)` 与开环 `(ol_stick_x, ol_stick_y)` 方向差 `< 15°`（若差 ~90° 或 ~180°，说明 `frame_delta_deg` 符号或基准错，**先修正 Δ 再进 V3**）；
- 弧长 `s` 单调递增、无跳变；控制周期帧率 ≥ 25 Hz（相邻 `t_mono` 间隔无 >100 ms 毛刺）。

---

## 6. V3：闭环分段上车（由简到繁）

> 每通过一段，立即归档并复核 `ctrl.csv` 与 bag，确认无异常再进下一段。

### 6.1 阶段 ①：四方向闭环直线（`+y → -y → +x → -x`，原地往返）

> 参数风格对标 `scripts/chassis-jog.py`（底层唯一调用 `gps_pp_test`，不另开串口）；四方向默认开启 `relative_start:=true`（以首帧 `/Odometry` 平移起点），可原地往返验证四象限 Δ 与横偏纠偏对称性。

```bash
# 预演（不碰串口，核对 30 字节首帧与方向）：
scripts/closed-jog.py --dir +y --distance 1.0 --frame-delta-deg <Δ> --dry-run

# 四方向依次闭环往返（每段可单独换 --axis x|y + 负位移/负 stick）：
scripts/closed-jog.py --dir +y --distance 1.0 --frame-delta-deg <Δ> --log-csv /tmp/v3_py.csv
scripts/closed-jog.py --dir -y --distance 1.0 --frame-delta-deg <Δ> --log-csv /tmp/v3_ny.csv
scripts/closed-jog.py --dir +x --distance 1.0 --frame-delta-deg <Δ> --log-csv /tmp/v3_px.csv
scripts/closed-jog.py --dir -x --distance 1.0 --frame-delta-deg <Δ> --log-csv /tmp/v3_nx.csv

# 等价直调 ros2 run（也支持 -p path:=straight_px|straight_nx|straight_py|straight_ny）：
ros2 run gps gps_pp_test --ros-args \
  -p mode:=closed -p law:=ff_fb \
  -p dir:=+y -p distance:=1.0 \
  -p frame_delta_deg:=<Δ> \
  -p log_csv:=/tmp/v3_straight.csv
```

### 6.2 阶段 ②：单直角拐角 L 形（`+y 0.8 m → -x 0.8 m`）

```bash
ros2 run gps gps_pp_test --ros-args \
  -p mode:=closed \
  -p law:=ff_fb \
  -p path:=l_turn \
  -p frame_delta_deg:=<Δ> \
  -p log_csv:=/tmp/v3_lturn.csv
```

### 6.3 阶段 ③：`tst_path_3_odom` 折线（缩比 0.65，净空允许可升 1.0）

```bash
ros2 run gps gps_pp_test --ros-args \
  -p mode:=closed \
  -p law:=ff_fb \
  -p path:=tst3 \
  -p path_scale:=0.65 \
  -p frame_delta_deg:=<Δ> \
  -p log_csv:=/tmp/v3_tst3.csv
```

### 6.4 阶段 ④：FF+FB 跟踪 arctan 光滑参考（主目标）

```bash
ros2 run gps gps_pp_test --ros-args \
  -p mode:=closed \
  -p law:=ff_fb \
  -p path:=arctan \
  -p path_scale:=0.65 \
  -p frame_delta_deg:=<Δ> \
  -p log_csv:=/tmp/v3_arctan.csv
```

### 6.5 可选对照：PurePursuit 跟踪同一路径

```bash
ros2 run gps gps_pp_test --ros-args \
  -p mode:=closed \
  -p law:=pp \
  -p path:=tst3 \
  -p path_scale:=0.65 \
  -p frame_delta_deg:=<Δ> \
  -p log_csv:=/tmp/v3_pp.csv
```

**V3 通过判据**：
- `fsm_state` 完整走过 `PRECHECK → RAMP → TRACK → ARRIVE → STOP`，退出码 `0`；
- `end_err <= 10 cm`（容差上限 15 cm），`lat_rms <= 5 cm`，`lat_max <= 15 cm`；
- `TRACK` 阶段全程 `hypot(stick_x, stick_y) >= 30`（无停-走极限环）；
- 阶段 ④ 整体精度与稳定性不差于 V2a 开环基线。

---

## 7. V4：闭环价值验证（开环做不到、闭环必须做到）

在 V3 稳定通过后，各跑一轮并归档：
1. **起点偏置**：摆车故意横向偏 `10 cm`（或偏角 `5°`），跑阶段 ④ → 能自动拉回参考线并到达终点。
2. **Δ 注入误差**：在正确 Δ 上故意加 `+5°` 传给 `-p frame_delta_deg:=<Δ+5>` → 仍能收敛到达，横向偏差受控。
3. **安全中止验证**：将 `-p abort_lat_err:=0.20`，故意偏离 >20 cm → 必须立刻触发 `ABORT (reason=offtrack)` 并停车，退出码 `1`，**绝不降速蠕行**。

---

## 8. 常用参数速查与故障定位

### 8.1 `Gps_node` 参数表

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `mode` | `closed` | `open3` / `open4` / `shadow` / `closed` |
| `law` | `ff_fb` | `ff_fb`（主推前馈+反馈）/ `pp`（PurePursuit 对照） |
| `path` | `tst3` | `tst3` / `arctan` / `straight_{px,nx,py,ny,y}` / `l_turn` / `p1` / `straight` / `offset` / `square` |
| `dir` / `axis` | `""` | 四方向直线快捷：`dir` (`+x/-x/+y/-y/px/nx/py/ny`) 或对标 `chassis-jog` 的 `axis` (`x`/`y`，符号可由负 `distance`/`stick`/`speed_mps` 给) |
| `distance` | `1.0` | 四方向闭环目标位移 (m)（替代开环 `--duration`） |
| `stick` | `NaN` | 可选按摇杆量指定速度（走 `SerialChassis` 唯一真值源换算；>60 需 `allow_full:=true`） |
| `path_scale` | `1.0` | 围绕起点等比缩比（场地净空不足时用 `0.65`） |
| `speed_mps` | `0.28` | 巡航线速度（stick 35 实测稳态） |
| `rate_hz` | `30.0` | 控制循环频率（30 Hz，`steady_clock` 调度） |
| `ramp_s` / `hold_after_stop` | `0.3` / `0.25` | 起步斜坡时长 / 收尾零帧保持时长 (s)（对标 `chassis-jog`） |
| `frame_delta_deg` | `NaN`（读环境变量） | 当次上电 Δ（度）；优先级高于 `GPS_FRAME_DELTA_DEG` |
| `k_lat` | `1.5` | FF+FB 横向纠偏增益（1/s）；抖动时适当调小，回线慢时调大 |
| `min_stick` / `max_stick` | `30.0` / `60.0` | C1 推力下限 / 默认 60 软上限（超 60 需 `allow_full:=true`） |
| `allow_full` / `dry_run` | `false` / `false` | 放行 >60 软上限 / 仅打印路径与 30 字节预览帧，不碰串口 |
| `relative_start` | 四方向自动 `true`，其余 `false` | 以首帧 `/Odometry` 平移起点（支持原地四方向往返）；可显式覆写 |
| `abort_lat_err` | `0.35` | 横偏中止阈值（m） |
| `odom_timeout_ms` | `300` | `/Odometry` 看门狗超时（ms） |
| `vector_deadzone` | `true` | C5 矢量模长映射（设为 `false` 可复现逐轴对照） |
| `log_csv` | `""` | 非空时写 20 列 `ctrl.csv` |

### 8.2 `ctrl.csv` 字段

```
t_mono, mode, fsm_state, odom_stamp, odom_age_ms,
x, y, theta, s, e_lat, phi_ref, phi_cmd, vx_w, vy_w, delta,
stick_x, stick_y, ol_stick_x, ol_stick_y, link_ok
```

### 8.3 常见异常速查

| 现象 | 第一排查点 | 处理 |
| --- | --- | --- |
| 启动立刻退出码 `2`，报 `C4` | `GPS_FRAME_DELTA_FROM_YAW=1` | `unset GPS_FRAME_DELTA_FROM_YAW` 或设为 `0` |
| 启动立刻退出码 `2`，报发布者 `>= 2` | 双 FAST_LIO 同时在跑 | `scripts/kill-all.sh` 清场后单实例重启 |
| `PRECHECK` 5 s 超时中止 | 看日志末尾 `age=...ms` 与 `ros2 topic hz /Odometry` | 若有数据但 `age` 极大，说明时钟不同步 |
| 车朝反方向或偏 90° 走并迅速 `offtrack` | `frame_delta_deg` 错或断帧 >200 ms 重锚 | 重标当次 Δ，再跑 `mode:=shadow` 验证夹角 |
| 紧急回退到旧版纯开环 | 需要立刻演示跑线 | 直接切 `-p mode:=open4`（无需重编译） |

---

## 9. 实测数据留存（每次上车收尾必做）

遵守 `AGENTS.md`「实测数据保留」：**未落盘不得下"走线好不好"的结论**。`/tmp` 仅作中转，每轮跑完立即归档并核对字节数：

```bash
TAG="$(date +%Y%m%d-%H%M)_<v2a_open4|v2b_shadow|v3_arctan>"
DST="/home/w/projects/projects/tmp_data/gps_runs/${TAG}"
mkdir -p "$DST"

# 复制 bag 与 ctrl.csv（核对无误后再清 /tmp）
cp -r "$BAG_DIR" "$DST/bag"
cp /tmp/*_ctrl.csv "$DST/"
ros2 bag info "$DST/bag" > "$DST/bag-info.txt"

# 记录当次起始信息与参数快照
cat > "$DST/run.json" <<EOF
{
  "tag": "${TAG}",
  "git_head": "$(git rev-parse --short HEAD)",
  "frame_delta_deg": "${GPS_FRAME_DELTA_DEG:-}",
  "frame_delta_from_yaw": "${GPS_FRAME_DELTA_FROM_YAW:-0}",
  "notes": "填写起点坐标、车身摆放朝向、LIO首帧odom与现象"
}
EOF

# 逐文件核对大小
ls -lh "$DST" "$DST/bag"
```

---

## 10. 验收记录表

| 阶段 | 日期 | Git HEAD | Δ (deg) | 归档路径 (`tmp_data/gps_runs/...`) | end_err / lat_rms / lat_max | 结论 |
| --- | --- | --- | --- | --- | --- | --- |
| V0+V1 离线 | | | — | — | | ☐ PASS / ☐ FAIL |
| ROS 构建+SIL | | | 0 | — | | ☐ PASS / ☐ FAIL |
| V2a open4 基线 | | | | | | ☐ PASS / ☐ FAIL |
| V2b shadow 影子 | | | | | | ☐ PASS / ☐ FAIL |
| V3 ① straight_y | | | | | | ☐ PASS / ☐ FAIL |
| V3 ② l_turn | | | | | | ☐ PASS / ☐ FAIL |
| V3 ③ tst3 (0.65) | | | | | | ☐ PASS / ☐ FAIL |
| V3 ④ arctan FF+FB | | | | | | ☐ PASS / ☐ FAIL |
| V4 扰动验证 | | | | | | ☐ PASS / ☐ FAIL |
