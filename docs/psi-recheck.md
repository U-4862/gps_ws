# ψ 复核单 —— 装配偏角到底是不是常量，能不能写死

> **状态：待执行。** 在本文给出结论之前，任何「路径旋转变换」都不得使用 ψ。
> 生成日期：2026-12-13 · 适用仓库：`gps_ws` · 涉及硬件：counter 车 + Livox MID360 + `/dev/ttyUSB0`

---

## 1. 为什么要复核

同一物理量在仓库里有**三个值**，且只有一个孤证，没有可复核的原始记录。

| 位置 | 写的值 | 原话 |
| --- | --- | --- |
| `src/gps/src/Nav/PurePursuit.hpp:82-84` | ~180° | “结果约 +162°，**也就是**激光/IMU 相对机头装反了约 180°” |
| `scripts/test-gpsnode.sh:48` | 162° | `FRAME_DELTA_DEG="${GPS_FRAME_DELTA_DEG:-162}"` |
| `scripts/path-follow.py:50` | 172° | `DEFAULT_PSI_DEG = 172.0  # 多次实测的中位值（+162~+178）` |
| `docs/pp-migration-report.md:276` | 每轮不同 | “ψ 每次启动都不同（FAST_LIO 世界系以第一帧 IMU 为基准），不能写死” |

而代码事实是：

- `include/use-ikfom.hpp:12-21` — `state_ikfom` 的 `((SO3, rot))` 是普通成员，默认构造 = 单位四元数；
- `src/IMU_Processing.hpp:192-201` — `IMU_init()` 只写 `grav` / `bg` / `offset_*`，**从不给 `rot` 赋值**；
- `src/laserMapping.cpp:616-626` — `set_posestamp()` 直接发 `state_point.pos/rot`，**不叠任何 extrinsic**。

⇒ 世界系就是**上电那一刻的 IMU 系**。所以 ψ（底盘 +x 在世界系里的朝向）在原理上应当是**与摆放位置无关的装配常量**，`pp-migration-report.md:276` 的因果链是反的。但也正因为原理上该是常量，实测出 162~178° 的散布才必须解释清楚——要么是测量方法把滑移/机头漂移混进来了，要么机械上真有松动。

`test-reports/` 里没有任何一条 `axis-probe` 输出，所以**现状是孤证**。

---

## 2. 口径冻结（先定义，再测量）

| 符号 | 定义 | 单位 |
| --- | --- | --- |
| 世界系 `W` | FAST_LIO 上电首帧 IMU 系，原点 = 上电位置，yaw ≡ 0 | 右手，z 上 |
| 底盘系 `C` | 车体坐标系，+x = 车头前向，+y = 车头左侧 | 右手，z 上 |
| θ | odom 发布的车体（IMU）yaw，上电时 ≡ 0 | rad |
| α | 一次单轴 jog 的**世界系位移方向** `atan2(Δy, Δx)` | deg |
| ψ | **底盘 +x 在世界系里的朝向**（装配常量） | deg |
| δ | `make_world_velocity_msg()` 的世界系→底盘系旋转量，代码里 `δ = ψ + θ` | rad |

**判据链**：`world_to_chassis_xy`（`src/gps/src/Chassis/SerialChassis.hpp:86-91`）算的是 `R(−δ)`，要让底盘 +x 摇杆真正指向世界 `α`，必须 `δ = α`；因为测量时机头几乎没动（θ≈0），所以 **`ψ = α − θ`**，这正是 `scripts/axis-probe.py:164-166` 打印的那个数。

---

## 3. 三个判据（全部满足才算常量）

| # | 观测量 | 出处（脚本自带打印） | 阈值 | 不满足意味着 |
| --- | --- | --- | --- | --- |
| J1 | **两轴正交性** `ang_y − ang_x` 与 90° 的差 | `axis-probe.py:156-157` “两者差 +X.X°（理想 90°）” | \|差\| ≤ 3° | 测到的不是刚性旋转，**绝不能**用来旋路径 |
| J2 | **机头漂移** `d_yaw` | `axis-probe.py:137-138` “机头变化 +X.X°” | 每轴 \|d_yaw\| ≤ 3° | 测的是轨迹割线方向，需靠 `ψ = α − θ` 修正才勉强可用 |
| J3 | **跨次离散度** 三次 ψ 的 max−min | 本单第 6 节表格 | ≤ 3° | 机械或测量不可靠，先查支架再看标定 |

---

## 4. 操作步骤

### 4.1 前置（缺一不可）

```bash
# 1) 环境
source /opt/ros/humble/setup.bash
source /home/w/ws_livox/install/setup.bash      # 必须先 livox 再 fastlio
source /home/w/fastlio/install/setup.bash

# 2) 雷达在跑（/livox/lidar 10 Hz、/livox/imu 200 Hz）
ros2 launch livox_ros_driver2 msg_MID360_launch.py

# 3) FAST_LIO 在跑（用本仓库配置）
ros2 launch fast_lio mapping.launch.py \
  config_path:=$HOME/projects/projects/gps_ws/config config_file:=fastlio_mid360.yaml

# 4) odom 有发布者（默认看 /odom_map；若直接吃 FAST_LIO 则加 --axis-topic /Odometry）
ros2 topic hz /odom_map

# 5) 串口空闲（一条 tty 只能有一个读者；不能同时跑 Gps_node / path-follow）
fuser -v /dev/ttyUSB0
```

**场地要求**：开阔平地，**车前与车侧各留 0.5 m 以上净空**。`--stick 25 ≈ 0.15 m/s`，每轴保持 1.5 s，实走约 0.2 m。**不要在场地上贴墙跑**，也不要在 L1 台体附近跑。

### 4.2 先干跑（不写串口）

```bash
python3 scripts/axis-probe.py --axes x,y --dry-run
```

确认能起 rclpy、能连上话题、帧编码正常（退出码 0）。

### 4.3 正式跑，**连续三次**

```bash
for i in 1 2 3; do
  echo "===== 第 $i 次 ====="
  python3 scripts/axis-probe.py --axes x,y --stick 25 --secs 1.5 2>&1 | tee /tmp/psi_probe_$i.log
  sleep 3
done
```

参数说明（`axis-probe.py:38-44`）：

| 参数 | 默认 | 本次取值 | 说明 |
| --- | --- | --- | --- |
| `--device` | `/dev/ttyUSB0` | 默认 | 底盘串口 |
| `--axis-topic` | `/odom_map` | 默认 | 若节点改吃 `/Odometry`，这里同步改 |
| `--axes` | `x,y` | `x,y` | **必须两轴都测**，否则 J1 无法判 |
| `--stick` | 25 | 25 | ≈0.15 m/s，已过死区 10.9 |
| `--secs` | 1.5 | 1.5 | 单轴保持时长 |
| `--rate` | 20 | 默认 | 发帧频率 Hz |

**三次之间不要动机器人、不要重开 FAST_LIO**（重开 = 世界系重锚，跨次对比失效）。

### 4.4 记录落盘

```
test-reports/psi-<YYYYMMDD-HHMMSS>/
├── probe-1.log        # 三次原始输出，逐字保存，不要手工编辑
├── probe-2.log
├── probe-3.log
└── summary.md         # 按第 6 节表格填写 + 第 7 节结论
```

`/tmp/psi_probe_*.log` 只是中转，**必须**复制进 `test-reports/`——`/tmp` 会随重启清空（2026-12-07 已发生过一次）。

---

## 5. 期望输出长什么样

```
▶ 单轴 +x stick=25  00 00 C8 41 ... FE
  位移 Δ=(+0.041, -0.192)  长度 0.196 m  世界系方向 -77.9°  机头变化 -1.2°
▶ 单轴 +y stick=25  ...
  位移 Δ=(+0.190, +0.052)  长度 0.197 m  世界系方向 +15.3°  机头变化 +0.8°

=== 结论 ===
底盘 +x → 世界系 -77.9°（走了 0.196 m）
底盘 +y → 世界系 +15.3°（走了 0.197 m）
推断：底盘 +x 与世界 +x 夹角 -77.9°，+y 夹角 +15.3°（两者差 +93.2°，理想 90°）
世界系速度 → 底盘系：make_world_velocity_msg 的 delta 应取 -77.9° = -1.360 rad，即 GPS_FRAME_DELTA_DEG=-77.9
机头在此期间转了 -1.2°，故装配偏角 ψ = α - θ ≈ -76.7°，建议：GPS_FRAME_DELTA_DEG=-76.7 GPS_FRAME_DELTA_FROM_YAW=1
```

（以上数字是**格式示例**，不是实测值。）读三行就够：`位移 长度`（太小说明没过死区或卡住）、`世界系方向`、`机头变化`。

---

## 6. 取样表（跑完填写）

| 次 | 轴 | 位移长度 (m) | α 世界系方向 (°) | d_yaw (°) | ψ = α − θ (°) |
| --- | --- | --- | --- | --- | --- |
| 1 | x | | | | |
| 1 | y | | | | |
| 2 | x | | | | |
| 2 | y | | | | |
| 3 | x | | | | |
| 3 | y | | | | |

汇总：

| 判据 | 实测 | 阈值 | 判定 |
| --- | --- | --- | --- |
| J1 两轴差 − 90°（每次） | | ≤ 3° | |
| J2 \|d_yaw\| 最大 | | ≤ 3° | |
| J3 ψ 三次 max−min | | ≤ 3° | |
| ψ 中位值 | | — | 回填用 |

---

## 7. 结论怎么回填（三条分支，各改哪里）

| 分支 | 触发条件 | 结论 | 动作 |
| --- | --- | --- | --- |
| **A. 常量成立** | J1、J2、J3 全过 | ψ 是装配常数，可写死 | ① 用 ψ 中位值统一 `test-gpsnode.sh:48`、`path-follow.py:50` 两处默认；② 改 `PurePursuit.hpp:84-86` 注释为“实测 ψ=…°（三次，两轴差 …°，机头漂移 …°）”；③ `pp-migration-report.md:276` 改为“常量，测量噪声 ±X°” |
| **B. 非刚性旋转** | J1 不成立（\|两轴差−90°\| > 5°） | 该数不是装配角 | ① 明令**禁止**用它旋路径；② `pp-migration-report.md:276` 保留“每轮现测”，但补一句“因为测量的是位移方向而非刚性角”；③ `PurePursuit.hpp:84-86` 删掉“装反约 180°”的注释结论，只留数值与不确定性 |
| **C. 离散过大** | J3 不成立（> 10°） | 机械不可靠 | ① 先查支架/螺丝/线束是否牵动雷达；② 修好前不做任何路径跑测；③ 本条写进 `docs/calibration.md` |

**无论哪个分支：ψ 只进 δ（`δ = ψ + θ`，闭环内），不进路径旋转变换（开环）。** 依据见第 8 节。

---

## 8. 为什么「ψ 只进 δ，不进路径」

| 用法 | 出错后果 | 是否有反馈纠正 |
| --- | --- | --- |
| `δ = ψ + θ` 转速度指令 | 车实际运动方向偏 ψ 误差那么多 | **有**：20 Hz 位置反馈，纯追踪会拉回 |
| 点列旋转 | 整条路径绕起点转，端点偏移 = **弦长 × sin(误差)** | **没有**：开环常量，一错到底 |

BR 起点到终点的弦长是 **2.089 m**（`(10.65,0.35) → (9.25,1.90)`），误差预算：

| 航向误差 | 端点偏移 | 横向段（1.4 m）末偏 |
| --- | --- | --- |
| 3° | 10.9 cm | 7.3 cm |
| 5° | 18.2 cm | 12.2 cm |
| 10° | 36.3 cm | 24.3 cm |
| 18°（162° 与 180° 之差） | **64.5 cm** | 43.3 cm |

同一张表也说明了**摆放朝向**的代价：BR 起点距东墙 0.350 m、距南墙 0.350 m，扣除车体半宽 0.285/0.288 后**净空只有 6.5 / 6.2 cm**。所以起点处任何“方向级”错误都是撞墙级。

---

## 9. 已知坑

1. **串口独占**：一条 tty 只能有一个读者。跑 probe 时不能同时有 `Gps_node`、`path-follow.py`、`xbox_drive.py` 在线，否则帧互相打断。
2. **重开 FAST_LIO = 世界系重锚**：三次取样必须在同一次上电内完成，否则 J3 的离散度没有意义。
3. **首帧别动**：FAST_LIO 初始化窗口内车必须静止，否则 init 的 vel/pos 会带初值误差。
4. **别用 `pkill -f`**：停进程用 `pgrep -x` 读 `/proc/<pid>/cmdline` 排除自身，再按 PID kill；`pkill -f` 会杀掉自己的 shell（踩过）。
5. **`/tmp` 不算落盘**：原始日志必须复制进 `test-reports/psi-<stamp>/`。
6. **`--secs` 不要加长**：0.15 m/s × 1.5 s ≈ 0.2 m，加长会撞到留白之外的障碍。
7. **向量差要沿路算**：本单只回答“ψ 是不是常量”，不回答“车走得直不直”——后者归 `scripts/judge-run.py`。

---

## 10. 还没证据的一条

**Livox MID360 外壳上哪一面是 +x** —— 这条我没有任何证据，需要看实物丝印/箭头确认。它决定 P2 摆法（把 IMU/lidar 的 +x 摆成场地 +x）能不能落地：摆对了，场地系与 odom 只差原点平移，点列只需减 `(10.65, 0.35)`；摆反了，点列就得再转 ~180°。

---

## 附：相关文件索引

| 文件 | 关系 |
| --- | --- |
| `scripts/axis-probe.py` | 本单的执行工具；`--axes x,y` 才会打印 J1 |
| `src/gps/src/Nav/PurePursuit.hpp:79-101` | `frame_delta_` / `delta_follows_yaw_` 的注入与 `δ=ψ+θ` |
| `src/gps/src/Chassis/SerialChassis.hpp:55-100` | `world_vel_to_stick` / `world_to_chassis_xy`（死区 10.9） |
| `scripts/test-gpsnode.sh:48-51,80-81` | 真车启动时注入 `GPS_FRAME_DELTA_DEG` / `FROM_YAW` |
| `scripts/path-follow.py:50,113-121` | `--calibrate` 现场实测 ψ 的实现与默认值 |
| `docs/pp-migration-report.md:138,275-276` | “ψ 每次启动都不同”的来源（待本条复核后修订） |
| `docs/calibration.md` | 线速度/角速度标定，ψ 的记录应并入同一份口径 |
