# gps_ws 评估与测试方案

> 评估时间：2026-12-05　范围：`src/gps`（gps_node / gps_pp_test）、`src/gps_sim`
> 更新：`src/Test/` 已移出编译链（`src/gps/CMakeLists.txt` 不再有 `test_chassis` target），
> `TestChassis` 仅作参考保留，需要时用 `scripts/build-test.sh` 单独 g++ 编译。
> 结论基于实测：构建通过（4.5 s）、`scripts/test-protocol.sh` 29/30、`FrameAlign.hpp` 单头编译报错。

---

## 0. 结论摘要

| 维度 | 状态 | 依据 |
|---|---|---|
| 协议编码（字节层） | ✅ 正确 | 文档 8 组金标准报文逐字节全过 + 标志位 8 种组合全过 |
| 量纲（m/s ↔ stick） | ❌ 断裂 | `world_vel_to_stick(0.197)=7.88`，实车 25 → 差 **3.17 倍** |
| 坐标系（map ↔ 底盘世界） | ⚠️ 有正确实现但**从未编译** | `Nav/FrameAlign.hpp:222` 孤立字符 `z` → `error: 'z' does not name a type` |
| 自动化测试 | ❌ 零接入 | `CMakeLists.txt:100-110` 的 `BUILD_TESTING` 只跑 lint；`test/test_frame_align.cpp` 未被任何 target 引用 |
| 串口实时性 | ⚠️ 高风险 | 读写共用一把锁 + `tcdrain()` 无超时（`usart.cpp:100/128/141`） |
| 上行/链路健康 | ❌ 未闭环 | 发送走新协议 `0xFF`，`LinkMonitor` 仍在解析旧协议 `0x0E`（`gps_node.cpp:230-270`） |
| 可测性 | ⚠️ 差 | `gps_pp_test` 用全局对象硬编码 `/dev/ttyUSB0`（`Gps_node.cpp:24`），启动即开串口，无法注入假串口 |

**一句话**：字节层是干净的，语义层是断的，测试层是空的。先补语义真值和测试骨架，再谈上车。

---

## 1. 系统本质：三条不变量

这个仓库的本质是 **一个 50 ms 周期的单向执行器**：读位姿 → 算速度 → 写 30 字节 → 循环。
所有正确性可收敛为三条不变量，测试方案就是逐条把它们变成可执行断言。

**I1 字节正确**
发出的 30 字节必须与 `Docs/xcom_测试报文.txt` 逐字节一致：帧头 `0xFF`、6 个 float 小端、
标志位按 `route[25] / transmit_block[26] / error[27]` 排、校验 `Σ[1..27] & 0xFF`、帧尾 `0xFE`。
（现状：✅ 已由 `test_protocol_golden.cpp` 钉死。）

**I2 语义正确**
"我想要 1 m/s 沿 map +x" → 底盘收到的那一帧，解出来必须真是 1 m/s 沿 map +x。
途中要过三道换算：量纲（`stick_per_mps=126.9`）、旋转（`theta_cw`，每次开机不同）、限幅（`max_speed_mps=1.2`，等比缩放不改方向）。
（现状：❌ 生产路径 `SerialChassis::set_velocity(msg)` 不做旋转；`PurePursuit` 用 40 stick/(m/s) 产出车体系帧，误差 3.17 倍 + 83°。）

**I3 时序与安全**
50 ms 内命令不丢、不阻塞、不乱序；任何异常（断连、超时、NaN、崩溃）必须落到"停"，且停帧真的写得出去。
（现状：⚠️ 未验证，且有结构性阻塞风险。）

---

## 2. 现状评估

### 2.1 已经做对的

- **编码器纯函数化**：`chassis_protocol::encode()` 无状态、逐字段写、不 `memcpy`、不依赖主机字节序。设计正确。
- **`FrameAlign` 的建模是对的**：区分了 "map 系 / 底盘世界系 / 车体系" 三套坐标，指出 `theta_cw` 是**每次开机不同、必须现场标定**的量，并给了标定法与实测数据（83°、±5°）。这是全仓库最有价值的认知资产。
- **`Sensor` 的并发设计干净**：odom/imu 各自一把锁，`lastFrame()` 用 `scoped_lock` 双锁快照，`isStale()` 取两路时间戳的**较旧者**判断——不会被新 IMU 掩盖旧 odom。
- **文档带实测数据**：`docs/pure_pursuit_deadlock.md` 有完整复现与根因，`Docs/xcom_测试报文.txt` 有可直接当测试向量的 8 组报文。

### 2.2 缺陷清单

**P0 — 阻断，先修再测**

1. **`FrameAlign.hpp` 编译不过**。`src/gps/src/Nav/FrameAlign.hpp:222` 有一行孤立的 `z`。
   后果：这套"正确的坐标系实现"从未被编译器验证过，`test_frame_align.cpp` 里的 8 组断言也从未执行过。
2. **量纲两个真值源**。`chassis_protocol::world_vel_to_stick()` 用 `150/3.75 = 40`；`FrameAlignConfig::stick_per_mps` 用实测 `126.9`。同一个概念两套数，差 3.17 倍。任何走前者的路径都慢 3.17 倍（`PurePursuit` 就是）。
3. ~~**编码器双份实现**~~（**已消除**）。原先 `src/Chassis/SerialChassis.cpp:39-70` 与 `src/Test/TestChassis.cpp:53-84` 是逐行复制的两份 `encode()`。现已把 `src/Test/` 移出编译链，`SerialChassis.cpp` 是唯一参与编译的实现，漂移风险归零。遗留：`encode()` 仍是 `SerialChassis` 的私有实现，没抽成可单测的公共头——L0 现在只能靠 `scripts/test-protocol.sh` 链进来测，抽到 `Chassis/Protocol.hpp` 后可直接 `#include` 测。

**P1 — 高，随测试同步修**

4. **零测试接入**：`CMakeLists.txt` 的 `BUILD_TESTING` 只调 `ament_lint_auto_find_test_dependencies()`；`test/test_frame_align.cpp` 没有对应 `add_executable`，是死文件。
5. **`SerialPort` 读写共锁 + `tcdrain` 无超时**：`writeExact()` 持 `mutex_` 期间阻塞在 `tcdrain()`（`usart.cpp:128`），`readSome()` 也抢同一把锁（`usart.cpp:141`）。115200 下 30 字节约 2.6 ms 尚可，但一旦对端不读、FIFO 满，`tcdrain` 可无限期持锁 → 50 ms 控制周期被拖死。
6. **双协议并存于同一条 tty**：发送用 `0xFF/0xFE` 30 字节新协议，`LinkMonitor` 仍按 `Signal2D{0x0E, is_linked}` 两字节读取（`gps_node.cpp:230-270`）。`WaitTillLinked`/`IsLinked` 因此永远拿不到"已连接"（除非下位机真的同时发 0x0E）。
7. **无接收侧校验**：`frame_valid()` 定义了但从未被调用（编译警告 `defined but not used`），`check_sum_of()` 只被测试用来验算。当前无上行，属"预留未用"；但它是 I1 的对称面，协议一加回传就必须立刻可用。

**P2 — 中，随迭代**

8. **`set_velocity(float, float)` 语义陷阱**：形参名叫 `linear/angular`，实际直接当摇杆量填 `x/z`（`SerialChassis.cpp:109-117`）。传 0.5 会变成 0.5 stick（≈0.004 m/s），静默不动。
9. **`get_wheel_speed()` 恒返回 0**、`radar_msg` 的 `data_flag/nuc_flag` 不进帧——协议缺上行，属已知阻塞项，但调用方无感知。
10. **`gps_pp_test` 不可注入**：`SerialChassis serial_tst_chassis_1("/dev/ttyUSB0", 115200)` 是全局对象（`Gps_node.cpp:24`），进程启动即开串口、无参可绕，无法在 CI 或虚拟串口上跑。
11. **`radar_msg` 32 字节 vs 帧 30 字节**：结构体多 2 个 `data_flag/nuc_flag`。已用测试钉死，但接口层没有任何 `static_assert` 防误用。
12. **`PurePursuit` 已知算法缺陷**：以"最近离散点"为起点的前瞻循环，稀疏路径会锁死（`docs/pure_pursuit_deadlock.md`）。修法在文档里，但没有回归用例守着。

---

## 3. 测试方案

### 3.1 分层模型

```
L3  HIL  ── 真底盘、架空、限速          ← 每次上车前
L2  节点 ── ROS 假话题 + BT 单节点 tick  ← 每次改行为树/控制器
L1  字节流 ── socat 虚拟串口 + 脏数据注入 ← 每次改 SerialPort/协议
L0  纯函数 ── 毫秒级、确定性、CI 全绿     ← 每次提交
```

原则：**下层不绿，上层不上**。L0 的问题不要用上车去发现。

### 3.1.1 一键回归（2026-12-05 新增）

**`scripts/run-tests.sh`** —— 一条命令跑完全部离线检查并把结果归档：

```bash
scripts/run-tests.sh                 # 全跑（增量构建）
scripts/run-tests.sh --fresh-build   # 删 build/gps 全量重编，唯一的真·零警告检查
scripts/run-tests.sh --quick         # 跳过构建，改脚本时用
scripts/run-tests.sh --compare       # 跑完与上一份报告对比指标
scripts/run-tests.sh --list          # 列历史（test-reports/HISTORY.tsv）
```

它跑 7 个套件：`build`（零警告）/ `protocol`（L0 47 项）/ `selftest`（20 项）/
`ppsim`（PP 仿真）/ `gpsnode`（Gps_node 硬件在环，见 3.1.2）/ `static`（py+sh+C 语法）/
`audit`（一致性审计：死代码复活、双真值源、测试文件是否接入构建、编译链外头文件可编译性）。
可选 `--live` 只做实机前置预检，不启动任何东西。

每次运行落到 `test-reports/<时间戳>/`：`report.md`（人读）、`summary.json`
（机读 + `--compare` 用）、`env.txt`（git/diff 指纹/工具链/标定常数快照）、
`logs/*.log`（每套件完整输出）、`metrics.tsv`。`test-reports/` 已在
`.gitignore` 里——长期留档的结论请写进 docs/，不要指望归档目录进版本库。

退出码：`0` PASS 或仅 WARN，`1` 有 FAIL，`3` 仅 WARN 且加了 `--strict`。

### 3.1.2 Gps_node 硬件在环（2026-12-05 新增）

**问题**：`src/gps/src/Gps_node.cpp:25` 把 `SerialChassis serial_tst_chassis_1("/dev/ttyUSB0", 115200)`
放在**全局作用域**——进程一起来就开串口，没有参数、没有注入点，且该文件禁止修改。
所以「不接车就能测 Gps_node」要么靠改源码，要么靠截 `open()`。

**做法**：`src/gps/test/fake_serial.c` 编成 `LD_PRELOAD` 垫片，只把
`open("/dev/ttyUSB0", ...)` 的路径字符串换成 `$GPS_FAKE_SERIAL` 指向的 pty。
波特率、原始模式、`tcdrain` 全部走内核 pty 的真实语义，**测的是真二进制**。

```bash
scripts/test-gpsnode.sh              # 无硬件闭环跑一遍并归档
scripts/test-gpsnode.sh --replay --dir test-reports/<stamp>/gpsnode   # 重算旧结果
scripts/test-gpsnode.sh --live       # 只做真机预检，不动车
scripts/test-gpsnode.sh --live --yes-move   # 真发帧（车会动）
```

`scripts/gpsnode_sim.py` 负责另一半：开 pty、以 50 Hz 往 `/odom_map` 发 Odometry、
把收到的 30 字节帧按**源码里的换算常数**回算成速度并积分出「车会走到哪」。
闭环是必须的——Gps_node 每 50 ms 读 odom 重算，纯回放测的是另一条路。
换算常数与期望巡航速度都从 `SerialChassis.hpp` / `Gps_node.cpp` **现读**，
不在测试脚本里复制一份（第二真值源正是 `audit` 套件要防的）。

判定项（FAIL 级）：进程退出码 / 帧率 20 Hz / 帧全部合法（头尾校验和）/ 闭环到达终点 /
看门狗未误触发 / 巡航速度符合源码参数。WARN 级：`z` 分量恒为 0、辅助字段未填充。

**已知局限**：仿真用的是理想执行器（指令速度立刻兑现、无打滑无延迟）。它证明的是
「导航逻辑 + 协议编码 + 时序」自洽，不替代上车。真机模式（`--live --yes-move`）会把
pty 中继到真串口并旁路录帧，那时 odom 来自真实 FAST_LIO，到达判定自动跳过。

### 3.2 L0 纯函数层（已交付）

**工具**：`scripts/test-protocol.sh`（直接 g++，绕过 colcon，零 ROS 依赖）
**现状**：47/47 通过（2026-12-05；量纲项已按实测标定修正，不再有故意的 FAIL）。

| # | 用例 | 判据 | 结果 |
|---|---|---|---|
| 1 | 文档 8 组金标准报文 | 逐字节相等 | PASS ×8 |
| 2 | 帧长/帧头/帧尾 | `30 / 0xFF / 0xFE` | PASS |
| 3 | 校验 = `Σ[1..27] & 0xFF` | 与重算一致 | PASS |
| 4 | 标志位 8 种组合 | `[25]=route, [26]=block, [27]=error` | PASS ×8 |
| 5 | 校验不含帧头帧尾 | 改 `[0]/[29]` 不影响 | PASS |
| 6 | 校验 256 进位回绕 | `27×255 & 0xFF = 0xE5` | PASS |
| 7 | 单字节翻转可检出 | 校验必变 | PASS |
| 8 | float 小端位模式 | `1.0f → 00 00 80 3F` | PASS |
| 9 | `sizeof(radar_msg)=32 ≠ 30` | 钉死，防 `memcpy` | PASS |
| 10 | `encode()` 纯函数 | 同输入同输出 | PASS |
| 11 | 量纲与实测一致 | `0.197 m/s → 25 stick` | **FAIL（7.88）** |

**待补（T1，半天）**：

- `FrameAlign` 8 组断言接入（修完 `z` 后立即跑）；追加 `wrap_pi(±π)` 边界、`theta_cw` 累加不漂、`rebase_body_stick` 模长守恒。
- 限速方向保持：`(3,4)` 限到 1.0 后 `ratio = 3/4`（已含）；追加 `max_speed=0`、负速度、`hypot=0` 的除零保护。
- `PurePursuit` 死锁回归：用 `docs/pure_pursuit_deadlock.md` 的 4 点稀疏路径断言"速度不翻转、能到终点"。
- 输入健壮性：`NaN/±Inf` 进入 `encode()` 时如何处理（协议说板子端 NaN 归零，上位机**不应主动发**）——需要明确是 clamp 还是拒发。

### 3.3 L1 字节流层（半天）

**工具**：`socat` 造一对虚拟串口（本机已装）。

```bash
socat -d -d pty,raw,echo=0,link=/tmp/gps_tty,perm=666 pty,raw,echo=0,link=/tmp/gps_host,perm=666
# 被测程序开 /tmp/gps_tty；测试端读写 /tmp/gps_host
```

| # | 用例 | 注入 | 判据 |
|---|---|---|---|
| 1 | 整帧到达 | 发 `set_velocity(msg)` | 对端 10 ms 内收到**恰好 30** 字节，无粘包/拆分 |
| 2 | 连续帧时序 | 50 ms 周期发 200 帧 | 200 帧全到，无丢帧，帧间间隔 P99 < 60 ms |
| 3 | 对端不读（背压） | 暂停读 2 s | 写不永久阻塞；记录 `writeExact` 耗时 |
| 4 | 半帧/脏数据 | 对端写 3 字节垃圾 | `LinkMonitor` 不错位、不崩、能重同步 |
| 5 | 拔插 | `closePort()` / 重开 | `isOpen()` 正确翻转，写入返回 false 不崩 |
| 6 | 权限/不存在设备 | 开 `/dev/nonexistent` | `lastError()` 有可读文案，`openPort()` 返回 false |
| 7 | 波特率错配 | 对端 9600 | 无死锁，降级为乱码但不崩 |

**判定产出**：`strace -T -e trace=write,tcdrain` 抓每次写的耗时分布；这是 I3 的直接证据。

### 3.4 L2 节点层（1 天）

**(a) Sensor 测试**（gtest + rclcpp，无需硬件）

- 发 1 帧 odom + 1 帧 imu → `lastFrame()` 非空，`pose_stamp_ns` 正确。
- 只发 odom → `isStale()` 必为 true（这是设计意图：单路不可用）。
- odom 停发 300 ms、imu 持续 → `isStale(200ms)` true（取较旧者）。
- `header.stamp = 0` → 回落本地时间，`isStale` 不误判。
- `currentYaw()`：给 `(0,0,sin(θ/2),cos(θ/2))` → 期望 θ；含 ±π 跨界与 `ori_w<0`。

**(b) BT 单节点测试**（差量最小、收益最大）

用 `factory.createTreeFromText()` 逐个跑，不依赖真串口——需先把 `AppContext::motion_port`
换成 `IChassis` 抽象（**这是本方案唯一要求的架构改动**，见 §4）。34 个注册节点中优先覆盖：

| 节点 | 断言 |
|---|---|
| `TimedVelocityAction` 派生类 | `onStart` 发命令且置 RUNNING；`duration_ms` 到期返回 SUCCESS 并发停帧；`duration_ms<=0` 抛错 |
| `WaitTillLinked` | 假 `ILinkStatus` 置 linked → SUCCESS；不置 → 超时 FAILURE，且期间持续发停帧 |
| `AdjustPosition` | 误差 <0.1 rad 收敛；`target_yaw` 端口读失败时**不得残留上次目标**（已知缺陷）；高速穿过目标不提前 SUCCESS |
| `MoveToLocation` | 五阶段（TURN_X→DRIVE_X→TURN_Y→DRIVE_Y→DONE）状态转移；25 s 全局超时 |
| `IsAtLine1/2/3` | 边界点位恰好落在阈值上时的判定 |

**(c) 行为树整体**：用 `tree.xml` 当前流程做一次 tick 序列回放，断言"每 50 ms 至少一帧发出、无 200 ms 静默"。

### 3.5 L3 硬件在环（每次上车前，30 分钟）

| # | 项 | 方法 | 判据 |
|---|---|---|---|
| 1 | 架空转向检查 | 轮子离地，逐条发 8 组金标准帧 | 四个轮向与文档一致 |
| 2 | 量纲标定 | 发 `x=25` 持续 1.5 s，前后各静止 1 s 取均值 | 位移 ≈ 0.197 m/s；否则更新 `stick_per_mps` |
| 3 | `theta_cw` 标定 | 同上取 `atan2(dy,dx)` | 重复 3 次，波动 < ±5°；**每次开机重标** |
| 4 | 坐标系闭环 | 发 map +x，看车是否真沿 map +x | 偏差 < 15°；否则查 `theta_cw` 与 `rebase` |
| 5 | 限速 | `max_speed=1.2` 下发 3 m/s | 实测封顶且方向不变（不掰成 45°） |
| 6 | 200 ms 看门狗 | 停发 | 车 200 ms 后回落遥控器，不失控 |
| 7 | 急停 | `emergency_stop()` | 车停；串口侧抓到最后帧为全零 |
| 8 | 原地转向验证 | 发 `z=100`，用 IMU 核对 | **必须验证车真的转了**——固件 `CHASSIS_YAW_HOLD=1` 时 `z` 会被静默丢弃（`FrameAlign.hpp:87-102` 记载的坑） |
| 9 | 长稳 | 连续 30 min 20 Hz | 无丢帧、无温度/丢包劣化、内存不涨 |

### 3.6 故障注入矩阵（贯穿 L1–L3）

| 故障 | 注入点 | 期望行为 | 当前风险 |
|---|---|---|---|
| 串口断开 | 拔 USB | 写返回 false，日志可见，**车停** | 未验证 |
| 下位机不回 | 对端静默 | 不阻塞控制循环；`is_linked` 判 false | `tcdrain` 可能挂死 |
| odom 断流 | 停发话题 | `isStale` → 停车 | 需确认 BT 层是否真的消费了 `isStale` |
| 时钟跳变 | 手动改系统时间 | 用 `steady_clock` 的路径不受影响 | `Sensor::isStale` 用 `now()`（ROS 时间），会跳 |
| NaN 姿态 | 发 NaN 四元数 | 不产生 NaN 帧下发 | 未验证 |
| 进程崩溃 | `SIGKILL` | 200 ms 后下位机回落 | 依赖固件，需实测 |
| 双写者 | 两个进程开同一 tty | — | 无独占锁（无 `TIOCEXCL`），会互相踩 |

---

## 4. 唯一要求的架构改动

为了让 L2 可测，`AppContext` 的 `motion_port` 从 `shared_ptr<SerialPort>` 换成
`shared_ptr<IChassis>`（接口已存在，`IChassis.hpp` 已定义 `set_velocity/emergency_stop/get_wheel_speed`）。
BT 节点不直接写串口字节，而是调 `IChassis`。

收益：L2 可以塞一个 `FakeChassis` 记录所有下发帧，无需 pty、无需硬件；
顺带把 `Pose2D` 存量调用点（`gps_node.cpp` 里 `sendCommand(Pose2D)`）与新协议解耦——
这正是 `AGENTS.md` 待办里写的迁移方向。

风险：需要动 `gps_node.cpp`（**只增不改 Gps_node.cpp**）。若暂不动，L2 退化为"只测纯逻辑部分"。

---

## 5. 验收门槛

一个版本可以上车，必须同时满足：

1. `scripts/test-protocol.sh` **30/30**（含量纲一致）。
2. L1 用例 1/2/6 全绿：整帧到达、200 帧不丢、错误设备有可读报错。
3. L2 `Sensor` 5 组 + `TimedVelocityAction` 3 组全绿。
4. L3 架空项 1/6/7 通过；`theta_cw` 标定波动 < ±5°。
5. `writeExact` 的 P99 耗时 < 10 ms（`strace -T` 实测），否则先修锁。

---

## 6. 执行顺序

| 阶段 | 内容 | 工时 | 阻塞关系 |
|---|---|---|---|
| T0 | 修 `FrameAlign.hpp:222` 的 `z`；把 `test_frame_align.cpp` 接进 CMake | 0.5 h | 无 |
| T1 | 把 `encode()`/`checksum_of()`/`frame_valid()` 从 `SerialChassis` 私有实现抽到 `Chassis/Protocol.hpp`（双份实现已随 `src/Test/` 移出编译链消失，这步只剩「可单测」的收益）；统一量纲真值源（删 `world_vel_to_stick` 或改为 126.9） | 1.5 h | T0 |
| T2 | 补 L0 用例（FrameAlign 接入、PurePursuit 回归、NaN/Inf） | 4 h | T1 |
| T3 | L1 pty 测试 + `strace` 时序基线 | 4 h | T1 |
| T4 | `AppContext` 换 `IChassis`；L2 Sensor + BT 单节点测试 | 1 d | T1 |
| T5 | L3 架空 + 标定 + 长稳 | 0.5 d | T2–T4 |

T0+T1 是当天就能完成的，做完之后"发出去的东西对不对"就从"靠文档和记忆"变成"靠 CI"。
