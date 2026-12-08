# Gps 测试 + bag 录制（一键）

入口：`scripts/gps-test-bag.sh`。它把「跑一次 gps 测试」和「同一时间窗内录一份 rosbag」
拼成一条命令，并保证 recorder 先起、测试后跑、结束时用 SIGINT 干净收尾，最后校验
`metadata.yaml` / 消息数并生成合并报告。

## 为什么需要它

分开跑很容易踩三个坑：

1. **先跑测试后开录**：recorder 冷启动要 1–2 s（DDS 发现 + 建订阅），前期的帧全丢。
2. **先录 `-a` 全量**：`/tf`、点云主题一起进来，一分钟就几个 G，真正的 50 Hz odom 反而难找。
3. **Ctrl-C 杀 recorder**：`SIGKILL` 下不会写 `metadata.yaml`，bag 目录在但 `ros2 bag info`
   报错、不可回放。本脚本固定用 `SIGINT` → 等 20 s → 才升级 `TERM`/`KILL`。

## 用法

```bash
scripts/gps-test-bag.sh                          # 无硬件（sim）：测试 + 录 /odom_map
scripts/gps-test-bag.sh --live                   # 真机预检，不动车
scripts/gps-test-bag.sh --live --yes-move        # 真机测试 + 录 bag（车会动）
scripts/gps-test-bag.sh --node --duration 120    # 跑生产节点 gps_node 录 2 分钟
scripts/gps-test-bag.sh --topics /odom_corrected,/livox/imu,/cmd_vel
scripts/gps-test-bag.sh --compress               # zstd，省盘
scripts/gps-test-bag.sh --bag-dir /data/bags/run1
```

| 参数 | 作用 |
|---|---|
| `--sim` | 默认。pty 垫片 + 仿真 odom 跑真二进制 `gps_pp_test` |
| `--live` | pty 中继到 `/dev/ttyUSB0`，跑 `gps_pp_test`；不加 `--yes-move` 只做预检 |
| `--node` | 直接跑 `gps_node`（行为树整链），`--duration` 为录制时长（默认 60 s） |
| `--topics a,b,c` | 覆盖默认白名单 |
| `--duration S` | `--node` 的录制时长，或给 `--sim/--live` 的整轮超时 |
| `--timeout S` | 转发给 `test-gpsnode.sh` 的单测超时（默认 50 s） |
| `--compress` | `--compression-mode file --compression-format zstd` |
| `--bag-dir DIR` | bag 落到别处（默认 `test-reports/<stamp>/bag`） |
| `--strict` | 转发给 `test-gpsnode.sh`：仅告警时也退 3 |
| `--quiet` | 只打结论 |

默认白名单：`/odom_corrected /Odometry /odom_map /livox/imu /cmd_vel /tf /tf_static /joy`。
不存在的 topic 不必删——recorder 会等着，一直没出现就等于没录到，报告里那条 topic 不出现。

## 产物

```
test-reports/<stamp>/
├── gpsnode/            测试自身归档：report.md / frames.csv / summary.json
├── gpsnode-run.log     测试的控制台输出
├── bag/                rosbag2（sqlite3），metadata.yaml 在
├── bag.log             recorder 原始日志（"Recording..." / "Subscribed to ..." 都在这）
├── bag-info.txt        ros2 bag info 原文
└── bag-report.md       合并结论：bag 有内容 / metadata 存在 / 测试结论
```

`test-reports/` 已在 `.gitignore` 里，属于本地产物；需要长期留档就写进 `docs/`。

## 退出码

| 码 | 含义 |
|---|---|
| 0 | 测试 PASS，bag 至少一条消息 |
| 1 | 测试 FAIL（bag 本身可能可用） |
| 2 | 前置条件不满足（没 source ROS / 没构建 / 串口占用） |
| 3 | `--strict` 下仅有告警 |
| 4 | bag 不可用：`metadata.yaml` 缺失或 0 条消息（测试结论另算） |

## 关键边界

- **bag 里没有串口帧。** 真正发给底盘的 30 字节 `radar_msg` 只走 `/dev/ttyUSB0`，
  ROS 图上没有。要复盘指令本身，看测试归档的 `gpsnode/frames.csv`（逐帧全字段），
  bag 里是对齐用的位姿源和 IMU。要让指令也进 bag，得让节点额外发一个 debug topic ——
  那是改 `gps_node.cpp` 的事，不在本脚本范围。
- **recorder 先起是刻意的。** `gpsnode_sim.py` 的 `/odom_map` 在 bag 启动时还不存在，
  recorder 会保持 discovery 直到它出现。实测几乎不丢：sim 一轮 bag 里 656 条 / 13.1 s，
  而测试自身是 13.244 s / 260 帧，差的 0.14 s 就是订阅建立的时间，且 `frames.csv`
  从第一帧就有。
- **只支持 `sqlite3` storage。** 本机没装 mcap 插件；`--compress` 用的是 zstd 文件级压缩。
- **一条 tty 一个读者。** `--live/--node` 会先 `fuser` 查占用，占着就直接退 2，避免和
  `xbox_drive.py`、SLAM 桥抢串口。

## 回放

```bash
ros2 bag info  test-reports/<stamp>/bag
ros2 bag play  test-reports/<stamp>/bag        # 默认按原时间戳回放
ros2 bag play  test-reports/<stamp>/bag -r 2   # 2 倍速
```

回放时注意：真实 `gps_node` 同时在跑会争抢 `/odom_corrected`，把节点停掉再用
`--remap /odom_map:=/odom_corrected` 做离线复算。

## 串口体检（上车前先跑）

`scripts/check-serial.sh` 只读不写（只做 termios 设置 + `read()`，不发任何字节，车不会动），
一条命令把「设备在不在 / 谁占着 / 权限 / 实际波特率 / 有没有回传 / 回传能不能解码」查一遍。

```bash
scripts/check-serial.sh                  # /dev/ttyUSB0，115200，读 1 s
scripts/check-serial.sh --read 3         # 读久一点，看有没有稀疏心跳
scripts/check-serial.sh --force           # 设备被节点占着也读（会抢字节，仅调试）
scripts/check-serial.sh --json            # 机器可读，给 CI / 脚本用
```

退出码：`0` 设备可用、`1` FAIL、`2` 参数错、`3` 仅 WARN（`--strict` 时升 1）。

两个必须知道的判据：

- **回传 0 字节现在是 WARN 不是 FAIL**。新协议上行帧还没实现（`AGENTS.md` 待办），
  下位机本来就不发东西；等上行帧定下来再改成 FAIL。
- **实际波特率**这一项会 `tcsetattr` 后回读 `ispeed/ospeed`。回读不是 4098（`B115200`）
  就说明内核没接受——多半是调用方把裸数字 `115200` 当成了 `speed_t` 传进去。

### 已修复：`gps_pp_test` 的波特率没设上

`src/gps/src/Gps_node.cpp:25` 写 `SerialChassis serial_tst_chassis_1("/dev/ttyUSB0", 115200);`，
而 `SerialChassis` 的构造参数是 `unsigned int baudrate`，最终喂给 `SerialPort` 的
`speed_t baud_rate`。Linux 上 `B115200 = 4098`，不是 115200：`cfsetospeed(&tty, 115200)`
返回 -1，`usart.cpp:42` 又不检查返回值，于是端口保持打开时的默认速率（通常是 9600/38400），
**不是 115200**。实测对照：

```
B115200=4098  裸 115200=115200
裸数字 115200: cfsetospeed(115200)=-1 cfsetispeed=-1 -> 实际 ispeed=15 ospeed=15
B115200:       cfsetospeed(4098)=0   cfsetispeed=0   -> 实际 ispeed=4098 ospeed=4098
```

同一份代码里 `gps_node.cpp:2525` 用的是 `SerialPort(motion_port_path, B115200, 0, 0)`，
所以**生产节点是对的，只有 `gps_pp_test`（`Gps_node.cpp`）这条真机路径是错的**。
`Gps_node.cpp` 不许改，所以修在 `SerialChassis` 一侧（已落地）：

- `src/gps/src/Chassis/SerialChassis.cpp` 加了 `to_speed_t(unsigned int)`：`9600/19200/38400/57600/115200/230400/460800/921600`
  这些裸数字换成对应的 `Bxxxx`，其余原样透传（已经是 `speed_t` 的调用方不受影响）。
- `src/gps/src/SerialPort/usart.cpp` 在 `tcsetattr` 之后回读 `ispeed/ospeed`：不一致就
  写 `last_error_` 并让 `openPort()` 返回 false——「波特率没设上」从静默失败变成可见错误。

实测（pty 探针，构造 `SerialChassis(path, 115200)` 后从另一端 `tcgetattr`）：

```
发帧前: open=1 err=
回读:   ispeed=4098 ospeed=4098 (B115200=4098)     ← 裸数字 115200 已被规范化
无效值 999999: open=0 err=baud not applied on /dev/pts/4: want speed_t 999999 ...
```

## 开环点动底盘（不依赖 ROS / odom）

`Gps_node`（`gps_pp_test`）订阅 `/odom_map`：没 odom 时它在 `!snap` 分支直接 `continue`，
30 s 一帧都不发，只在退出时补一帧停车帧——所以「上游没起」时跑 live 测试必然是 0 帧。
想先确认「串口通、协议对、底盘能动」，用开环点动，绕开整条 ROS 链：

```bash
scripts/chassis-jog.py --dry-run                     # 只打印 30 字节帧
scripts/chassis-jog.py                               # 默认 --stick 25，前进 1.2 s（约 0.15 m/s）
scripts/chassis-jog.py --stick 40 --duration 1.5     # 稍快，仍在安全区间
scripts/chassis-jog.py --stick 150 --allow-full      # 满量程（实车过快，需净空 2 m）
scripts/chassis-jog.py --axis y --stick 50           # 横移
scripts/chassis-jog.py --axis z --stick 100          # 自转
# 直接发文档里的现成报文，绕开自己的量纲换算（排查时最可信）
scripts/chassis-jog.py --hex "FF 00 00 48 42 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 8A FE" --duration 4
```

量纲以 `Docs/xcom_测试报文.txt` 为准：摇杆满量程 `±150` 对应**目标世界速度** `±3.75 m/s`，
板上还有 CH[8] 快慢档缩放（慢档 6.0 / 快档 12.0）。

**2026-12-05 21:00 首次真机联调结论（重要）：**

- 链路通了。此前一连串「不动」是**接线问题**（用户自述「刚才有连线问题」），不是编码问题：
  同一套字节在接线修好后立刻见效。
- **150 满量程太快**。实车在慢档下 150 约 1.2 m/s，1 秒就能冲出 1 米多，场地要净空。
  现在 `chassis-jog.py` / `chassis-spin.py` 都加了硬闸：摇杆量 > `60` 直接拒发（退出码 2），
  必须显式 `--allow-full`。默认值从 50 降到 `STICK_SAFE = 25`。
- **工作区间 11～60**（约 0.1～0.5 m/s）。闭环点对点巡航用的是 `stick = v*95.48 + 10.9`，
  `0.15 m/s → 25.2`、`0.20 m/s → 30.0`，所以默认 25 正好是测试脚本用的巡航速度。
- 摇杆 < 10.9 是死区（校准零点偏置），底盘不动属正常，不是故障。
- `z` 轴另有坑：`CHASSIS_YAW_HOLD=1` 且陀螺仪有效时下位机会静默丢弃 z，原地转不生效，
  所以「Wz 发出去车不转」不能反推链路不通。

`--speed` 仍在（按 ±3.75 换算），但排查时优先用 `--stick` 或 `--hex`。

要点：

- 波特率用 `termios.B115200`（=4098），并在 `tcsetattr` 后回读校验——同一个坑不踩第二遍。
- 实测标定是 `stick = v × 95.48 + 10.9`（见 `Docs/calibration-speed.md`），
  不是文档名义的 `v / 3.75 × 150`；`0.15 m/s → 25.2`。低于死区 `10.9` 底盘不动，脚本会提前警告。
- Ctrl-C / 异常退出都会补发停车帧；总位移 ≈ `speed × duration`，先架空轮子或清空前方。
- 车不动时优先照 `Docs/xcom_测试报文.txt` 第六节查，尤其是**遥控器失联保护**：
  遥控器没开机/没对频时下位机直接刹车，小电脑发什么都不动；其次是共地与 TX/RX 交叉，
  再次是 CH[8] 快慢档。串口本身无法自证（新协议只有下行，`chassis-scan.py` 扫
  8 档波特率 × 4 种 DTR/RTS 电平，回传恒为 0 字节是正常的）。

## 真机测试要 /odom_map 有发布者

`scripts/test-gpsnode.sh` 和 `scripts/gps-test-bag.sh` 现在都在 `--live/--node` 之前查
publisher 数量，为 0 直接退 2 并给出补链路的命令，避免再空跑 30 s：

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
ros2 launch fast_lio mapping.launch.py     # 发 /Odometry、/livox/imu
python3 scripts/odom_to_map.py             # /Odometry -> /odom_map（纯透传，只改 frame_id）
ros2 topic hz /odom_map
```

`scripts/odom_to_map.py` 只搬字节、不做坐标变换，也不需要 TF；要回环修正后的位姿就用
slam_bridge 的 `odom_relay`（它要求 `map -> body` TF 就绪，没起 slam_toolbox 会一直丢）：

```bash
ros2 launch slam_bridge slam_bringup.launch.py odom_out_topic:=/odom_map
```

想故意空跑（例如只为了拍一段 bag）：`--allow-no-odom`。

## 一键完全关闭（每轮测试前必跑）

`a.sh` 家族的脚本散着跑，很容易漏关 —— **FAST_LIO 漏关一个，`/Odometry` 就会有
两个发布者（各 10 Hz，合起来 20 Hz）**，`odom_to_map` 交替转发，位姿在两个
"平行地图"之间来回跳。表现：车明明在直走，odom 位置瞬移 1 m，纯追踪于是疯狂
打转、末端绕圈、永远判不了到达。

```bash
bash scripts/kill-all.sh --dry-run    # 先看会杀谁
bash scripts/kill-all.sh              # 雷达驱动 + FAST_LIO + relay + 测试脚本 + 底盘节点
bash scripts/kill-all.sh --all-ros    # 连所有 ros2 launch/run 和 daemon 一起清
bash scripts/kill-all.sh --keep-lio   # 只停测试脚本，保留雷达/LIO（挪车后仍要重开 LIO）
```

退出码 0 = 清干净，1 = 有残留（脚本会把残留 PID 打出来）。

清理顺序是**先 `TERM` 包装层（`ros2 run` / `ros2 launch`）再 `TERM` 真身，等 1.8 s
再 `KILL`**，避免包装层在被杀前又拉起子进程。收尾会检查 `/dev/ttyUSB0` 是否释放。

注意两点：

- 进程杀完，`ros2 topic list` 里可能还挂着 `/livox/lidar`、`/odometry` 之类幽灵条目，
  那是 **ros2 daemon 的 DDS discovery 缓存**，不是活进程。`--all-ros` 会
  `ros2 daemon stop` 清掉；不放心就手动 `ros2 node list` 确认是空的。
- 脚本里的 `pkill -f` 模式**不要**写成会和调用它的 shell 命令行自己匹配的形式。
  手动敲的时候用 `pkill -f '[f]astlio_mapping'`（方括号让它匹配不到自己那条命令行）。

重起顺序（三条命令，第二条必须等第一条打出 `IMU Initial Done` 再跑）：

```bash
setsid bash -c 'source /home/w/ws_livox/install/setup.bash && exec ros2 launch livox_ros_driver2 msg_MID360_launch.py' >/tmp/gpsup/livox.log 2>&1 &
setsid bash -c 'source /home/w/scurmlio_ws/install/setup.bash && exec ros2 run fast_lio fastlio_mapping --ros-args --params-file /home/w/projects/projects/gps_ws/config/fastlio_mid360.yaml' >/tmp/gpsup/lio.log 2>&1 &
setsid python3 scripts/odom_to_map.py >/tmp/gpsup/relay.log 2>&1 &
```

复核单流：

```bash
ros2 topic info /Odometry | head -3     # Publisher count 必须是 1
ros2 topic hz /odom_map                 # 必须 10 Hz 左右，std dev < 1 ms
```

**挪车之后一定要重开 FAST_LIO**（`kill-all.sh` → 重起），因为 odom 原点在启动
那一刻；而 `path-follow.py` 每次起动都会实测 ψ（`--calibrate`），不用再手记角度。
