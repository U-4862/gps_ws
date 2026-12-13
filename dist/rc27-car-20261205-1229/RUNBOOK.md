# 实车测试脚本快照 — 2026-12-05 12:29:28 CST

这是**按下述参考时间点**取的真机脚本包，不是当天晚上的路径跟踪那套。

参考时间 `2026-12-05 12:29:28` 对应的事件（来自会话 `session-0d0da02b`）：
`cp /tmp/clearance_polar.py scripts/clearance.py` —— 也就是**标定 + 净空扫描**这一轮工具
恰好落盘的时刻。同一时刻在用的另外两支是 `calib-speed.py`（11:58 落盘）与
`calib-wz.py`（12:27:09 落盘）。三个文件的 mtime 之后都没再变过，所以包内脚本就是那一刻的版本。

| 文件 | 落盘时刻 | 作用 |
| --- | --- | --- |
| `scripts/calib-speed.py` | 12-05 11:58 | 线速度标定：发已知摇杆量，用 odom 量位移，反算 stick ↔ m/s |
| `scripts/calib-wz.py` | 12-05 12:27:09 | z 通道（角速度）验证：发 wz，用 odom 偏航增量判 z 是否被固件吞掉 |
| `scripts/clearance.py` | **12-05 12:29:28** | 极坐标净空图：每个方位最近障碍有多远（撞墙教训后的开跑前检查） |

---

## 1. 前置

```bash
source /opt/ros/humble/setup.bash
source /home/w/ws_livox/install/setup.bash      # 必须先 livox 再 fastlio
source /home/w/fastlio/install/setup.bash
```

- 雷达 `192.168.1.123` 可达：`/livox/lidar` 10 Hz、`/livox/imu` 200 Hz
- FAST_LIO 在跑：`/Odometry` 10 Hz
- `/dev/ttyUSB0` 存在、属主 `root:dialout`、`fuser` 空闲（**一条 tty 只能一个读者**）

## 2. 跑的顺序

```bash
# 终端 A：雷达
ros2 launch livox_ros_driver2 msg_MID360_launch.py

# 终端 B：FAST_LIO（配置用本仓库的）
ros2 launch fast_lio mapping.launch.py \
  config_path:=$HOME/projects/projects/gps_ws/config config_file:=fastlio_mid360.yaml

# 终端 C：先确认四周净空，再标定
scripts/clearance.py --frames 60 --out /tmp/clearance.png

scripts/calib-speed.py --dry-run                              # 只验 odom/串口通不通
scripts/calib-speed.py --bursts 20,40,60 --secs 3 --live       # 线速度多点
scripts/calib-wz.py --live --bursts 0,50,-50,0 --secs 2        # 零指令对照
scripts/calib-wz.py --live --bursts 50,-50,100,-100,150 --secs 3
```

## 3. 每个脚本怎么读结果

**`calib-speed.py`** — 关键设计：整段标定串口**一直在线**，burst 之间发零速帧；否则
200 ms 无帧下位机回落遥控器、重初始化世界系，每个 burst 的“世界 +x”都指向不同方向。
位移取自 odom 的**路径长度积分**（不是起止位移），因为偏航在抖、瞬时方向会转。
退出码：`0` 正常、`1` odom 没到、`2` 参数/串口问题。

**`calib-wz.py`** — 判读表：

| 现象 | 结论 |
| --- | --- |
| burst 前后偏航差 ≈ 0 | 固件把 z 吞了（yaw hold 占着航道） |
| 偏航差有量级、符号与 wz 一致 | z 通了 |
| 偏航差与 wz 反号 | 符号约定反了 |

**`clearance.py`** — z 直方图峰值找地面 → 只留 `[0.10, 1.20] m` 车高带 → 剔除 0.60 m
自车半径 → 按 5° 分箱取最近障碍；输出极坐标图 + 方位/净空/判定表
（`DANGER < 1 m` / `tight < 2 m` / `open`）。

## 4. 当天得出的数（`docs/calibration.md`，18:20 定稿版）

| 量 | 值 |
| --- | --- |
| 线速度斜率 | **k_lin = 95.5 stick/(m/s)**（旧值 122.5 已废弃：2.5 s 突发的尾部没到稳态） |
| 线速度死区 | **10.9 stick**（软死区：13.1 仍以 0.011 m/s 蠕行） |
| 角速度 | **k_ω = 88.1 stick/(rad/s)**，死区 ≈ 16.6 stick |
| 换算式 | `stick = 95.5·v + 10.9`（v≠0）；`v = 0` 输出 0，不带偏置 |

代码落点：`src/gps/src/Chassis/SerialChassis.hpp:24-72`（`kWorldVelFullScale = 1.571f`，
斜率 150/1.571 = 95.5）。

## 5. 安全底线（当天撞过墙）

1. **净空预算** = `--secs × 预估速度`，宁短勿长；先低档（≤20 stick）确认方向再往上加；
2. 软件侧**没有真正的急停** —— `emergency_stop()` 只是发全零帧，撞了救不了，操作时必须
   在物理急停旁边；
3. `--dry-run` 先跑一遍，确认 odom 话题、串口、帧数都对，再 `--live`。

## 6. 和后来那套的关系

当天 20:00 以后又长出了另一条链（不在本包）：

- `scripts/path-follow.py`（21:44）—— 定速跑 `tst_path_1`，`--calibrate` 自动实测装配偏角 ψ，CSV 落盘
- `scripts/judge-run.py`（12-07 22:28）—— 读 CSV 或 rosbag 逐帧判车（速度/停顿率/抖动/滑移角/横偏）
- `scripts/chassis-jog.py` / `chassis-scan.py` / `check-serial.sh` —— “车不动”时的开环点动与串口体检

要跑**路径**用那套；要**标定与安全开场**用本包。
