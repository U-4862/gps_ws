# AGENTS.md

This file provides guidance to Codex (claude.ai/code) when working with code in this repository.



## 修改边界（2026-12-13 语义收敛）

***不要修改我的Gps_node.cpp!!!!!!!!! *** ← 说的是**小写**那个旧文件

**一句话分工**：实现只写 `src/gps/src/Gps_node.cpp`（大写 `G`）；`src/gps/src/gps_node.cpp`（小写 `g`）
与 `src/gps/tree.xml` 是**只读参考，且已不在编译链里**。

- **唯一实现文件**：`src/gps/src/Gps_node.cpp`。行为树 / 时间状态机 / 路径逻辑都在这里写。
- **只读参考**：`src/gps/src/gps_node.cpp`（小写）、`src/gps/tree.xml`。
  按用户 2026-12-13 的指示「完全放弃」，两者**已从 `src/gps/CMakeLists.txt` 移出编译链**：
  文件保留在磁盘上仅供查阅，不参与构建、不参与 install。
  - 连带事实：本包**唯一可执行目标 = `gps_pp_test`**（`ros2 run gps gps_pp_test`）。
  - 连带事实：`find_package(behaviortree_cpp)` / `ament_index_cpp` 随旧目标停用（CMakeLists 里是注释状态）。
- **复用旧逻辑**（`TimedVelocityAction`、`MoveToLocation`、`GrabKFS`、`AvoidKFS` 等）：先在旧文件里读懂，
  再在 `Gps_node.cpp` 里重写；**不改旧文件**。
- **要复活旧节点**：先经用户确认，并补回 `add_executable(gps_node …)` / `ament_target_dependencies` /
  `target_link_libraries` / `install(TARGETS)`，以及那两个 `find_package`。
- **改构建（CMakeLists）、引依赖**：先出 diff 征得同意。
- 本规则优先于其它文档里的实现建议。

> 历史坑（因此才把旧节点踢出编译链）：旧 `gps_node` 目标的源列表缺 `src/Chassis/SerialChassis.cpp`，
> 整包构建在它那里链接失败 → `colcon` 的 install 阶段永不执行 → `install/` 里的 `gps_pp_test`
> 长期是旧二进制（2026-12-13 实测停在 12-05 21:13），跑测时静默使用旧代码。


# explain
使用中文解释

任何我提出的想法先按第一性原理给我判断，再查找best practice，动手之前注意CI/CD 要求 保证项目的可维护程度

用户可能会更换多个AGENT CoWorker 软件，动手前默认询问并查询现有的multi agent 环境

注意/tmp/ 中的真实数据 在/home/w/projects/projects/tmp_data 复制一份

## 实测数据保留（2026-12-13 用户要求）

每次真机实测**必须原始保留**下面两类，缺一不算完成：

1. **雷达原始数据**
   - `/livox/lidar`（点云）+ `/livox/imu` 必须进 bag：
     `scripts/gps-test-bag.sh --topics /livox/lidar,/livox/imu,/Odometry,/odom_map,/tf,/tf_static`
     （`gps-test-bag.sh` 的 `DEFAULT_TOPICS` 已包含这两条，改过别删）
   - 建图任务另存 PCD：跑完显式调 `/map_save` 服务（**Ctrl-C 不会保存地图**，
     见本文「先验地图保存」一节）
2. **起始信息**
   - 起点坐标（场地系）、车身摆放朝向、ψ 取值与注入的环境变量
     （`GPS_FRAME_DELTA_DEG` / `GPS_FRAME_DELTA_FROM_YAW`）
   - LIO 上电时刻与首个 odom 样本值（用来证明锚点就是摆放点）
   - 与该轮 bag 同目录落一份 `run.json`，字段名固定，便于后续脚本直接读

**落盘位置**：`/home/w/projects/projects/tmp_data/gps_runs/<YYYYMMDD>_<用途>/`
——`/tmp` 只作中转，收尾必须复制过去并逐文件核字节数；复制完源文件才可清理。

**收尾动作**：跑完必须主动提醒用户「`/tmp` 下的轨迹/雷达数据要不要存」，并给出
该轮数据的具体路径；未落盘不得下「走线好不好」的结论。

**怎么验这条规则生效**：见 `docs/data-retention.md`（V0 静态 → V1 无硬件回归 → V2 真机 → V3 归档，逐层判据 + 验收记录表）。

### live 跑测的录制断言（2026-12-13）

`scripts/live-run.sh --archive`（= `scripts/tst33 --live --archive`）的语义是**跑成必留证**，
但"留证"有前置条件。判定时必须先看退出码，再断言记录：

**分支 A —— 门禁全过（退出码 0 或 1）时，下列每一项缺一不可：**

| # | 必须存在 | 判据 |
| --- | --- | --- |
| A1 | `test-reports/tst3-live-<stamp>/bag/metadata.yaml` + `*.db3` | bag 可回放（`ros2 bag info` 不报错） |
| A2 | 同目录 `bag-info.txt` | `Messages:` 总数 > 0 |
| A3 | bag 内 `/livox/lidar` | 条数 **> 0**（雷达原始点云，事后复算的唯一依据） |
| A4 | bag 内 `/livox/imu`、`/Odometry` | 条数各 > 0 |
| A5 | 同目录 `run.json` | 含 `start_field_xy`、`expect_start_odom`、`speed_mps`、`timeout_s` |
| A6 | `frames.csv`（`test-gpsnode.sh` 产物） | 帧数 > 0，帧率 20 Hz 量级 |
| A7 | 加 `--archive` 时：`tmp_data/gps_runs/<stamp>_live/manifest.txt` | 末行 `verdict: PASS`，且 `source_files == dest_files` |

**分支 B —— 门禁未过（退出码 3）时：**

- 产物目录**允许为空**，此时**不得**声称"跑过一轮"或"数据已留"
- 也不得引用该目录下的任何指标（没有指标）
- 空目录本身就是证据：说明一帧未发

**已知边界（不是遗漏，写清楚免得误判）：**

1. `run.json` 的 `env.GPS_FRAME_DELTA_*` 默认是**空串** —— ψ 由 `test-gpsnode.sh` 在自己进程里
   export，父进程拿不到；要留 ψ 必须在跑测前显式 `export GPS_FRAME_DELTA_DEG=…`
2. 实车不产 `cmd.csv` / `ack.csv`（那是 `scripts/imu3-probe.py` 的产物）；实车"发了什么"只能由 `frames.csv` 证明
3. bag 话题列表里仍列 `/odom_map`（已无发布者，录 0 条属预期）——不要据此判"链路断了"

**一条命令自检：**

```bash
D=$(ls -dt test-reports/tst3-live-* | head -1)
echo "退出码看终端；下面三项决定 A 还是 B"
ls "$D/bag/metadata.yaml" 2>/dev/null && grep -E "^Messages:|livox/lidar" "$D/bag-info.txt"
ls "$D/run.json" 2>/dev/null
```


**脚本索引**：`scripts/` 下 22 个脚本按用途归口见 `docs/scripts-inventory.md`（§1「我要干什么 → 用这个」是唯一入口，别按文件名猜）。

## 相关工作空间

- **slam_ws** (`/home/w/slam_ws`) — SLAM 建图和回环检测工作空间
  - 包含 `slam_bridge` 包，用于运行 slam_toolbox 和点云到激光扫描的转换
  - 地图保存目录：`/home/w/slam_ws/maps/`（目前为空）
  - 配置文件：`src/slam_bridge/config/slam_toolbox_params.yaml`

- **lower_ws** (`/home/w/projects/projects/lower_ws`) — **下位机（底盘）固件**工作区
  - 当前唯一工程：`lower_ws/dm_demo`（STM32 + FDCAN，CubeMX `R1.ioc` + Keil `MDK-ARM/R1.uvprojx`，达妙 DM-MC-Board02 电机开发板）
  - 代码分层：`app/`（`chassis_control`、`uper_control`、`path`、`fdcan_it`、`usart_it`、`my_main`）、`app_lib/`（`path_lib`、`uper_lib`）、`bsp/`、`Core/`、`Drivers/`、`Middlewares/`
  - **通信协议真相源在固件侧**：`lower_ws/dm_demo/doc/底盘小电脑通信协议_v1.0.md`（另有 IMU 帧 `底盘小电脑_IMU数据帧_v1.0.md`、生成脚本 `build_protocol_*.py`、`.docx/.txt` 同版本）
    - 已定义：上位机→底盘 30 字节帧（`0xFF` 头 / `0xFE` 尾 / 27 字节累加和）；底盘→上位机 **上电 4 字节初始化帧** + **每收一帧回 5 字节包** `AA <计数低> <计数高> <校验> BB`（校验 = `[1]+[2]` 取低 8 位）
    - 也就是说本文档「待办」里“新协议上行帧待定”**协议本身已有定义**，缺的是 `gps_ws` 侧实现；落地前先与固件当前版本核对计数帧与初始化帧的实际行为
  - 独立 git 仓库（`origin` → `ZihanZhang114514/dm_demo`），与 `gps_ws` 无共享构建；**默认只读参考**，要改固件先单独确认，不要在 `gps_ws` 任务里顺手改
  - 迁移清单：`lower_ws/dm_demo/迁移到TR工程_清单.md`（把本工程功能搬到 TR 工程的步骤，含 3508 角度环、CAN2 分支接线）



## 构建与运行

```bash
# 构建 (从工作空间根目录)
colcon build --packages-select gps

# 运行 SLAM 回环检测 (需先启动 livox 驱动和 FAST_LIO)
ros2 launch slam_bridge slam_bringup.launch.py

# 运行（本包唯一可执行目标；旧 gps_node 已移出编译链，见「修改边界」）
ros2 run gps gps_pp_test

# 真车一键跑 tst_path_3（含前置 gate / 录包 / 判读 / 归档）
scripts/run-tst3.sh --live --archive

# 只做编译检查不完整构建
colcon build --packages-select gps --cmake-args -DCMAKE_CXX_COMPILE_COMMANDS=ON
```

### arctan 路径闭环（TST_PATH_5，2026-12-19）

> 状态：代码已落地、`colcon build --packages-select gps` 编译通过，**未真机实测**。
> 开关：`src/gps/src/Gps_node.cpp` 顶部 `#define TST_PATH_5 1`（`TST_PATH_4 0`）。
> 回滚：`TST_PATH_5 0`、`TST_PATH_4 1`，重新构建；`test_path_4` 原样保留作基线。

- 只写 `src/gps/src/Gps_node.cpp`：`test_path_5()` + 本文件匿名 namespace 的参考点列、投影、控制律。
  **不动** `PurePursuit` 私有接口、小写 `gps_node.cpp`、`tree.xml`、`CMakeLists.txt`。
- 参考路径与 `test_path_4` 同一条 arctan（`s1=1.0077 w1=0.0347 s2=2.2737 w2=0.0414 S_END=2.666`），
  以起步第一帧 `/Odometry` 为原点**只平移不旋转**，按 1 cm 梯形积分成点列（约 268 点）。
- 控制律（20 Hz，`z=0` 不闭环航向，`delta=0` 与开环同坐标系）：
  - `s` = 参考点列弧长投影，窗口 `[s_prev−0.30, s_prev+0.50]` 单调约束；
  - `e` = 有符号横向偏差（>0 在路径左侧）；
  - `v_t = clamp(1.5·(2.666−s), 0.08, 0.45)`，`v = v_t·t − clamp(1.0·e, ±0.20)·n`，起步 0.3 s 斜坡。
- **不再用 `START_DELAY` 推 s**：位置由 odom 投影给出，起始蠕行由反馈吸收。
- 中止/保护：`|e|>0.25 m`、`s` 回退 `>0.10 m`、投影窗口内无参考段、
  odom 年龄 `>200 ms`（急停等待，连续 `>1 s` 中止）、总超时 20 s → 0.3 s 零帧 + `emergency_stop()`。
- 到达：`2.666−s < 0.05` 或终点距离 `< 0.05` → 0.3 s 零帧 + 急停，退出码 0；其余中止退出码 1。
- 控制量日志：`-p ctrl_log:=/path/ctrl.csv`（列 `t_s,x,y,yaw,s_proj,e,vt,vx,vy,stick_x,stick_y,state`）；不传则不写。
- 用法：`ros2 run gps gps_pp_test --ros-args -p port:=/dev/serial/by-id/<…> -p ctrl_log:=<路径>/ctrl.csv`
- `world_vel_to_stick` 的 10.9 死区按轴补偿后是仿射线性，**不再额外加死区逻辑**；`|v|<1e-6` 归零由既有实现负责。
- 验收（先读 `docs/tst4-arctan-run-20261219.md`：那一轮成功只有口述、没有 odom/日志落盘）：
  1. 同场地同起点，先 `TST_PATH_4` 开环 + bag 录一遍取基线，再 `TST_PATH_5` 闭环 + bag；
  2. bag 必含 `/livox/lidar,/livox/imu,/Odometry`，同目录落 `run.json`、`ctrl.csv`，归档到
     `tmp_data/gps_runs/<stamp>_closed/`（见「实测数据保留」）；
  3. 判据：到达且无中止；`s∈[0.2, 2.47]` 内 `|e|` RMS ≤ 开环基线且 ≤ 0.05 m、max ≤ 0.15 m；
     终点距离 ≤ 0.10 m；odom 断流时确实停车。
- 实测后在此补结果；未落盘不得下「闭环更好」的结论。

### Xbox 手柄监控（示例）

- 低延迟启动：`ros2 launch examples/xbox_joy_demo/joy_demo.launch.py`；GUI：`python3 examples/xbox_joy_demo/example.py`，按 `q` 退出。
- **手柄直控底盘**：`python3 examples/xbox_joy_demo/xbox_drive.py`（默认 dry-run 只打印，加 `--live` 才真发串口帧）。左摇杆 → x/y，右摇杆 X → z，RT 扳机临时提速 ×1.8，A 键使能、B 键急停，手柄失联 0.5 s 自动停车。`teleop_xbox.launch.py` 只发 `/cmd_vel`，本仓库没有任何节点把它转成 30 字节底盘帧，那条链路是断的——直控请用 `xbox_drive.py`。
- 需要 teleop 时用 `examples/xbox_joy_demo/teleop_xbox.launch.py`；不要和系统 `teleop_twist_joy` launch 同时跑，避免 `/joy` 双发布者。
- 硬件：Xbox Series X Controller（蓝牙，USB ID `045E:0B13`，`/dev/input/js0`，input name `bluez-hog-device`，uniq `ac:8e:bd:3c:ef:fc`）。
- `/joy`：8 轴（`jstest` 名称 `X,Y,Z,Rz,Gas,Brake,Hat0X,Hat0Y`）、15 键（`BtnA,B,C,X,Y,Z,TL,TR,TL2,TR2,Select,Start,Mode,ThumbL,ThumbR`）。
- `joy_node`：`device_id=0`、`deadzone=0.05`、`autorepeat_rate=100.0`、`coalesce_interval_ms=1`；实测约 54 Hz，间隔 10–21 ms。
- `teleop_xbox.launch.py` 用 `teleop_twist_joy/config/xbox.config.yaml`：`axis_linear.x=1`、`axis_angular.yaw=0`，scale 0.7/0.4，turbo 1.5，`enable_button=2`，`enable_turbo_button=5`，`publish_stamped_twist=False`。
- GUI 方向：`STICK_X_SIGN=-1.0`、`STICK_Y_SIGN=-1.0`；60 FPS，按 `q` 退出。

### 先验地图保存（FAST_LIO → PCD）

```bash
# 用本仓库的配置覆盖 map_file_path（默认写 /home/w/slam_ws/maps/prior_map.pcd）
ros2 launch fast_lio mapping.launch.py \
  config_path:=$HOME/projects/projects/gps_ws/config \
  config_file:=fastlio_mid360.yaml

# 建完图后保存（会校验文件并打印点数）
scripts/save-map.sh
scripts/save-map.sh --dry-run   # 只看会存到哪
```

关键事实（踩过的坑）：

- **Ctrl-C 不会保存地图**：`FAST_LIO_ROS2/src/laserMapping.cpp` 里累积
  `pcl_wait_save` 的整段代码被注释掉了，`main()` 退出时
  `if (pcl_wait_save->size() > 0 && pcd_save_en)` 永远不成立。
  上游 README 说会生成 `PCD/scans.pcd`，这份代码不是。
- 唯一落盘入口是 **`/map_save` 服务**（`std_srvs/srv/Trigger`）→
  `save_to_pcd()` → 写参数 `map_file_path`。
- `map_file_path` **必须绝对路径**。默认 `"./test.pcd"` 相对的是
  节点进程的当前目录（`ros2 launch` 时 = 你敲命令的目录）。
- 服务**不检查** `writeBinary` 返回值，写失败照样回 `success=True,
  message='Map saved.'`（静默失败），所以要用 `scripts/save-map.sh` 复核文件。
- 存的是 `pcl_wait_pub`，仅在 `map_en: true` 时按 1Hz 累积；且
  `dense_publish_en: false` 时存下来的是 0.5m 体素降采样图（更稀但更小）。

## 项目架构

这是一个 **ROS 2 Humble** 工作空间，通过串口向机器人底盘发送运动指令。机器人的运动逻辑由 **BehaviorTree.CPP** 行为树驱动。

### 核心组件

- **`Gps_node.cpp`（大写）** — **唯一在用的主程序入口**。初始化 ROS 节点、串口、`Sensor`（Odometry+IMU），跑 Pure Pursuit 折线跟踪
- **`gps_node.cpp`（小写）** — 旧行为树节点，**已移出编译链，只读参考**：初始化 ROS 节点、串口、`SensorNode`、注册行为树节点、`tickOnce()` 主循环（读它了解旧逻辑，但不要改它、也不要指望它被编译）
- **`usart.hpp/usart.cpp`** — 串口封装库 (`SerialPort`)，提供 `writeExact()` 和 `readSome()` 两个核心接口，自带互斥锁线程安全
- **`Map/map.h`** — 地图数据结构，包含通信协议枚举、`Location` 结构体和 `point_map` 点位地图（`Pose2D` 仅存历史，协议已弃用）
- **`tree.xml`** — 行为树定义文件，运行时从包的 share 目录加载

### 通信协议

> **Pose2D 协议已完全弃用。** 8 字节 `Pose2D`（header `0x0F` + x/y/z/pn/grip/up/down）
> 是旧下位机的运动帧，**不再是目标协议**：不要按它新增任何代码、行为树节点或
> 指令常量。`gps_node.cpp` 里存量的 `writeExact(&Pose2D)` 调用点属待迁移债务，
> 迁移方向见下面的新协议。

当前目标协议：**30 字节定长帧 `radar_msg`**（`Chassis/ChassisMsg.hpp` 定义结构体，
`Chassis/SerialChassis.hpp` 的 `chassis_protocol` 负责编解码）：

```
[0]      0xFF                帧头
[1..4]   x   (float 小端)     摇杆量，满量程 ±150 ↔ ±3.75 m/s
[5..8]   y   (float 小端)
[9..12]  z   (float 小端)
[13..16] translation_distance (float 小端, mm)
[17..20] high_err             (float 小端, mm)
[21..24] front_err            (float 小端, mm)
[25]     route_flag
[26]     transmit_block_flag
[27]     error_flag
[28]     校验和 = (Σ[1..27]) & 0xFF
[29]     0xFE                帧尾
```

坑：`radar_msg` 结构体 32 字节 ≠ 帧 30 字节；三个标志位在结构体里的顺序
（error / route / transmit）和协议顺序（route / transmit / error）**不同**，
禁止 `memcpy(&msg)` 直发；校验是**累加和**，不是 CRC-16。量纲换算用
`world_vel_to_stick()` / `stick_to_world_vel()`。

**下行只有「发」这一条通路，下位机串口回传（上行帧）尚未实现**，见「待办」。

`kStop` / `kForward` / `kTurnLeft` / `kTurnRight` / `kGrip` / `kTurn90Left` /
`kTurn90Right` 这些 `Pose2D` 常量（`gps_node.cpp` 顶部）属于已弃用协议，
只在存量代码里存在，新代码不要引用。

### 行为树节点

所有运动节点继承自 `TimedVelocityAction`（BT::StatefulActionNode），内置 "超时即停止" 逻辑：

- **`MoveForward`** — 继承 `TimedVelocityAction`，发送 x=1 的前进指令
- **`MoveToLocation`** — 继承 `TimedVelocityAction`，通过 `location` 端口接收目标点位名称，从 `point_map` 查找坐标，使用五阶段导航（TURN_X → DRIVE_X → TURN_Y → DRIVE_Y → DONE），包含 25 秒全局超时
- **`TurnLeft`** — 继承 `MoveToLocation`，重写 `onRunning()` 使用 `turnToFace()` 转向 M_PI_2（90° 左转）
- **`TurnRight`** — 继承 `MoveToLocation`，重写 `onRunning()` 使用 `turnToFace()` 转向 -M_PI_2（90° 右转）
- **`AdjustPosition`** — 独立节点（非 `TimedVelocityAction` 子类），将机器人旋转至绝对偏航角目标。端口：`target_yaw`（弧度，默认0.0）、`timeout_ms`（默认5000）。使用 PD 控制器：P 项基于 Odometry 偏航角误差，D 项通过 IMU `ang_vel_z` 阻尼，速度钳位：z ∈ [1, 20]，角度容差 0.1 rad。
  - 当前注意事项：`target_yaw_` 是成员变量，读取端口失败时可能残留上次目标；到达判据只看角度、不看角速度，可能在高速穿过目标时提前 SUCCESS；最小转速固定为 1，可能在容差边界抖振；Odometry yaw 与 IMU `ang_vel_z` 的坐标系/符号必须确认一致，否则 D 项会变成正反馈。

每个节点通过 `duration_ms` 端口控制执行时长（默认 260ms）。

### MoveToLocation 导航算法

五阶段顺序执行：
1. **TURN_X** — 使用 `turnToFace()` 转向目标 x 方向（0° 或 180°）
2. **DRIVE_X** — 使用 `driveToTarget()` 沿 x 轴移动直到距离 < 0.15m
3. **TURN_Y** — 使用 `turnToFace()` 转向目标 y 方向（±90°）
4. **DRIVE_Y** — 使用 `driveToTarget()` 沿 y 轴移动直到距离 < 0.15m
5. **DONE** — 停止，返回 SUCCESS

辅助方法：
- `quatToYaw()` — 四元数转偏航角
- `turnToFace(target_yaw, current_yaw, next_phase)` — 控制转向，容差 0.1 rad
- `driveToTarget(distance, next_phase)` — 比例控制驱动（P=10），速度钳位 ±20，容差 0.15m

### 地图 (Map/map.h)

`point_map` 是一个 `std::unordered_map<std::string, Location>`，存储命名点位及其 (x, y) 坐标：
- `restart_point` (0.0, 0.0)
- `weapon_chair` (1.0, 0.5)
- `home` (0.4, 0.0)
- `test1` (1.0, 0.8)
- `test2` (2.4, -1.5)

### AppContext

`AppContext` 结构体聚合全局共享资源（`motion_port` 串口指针、`sensor_node`、`link_monitor`、
`logger`、`line`/`kfs_loc` 配置）。实际注入方式是**构造函数注入**：`registerNodes()` 里每个
`registerBuilder` 用 lambda 捕获 context 再传给节点构造函数（BehaviorTree.CPP 官方推荐做法）。
`main()` 里的 `blackboard->set("app_context", context)` 是死代码，无人读取。

### SensorNode（Odometry + IMU）

`SensorNode` 订阅 Odometry（可通过 `odom_topic` 参数配置，默认 `/odom_corrected`）和雷达 IMU（可通过 `imu_topic` 参数配置，默认 `/livox/imu`）：

- **Odometry 数据** — 实时缓存当前 x/y/z 坐标和姿态四元数，通过 `currentX/Y/Z()`、`currentYaw()` 和 `poseData()` 查询
- **PoseData 结构体** — 包含位置 (x,y,z)、姿态四元数 (ori_x, ori_y, ori_z, ori_w)、线速度 (lin_vel_x/y/z) 和角速度 (ang_vel_x/y/z)
- **雷达 IMU 数据** — `ImuData` 结构体包含完整的姿态四元数 `(ori_x, ori_y, ori_z, ori_w)`、角速度 `(ang_vel_x/y/z)` 和线加速度 `(lin_acc_x/y/z)`，通过 `imuData()` 获取副本
- Odometry 与 IMU 各自持有独立的 mutex，互不阻塞

## 待办

- **新协议下位机串口回传待实现（当前阻塞项）**
  - 现状：新协议（30 字节 `radar_msg`）**只有下行**。`SerialChassis::get_wheel_speed()`
    恒返回 0；链路健康（`is_linked`）也没有新协议的上行帧承载。
  - 待定（必须先和下位机对齐）：上行帧 header、帧长、payload 字段、CRC 位置与字节序、
    CRC 覆盖范围、心跳/回传周期。
  - 影响：`is_linked` 判定、轮速反馈、急停确认都无法闭环。这几项定下来之前，
    不要按旧 `0x0E` / `Signal2D` 的形状硬编码新的解析逻辑。
  - 归属约定：串口读写由 `SerialChassis` 独占（一条 tty 只能有一个读者），对外以
    `ILinkStatus`（`isLinked()` / `lastRecvNs()` / `lastIsLinked()`）暴露；BT 节点
    不直接持有串口或具体底盘类。`motion_port` 与 `LinkMonitor` 随 Pose2D 一起退场。

- **`SerialPort` 读写锁要分离**：`readSome` 与 `writeExact` 共用同一把 `mutex_`，
  且 `VTIME=2` 时一次读最多持锁阻塞 200ms，而 tick 是 50ms → 读线程会拖慢运动指令。
  修法：读改非阻塞（`VMIN=0,VTIME=0` + `poll()`）或读写分锁。

- **下位机串口改为变长帧 + CRC 解析**（`LinkMonitor::run()` 现在是定长 `Signal2D`(2字节)
  按位读取，属旧协议）
  - 目标：同步 header → 按 header 查帧长 → 收满整帧 → 校验 CRC → 提取字段，校验失败丢 1 字节重同步
  - 已确认：按 header 区分帧长；旧协议只有 `0x0E` 心跳帧；新协议上行帧待定（见上一条）
  - 待商量：0x0E 帧除 `is_linked` 外的完整 payload 字段、CRC 在帧内的字节序（低字节前/高字节前）、CRC 覆盖范围、是否会新增其它 header
  - 实现时涉及：`Map/map.h` 的 `Signal2D`、`gps_node.cpp` 的 `LinkMonitor::run()`；
    CRC-16/MODBUS 已内联在 `Chassis/SerialChassis.hpp` 的 `chassis_protocol::crc16()`
    （`SerialPort/crc16.hpp` 已移除）

