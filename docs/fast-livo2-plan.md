# FAST-LIVO2 接入与离线评估方案（Livox Mid-360 + RealSense D435i）

> **日期**：2026-12-26  
> **状态**：方案定稿，待 D435i 物理接入与首轮离线 bag 对比实测  
> **定位目标**：**先做同源离线 bag 对比评估（FAST-LIO2 vs FAST-LIVO2）**，用实测指标决定是否上车，**暂不替换**当前 `gps_pp_test` 的 `/Odometry` 定位主链。  
> **硬件前提**：AMD Ryzen 9 7940HS（16 线程）/ 22 GiB RAM / Ubuntu 22.04 + ROS 2 Humble；Livox Mid-360（已有）+ Intel RealSense D435i（已确认型号，待接入）。

---

## 0. 一句话结论

1. **算法选 FAST-LIVO2，不选 FAST-LIVO1**：统一体素地图 + 顺序 ESIKF，精度、鲁棒性和内存效率全面占优。
2. **D435i 必须正视快门物理差异**：D435i 的 **RGB 是卷帘快门（Rolling Shutter）**，只有 **左右 IR 是全局快门（Global Shutter）**。标准 FAST-LIVO2 假设全局快门，因此离线对比拆成两条分支：
   - **方案 A（推荐基线）**：D435i **左 IR 全局快门灰度流**（**必须关闭红外散斑投射器**），无卷帘畸变，最贴合算法假设；
   - **方案 B（彩色对照）**：D435i **RGB 卷帘快门流**（固定短曝光 + 限角速度），量化卷帘快门在本车工况下的实际误差；若彩色刚需且转向退化明显，后续升级路径为 **FAST-LIVO-RS** 或换 **D455**（RGB 全局快门）。
3. **IMU 坚持用 Mid-360 内置 IMU**：与雷达点云硬件同源，直接复用 `config/fastlio_mid360.yaml` 已验证外参，**不用** D435i 内置 BMI055 给雷达去畸变。
4. **工作空间彻底隔离，零污染 CI**：算法与 `rpg_vikit` / `Sophus` 放独立工作空间 `/home/w/fast_livo_ws`，**禁止**塞进 `gps_ws/src/`；`gps_ws` 仅托管本文档、YAML 配置模板与只读校验脚本，保持 `.github/workflows/ci.yml` 零警告绿灯。

---

## 1. 第一性原理判断：收益边界与物理硬门槛

### 1.1 我们到底想解决什么问题？

当前定位栈是 **Mid-360（360° FOV + 200 Hz IMU）+ FAST-LIO2**（`config/fastlio_mid360.yaml`）。从误差源拆解：

- **当前闭环导航的主要瓶颈**：底盘死时间（~1.4 s）、执行器死区、上电世界系 Δ 标定（见 `docs/closed-loop-runbook.md`），**并非** FAST-LIO2 在室内赛场的里程计漂移。
- **引入视觉（FAST-LIVO2）的真实增益区间**：
  1. 几何退化区域（长直走廊、大面积光滑墙面、局部遮挡导致点云约束不足）时，视觉光度残差提供额外位姿约束；
  2. 需要彩色稠密点云地图或后续视觉语义/重定位扩展；
  3. 验证更低延迟/更平滑位姿是否有助于闭环控制。
- **代价**：新增 USB 相机链路、时钟同步误差、外参标定与温漂/振动漂移、室内光照/曝光跳变风险以及更高的 CPU 占用。

**结论**：**严禁“未验证收益先上车替换主定位”**。唯一科学的推进顺序是：**同车同源录 bag → 离线同包对比 FAST-LIO2 vs FAST-LIVO2 → 过量化门禁后再讨论上车**。

### 1.2 D435i 接入 FAST-LIVO2 的三条物理硬约束

| 物理约束 | D435i 实情 | 对 FAST-LIVO2 的直接影响 | 本方案处理方式 |
| --- | --- | --- | --- |
| **快门类型** | RGB（OV2740）= **卷帘快门**；左右 IR（OV9282）= **全局快门** | 标准 FAST-LIVO2 的直接法假设整帧同一时刻曝光；卷帘快门在车体旋转时顶部与底部对应不同位姿，引发光度残差发散或点云重影 | **方案 A** 用左 IR 全局快门作主力评估（关红外散斑）；**方案 B** 用 RGB 作对照，实测本车低角速度下能否接受 |
| **时间同步** | Mid-360（以太网 + 内部 IMU）与 D435i（USB 3.2 UVC）无共享硬件时钟 | 无硬同步时 USB 传输与曝光中心存在 10–30 ms 抖动；以 1 rad/s 转向，20 ms 对应 1.15° 错位，足以破坏像素级块匹配 | 离线评估阶段先用 `global_time_enabled:=true` + 标定静态时间偏置 `img_time_offset`；若离线实测证实时间抖动是主误差项，再评估 MCU 硬件触发 / PPS |
| **曝光与光照** | 自动曝光（AE）在室内灯光/反光地面下会突变；50 Hz 工频灯会频闪 | 光度恒常假设失效，即使开启在线曝光估计（`exposure_estimate_enable`）也难以吸收阶跃跳变 | 录包前**手动锁定曝光时间与增益**，曝光时间尽量取工频周期整数倍或短曝光（如 4–10 ms），关闭自动白平衡/自动曝光 |

### 1.3 为什么不用 D435i 的深度流与内置 IMU？

- **不用深度流**：FAST-LIVO2 的深度由 Mid-360 点云在体素地图中提供，精度与测距范围远超 D435i 双目红外深度；关闭深度与点云流还能把 USB 带宽和 CPU 省给单路图像，减少掉帧。
- **不用 D435i 内置 IMU**：Mid-360 内置 IMU 与激光点云硬件级同步，且本仓 `config/fastlio_mid360.yaml` 已验证 `extrinsic_T = [-0.011, -0.02329, 0.04412]`、`extrinsic_R = I`。改用 RealSense IMU 反而引入 LiDAR-IMU 跨总线异步问题。

---

## 2. 本机现状与 D435i 硬件接入检查

### 2.1 本机环境快照（2026-12-26 实测）

| 检查项 | 实测结果 | 备注 |
| --- | --- | --- |
| CPU / 内存 | AMD Ryzen 9 7940HS（16 线程）/ 22 GiB RAM | 算力满足 FAST-LIVO2 实时运行 |
| RealSense SDK | `librealsense2 2.57.7`、`librealsense2-dkms`、`librealsense2-udev-rules`、`librealsense2-utils` | 已安装 |
| ROS 2 驱动 | `ros-humble-realsense2-camera 4.57.7`、`ros-humble-realsense2-camera-msgs` | 已安装 |
| 视觉/点云依赖 | `Eigen 3.4.0`、`OpenCV 4.5.4`、`PCL 1.12.1`、`Ceres 2.0.0`、`cv_bridge 3.2.1` | 已安装 |
| **物理连接状态** | **已识别 `Intel RealSense D435I`（`8086:0b3a`）**，SN `262522075627`，FW `5.15.1.55`，IMU `BMI085`，`/dev/video0`–`video5` 已挂载；**当前协商为 `USB 2.1`（480M，经 Bridgesil Hub，SuperSpeed 两次 reset 后降速）** | 建议直连主机 USB 3.2 口或换支持 5 Gbps 的 USB 3.0 线升至 `3.2`；若暂用 USB 2.1，双流录包限 `640×480@15Hz` |

### 2.2 插上 D435i 后的必过检查（门禁 V0）

1. **物理连接要求**：使用带屏蔽的 **USB 3.0+ Type-C 数据线直连主机 USB 3.2 口**（避开无源 Hub；USB 2.1 带宽下易丢帧且分辨率受限）。
2. **刚性安装要求**：Mid-360 与 D435i 固定在同一块刚性支架上，保证视场大面积重叠（建议相机光轴朝车体前向，与 Mid-360 扫描密集区重合）；**标定后不可松动螺丝或调整俯仰角**。
3. **接入验收命令**：

```bash
# 1) 确认内核枚举为 Intel RealSense D435i（PID 0b3a）
lsusb | grep -iE "8086|realsense"

# 2) 确认 USB 协商速率为 3.2（严禁掉到 2.1）并记下固件版本与序列号
rs-enumerate-devices --compact

# 3) 确认 udev 权限正常，普通用户可访问
ls -l /dev/video*

# 4) 起驱动试跑（同时开左 IR 无散斑 + RGB，关闭深度/点云/D435i IMU，便于同源录包）
source /opt/ros/humble/setup.bash
ros2 launch realsense2_camera rs_launch.py \
  enable_depth:=false \
  enable_infra1:=true \
  enable_infra2:=false \
  enable_color:=true \
  enable_gyro:=false \
  enable_accel:=false \
  depth_module.emitter_enabled:=0 \
  depth_module.infra_profile:=640x480x30 \
  rgb_camera.color_profile:=640x480x30 \
  depth_module.enable_auto_exposure:=false \
  rgb_camera.enable_auto_exposure:=false \
  rgb_camera.enable_auto_white_balance:=false \
  global_time_enabled:=true
```

> **关键检查点**：
> - `depth_module.emitter_enabled:=0` 必须生效（用 `rqt_image_view` 看 `/camera/camera/infra1/image_rect_raw`，画面**绝对不能出现红外散斑网格**，否则直接破坏光度梯度！）；
> - 根据现场光照手动设置 `depth_module.exposure`（微秒，建议先从 `4000`–`8000` 试起）与 `rgb_camera.exposure`（以画面不过曝、不欠曝、直方图居中为准）；
> - `ros2 topic hz /camera/camera/infra1/image_rect_raw` 与 `/camera/camera/color/image_raw` 均稳定在 **30 Hz（允许 ±1 Hz）** 且无周期性掉帧；
> - 检查图像消息 `header.stamp` 与宿主机 ROS 时钟偏差（`< 50 ms`，确认 `global_time_enabled` 未回退到设备开机相对时钟）。

---

## 3. 工作空间架构与 CI/CD 可维护性设计

### 3.1 仓库边界（硬性约束）

参照 `.github/workflows/ci.yml`（`ros:humble-ros-base` 零警告构建 `gps` 包）与 `AGENTS.md` 修改边界：

| 位置 | 放什么 | 严禁放什么 |
| --- | --- | --- |
| `/home/w/fast_livo_ws`（**新建独立工作空间**） | FAST-LIVO2 ROS 2 源码、`rpg_vikit` ROS 2 源码、本地局部安装的 `Sophus`（commit `a621ff`） | 不混入 `gps` 业务代码 |
| `/home/w/ws_livox`（已有） | `livox_ros_driver2` | 不改动 |
| `/home/w/fastlio`（已有） | FAST-LIO2 基线（对比参照组） | 不改动，确保基线可复现 |
| `/home/w/projects/projects/gps_ws`（本仓） | 本文档 `docs/fast-livo2-plan.md`、后续标定完成后的 `config/fast_livo2_mid360_d435i.yaml`、可选只读评估脚本 | **禁止**放 FAST-LIVO2 / `vikit` / `Sophus` 源码；**禁止**改动小写 `gps_node.cpp`、`tree.xml`、`src/gps/CMakeLists.txt` |

**环境变量加载顺序（避免库冲突）**：
```bash
source /opt/ros/humble/setup.bash
source /home/w/ws_livox/install/setup.bash
# 跑基线时只 source fastlio；跑评估时只 source fast_livo_ws，切勿混在同一终端
```

### 3.2 ROS 2 Humble 代码选型与依赖锁定

官方 `hku-mars/FAST-LIVO2` 上游面向 ROS 1（Catkin），ROS 2 Humble 需采用社区移植版。建议按如下优先级选型并在拉取后**记录精确 commit SHA**：

1. **首选候选**：`integralrobotics/FAST-LIVO2` 或 `U-AMC/FAST-LIVO2-ROS2`（均针对 Ubuntu 22.04 + ROS 2 Humble + Livox Mid-360 验证过；选型判据：编译零大改、支持 `livox_ros_driver2/msg/CustomMsg`、`use_sim_time:=true` 离线回放正常、YAML 配置清晰）。
2. **`rpg_vikit` 依赖**：使用与所选 FAST-LIVO2 移植版配套的 ROS 2 `rpg_vikit`（基于 `xuankuzcr/rpg_vikit` 迁移），放在 `/home/w/fast_livo_ws/src/` 一并由 `colcon` 编译。
3. **`Sophus` 依赖（经典坑）**：FAST-LIVO2 要求**非模板版 `Sophus`（commit `a621ff`）**。
   - **禁止直接 `sudo make install` 到 `/usr/local` 覆盖系统环境**（避免污染其他使用模板版 Sophus 的 ROS 2 包）；
   - 推荐安装到 `/home/w/fast_livo_ws/third_party/sophus_install`，编译时通过 `-DCMAKE_PREFIX_PATH=/home/w/fast_livo_ws/third_party/sophus_install` 显式注入。

### 3.3 构建命令模板（独立工作空间）

```bash
mkdir -p /home/w/fast_livo_ws/src /home/w/fast_livo_ws/third_party

# 1) 编译安装局部非模板 Sophus (commit a621ff)
cd /home/w/fast_livo_ws/third_party
git clone https://github.com/strasdat/Sophus.git
cd Sophus && git checkout a621ff
mkdir build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=/home/w/fast_livo_ws/third_party/sophus_install
make -j$(nproc) && make install

# 2) 拉取选定的 ROS 2 Humble 版 FAST-LIVO2 与配套 rpg_vikit 到 /home/w/fast_livo_ws/src/
#    拉取后把仓库 URL 与 git rev-parse HEAD 登记到本文 §8 验收表

# 3) 构建 fast_livo_ws
source /opt/ros/humble/setup.bash
source /home/w/ws_livox/install/setup.bash
cd /home/w/fast_livo_ws
colcon build --symlink-install --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH=/home/w/fast_livo_ws/third_party/sophus_install
```

---

## 4. 标定方案（内参 → 外参 → 重投影验证 → 时间偏置）

> **硬原则**：FAST-LIVO2 的直接法对标定误差高度敏感——外参角度差 1° 在 5 m 处即错位 ~9 cm（几十个像素），会直接导致光度残差失效。**标定不通过重投影目视验收，禁止跑 LIVO 评估。**

### 4.1 相机内参标定（左 IR 与 RGB 分别标定）

- **不要直接盲信出厂 `camera_info`**，尤其是左 IR 需确认是**未去畸变原图**（`infra1/image_rect_raw` 实际是 D435i ISP/SDK 标定后的去畸变或原图，务必先查 `camera_info` 的 `D` 向量是否全 0）。
- **工具**：ROS 2 `camera_calibration`（棋盘格）或 `Kalibr`。
- **要求**：
  - 为 **左 IR（640×480）** 与 **RGB（640×480）** 各自生成独立内参（`fx, fy, cx, cy, d0, d1, d2, d3`）；
  - 重投影误差（RMS）**< 0.3 px**；
  - 确认 FAST-LIVO2 配置文件中 `cam_model: Pinhole` 与缩放因子 `scale`（通常设为 `1.0` 或 `0.5`，与实录分辨率一致）。

### 4.2 Mid-360 ↔ D435i 外参标定（`T_cam_lidar` = `Rcl`, `Pcl`）

- **首选工具**：HKU-MARS 官方配套 **FAST-Calib**（圆孔标定板 + 椭圆/圆心拟合，专为 Mid-360 等非重复固态雷达设计）。
- **备选方案**：若暂无圆孔标定板，可先用 **livox_camera_calib**（基于自然场景直线/边缘对齐的无靶标法，需在室内结构棱角清晰的场景静止采集 3–5 组不同视角，每组累积 5–10 s 稠密点云）。
- **坐标系方向易错点（必核）**：
  - 确认配置文件里的 `Rcl / Pcl` 到底是 `T_cam_lidar`（点从 LiDAR 系变到 Camera 系：$p_c = R_{cl} p_l + P_{cl}$）还是其逆矩阵！
  - FAST-LIVO2 约定：`P_c = Rcl * P_l + Pcl`，其中 LiDAR 系一般前 X 左 Y 上 Z，相机光学系右 X 下 Y 前 Z，因此大致旋转矩阵接近：
    $$R_{cl}^{\text{approx}} \approx \begin{bmatrix} 0 & -1 & 0 \\ 0 & 0 & -1 \\ 1 & 0 & 0 \end{bmatrix}$$
  - **外参硬门禁（V1）**：用标定出的 `(Rcl, Pcl)` 将静态累积 3 s 的 Mid-360 点云（按反射强度或深度着色）投影叠加到同一时刻的 D435i 图像上，保存核验图。判据：**门框、桌沿、标定板边缘与点云边缘错位 < 3 px**。

### 4.3 Mid-360 ↔ IMU 外参

直接复用 `config/fastlio_mid360.yaml` 已验证值（与 FAST-LIO2 基线严格一致）：
- `extrinsic_T: [-0.011, -0.02329, 0.04412]`
- `extrinsic_R: [1, 0, 0, 0, 1, 0, 0, 0, 1]`

### 4.4 软件时间偏置初估（`img_time_offset`）

在软同步条件下，做一次 10 s 小实验（原地左右急转 3 次，同时录 `/livox/imu` 和图像）：
- 用离线脚本提取 `/livox/imu` 的 `angular_velocity.z` 波形与图像稀疏光流水平位移均值波形，做互相关（cross-correlation），求出两路时间戳的固定偏置 $\Delta t_0$（毫秒级）；
- 填入 FAST-LIVO2 配置的 `img_time_offset`（或开启其在线时间偏移估计选项，若移植版支持），并记录互相关峰值清晰度与抖动标准差。

---

## 5. 同源录包与实测数据保留方案

> 严格遵守 `AGENTS.md`「实测数据保留」：原始数据必须完整落盘，`/tmp` 仅作中转，收尾必须复制到 `/home/w/projects/projects/tmp_data/gps_runs/<YYYYMMDD>_livo_eval/` 并逐文件核对字节数；**未落盘不得下算法优劣结论**。

### 5.1 必须同步录制的话题清单

一套 bag 同时喂给 FAST-LIO2 和 FAST-LIVO2（方案 A 与方案 B），确保**绝对同源对比**：

```bash
STAMP=$(date +%Y%m%d-%H%M%S)
BAG_DIR="/tmp/livo_eval_${STAMP}"

ros2 bag record -o "$BAG_DIR" \
  /livox/lidar \
  /livox/imu \
  /camera/camera/infra1/image_rect_raw \
  /camera/camera/infra1/camera_info \
  /camera/camera/color/image_raw \
  /camera/camera/color/camera_info \
  /tf \
  /tf_static
```

> **录包带宽估算与降频建议**：
> - `640×480` 灰度（mono8）@ 30 Hz ≈ 9.2 MB/s；`640×480` RGB（rgb8）@ 30 Hz ≈ 27.6 MB/s；Mid-360 点云 ≈ 3–5 MB/s；总计 ~40 MB/s，NVMe SSD 无压力；
> - 若发现 rosbag2 录包掉帧（`ros2 bag info` 图像帧率明显低于 30 Hz），优先用 `ros2 bag record -s mcap`（需已装 `ros-humble-rosbag2-storage-mcap`，写盘吞吐远高于 sqlite3）或将相机帧率降至 **15 Hz**（对 0.3–0.5 m/s 室内移动机器人，15 Hz 图像已完全够用且大幅降低 CPU 负载）。

### 5.2 四组必录评估场景（每组 30–90 s）

| 场景 ID | 轨迹与工况 | 速度 / 角速度 | 核心检验目标 |
| --- | --- | --- | --- |
| **S1 静止零漂** | 车体完全静止 30 s（电机上电怠速） | 0 m/s | 检验静态漂移、IMU 零偏收敛、传感器时间戳连续性 |
| **S2 闭合环路（主评测）** | 在地面贴胶带标死精确起点框；手推或手柄（`xbox_drive.py`）走矩形/8 字 10–15 m 后**严丝合缝回到起点框** | 0.25–0.45 m/s | **无动捕硬真值**：终点回零误差（3D 位置误差 & yaw 误差）直接对比 FAST-LIO2 vs FAST-LIVO2 |
| **S3 原地旋转压力测** | 原地左转 180° → 停 2 s → 右转 180° 回位，重复 2 轮（分慢速 ~0.3 rad/s 与较快 ~0.8 rad/s） | 0 m/s，旋转为主 | 专门暴露 **D435i RGB 卷帘快门畸变** 与 **软同步时间抖动** 对 FAST-LIVO2 的影响 |
| **S4 几何弱约束段** | 贴近单侧长直平整墙面直线往返（遮挡部分雷达视场或选少特征长廊） | 0.3 m/s | 检验视觉光度约束在几何退化场景下是否真的优于纯 LIO |

### 5.3 归档与元数据（`run.json`）

每组场景录完后，立即同目录生成 `run.json`（记录 `scene_id`、起点摆放说明、D435i 固件/序列号、分辨率/帧率/手动曝光值、红外散斑状态、Mid-360 配置路径、标定文件版本），并归档：

```bash
DEST="/home/w/projects/projects/tmp_data/gps_runs/$(date +%Y%m%d)_livo_eval_${SCENE_ID}"
mkdir -p "$DEST"
cp -a "$BAG_DIR" "$DEST/bag"
cp -a "/tmp/livo_eval_${STAMP}_run.json" "$DEST/run.json"
ros2 bag info "$DEST/bag" > "$DEST/bag-info.txt"
# 核对源/目标文件数与字节数完全一致后，再清理 /tmp 中转目录
```

---

## 6. 分层验证与离线对比执行流程（V0 → V3）

遵循本仓“**下层不绿，上层不上**”原则：

| 阶段 | 目的 | 执行方式 | 通过判据 |
| --- | --- | --- | --- |
| **V0** | 硬件、驱动与 CI 基线检查 | 插 D435i 跑 §2.2 命令 + 在 `gps_ws` 跑 `scripts/run-tests.sh --quick --filter protocol,closed_loop,xbox,static,audit` | D435i USB 3.2 在线；左 IR 无散斑；曝光已锁；频率 15–30 Hz 稳定；`gps_ws` 离线回归 0 FAIL |
| **V1** | 相机内参 + LiDAR-Cam 外参重投影 | 跑 §4 标定并生成点云-图像重投影叠加图 | 内参重投影 RMS < 0.3 px；点云投影到图像结构边缘错位 **< 3 px** |
| **V2** | 独立工作空间构建与离线同包跑通 | 在 `/home/w/fast_livo_ws` 编译，使用 `use_sim_time:=true` + `ros2 bag play --clock` 分别回放 S1–S4 | 三组配置（FAST-LIO2 基线 / FAST-LIVO2 方案 A 左 IR / FAST-LIVO2 方案 B RGB）均跑完全程、不崩溃、不发散、有 `/Odometry` 输出 |
| **V3** | 定量对比分析与 Go/No-Go 决策 | 录制三组输出的 `/Odometry` 轨迹（TUM 格式）+ 采集 `pidstat`/耗时日志，用 `evo` 或 Python 脚本出对比报告 | 填齐 §6.2 指标对比表，给出明确决策（不上车 / 仅旁路建图 / 进入实车影子模式） |

### 6.1 离线回放控制变量（保证公平对比）

回放同一份归档 bag 时，三组对照必须满足：
1. **时钟一致**：统一使用 `ros2 bag play <bag> --clock --rate 1.0`（必要时加 `--rate 0.5` 额外测一轮，用来区分“算法本身精度问题”还是“CPU 来不及丢帧问题”）；
2. **输入雷达/IMU 参数一致**：`blind: 0.95`、`extrinsic_T`、`extrinsic_R`、`acc_cov`、`gyr_cov` 与 `config/fastlio_mid360.yaml` 保持一致；
3. **落盘对比产物**：每组输出保存 `<scene>_<algo>_traj.tum`、耗时日志 `<scene>_<algo>_perf.log` 及建图点云（用于直观检查重影/墙面厚度），同样归档到 `tmp_data/gps_runs/` 下对应评估目录。

### 6.2 核心定量对比指标

| 指标类别 | 具体指标 | 采集方法 | 关注重点 |
| --- | --- | --- | --- |
| **绝对精度（硬真值）** | S2 闭合回零误差 $\Delta p_{\text{end}}$ (cm)、$\Delta \psi_{\text{end}}$ (°) | 终点位姿减起点位姿（精确回起点框） | FAST-LIVO2 是否显著小于或至少不劣于 FAST-LIO2 |
| **静态稳定性** | S1 30 s 位置漂移 (mm) & yaw 漂移 (°) | 直接统计 S1 轨迹极差 | 是否满足原三源判据（< 2 cm, < 0.5°） |
| **抗旋转/快门退化** | S3 原地转体回位误差 & 过程最大跳变 | 对比方案 A（IR）vs 方案 B（RGB）vs FAST-LIO2 | 直接判定 D435i RGB 卷帘快门是否可用 |
| **抗几何退化** | S4 单墙面往返误差 | 起点/终点回零差 + 点云墙面重影检查 | 视觉是否带来真实收益 |
| **实时性（上车底线）** | 单帧耗时 P50 / P95 / P99 (ms)；`/Odometry` 输出频率 (Hz)；最大帧间隔 (ms) | 算法内部计时 + `ros2 topic delay/hz` | `gps_pp_test` 要求 `odom_age_ms < 200 ms`，P99 必须留足余量 |
| **资源占用** | 平均/峰值 CPU (%)、常驻内存 RSS (GB) | `pidstat -u -r -p <pid> 1` | 需给 Livox 驱动、RealSense 驱动、`gps_pp_test` 留出 ≥40% CPU 余量 |

### 6.3 离线评估后的 Go / No-Go 决策门禁

| 决策结论 | 触发条件 | 下一步动作 |
| --- | --- | --- |
| **A. 保持现状（仅保留 FAST-LIO2）** | FAST-LIVO2 在 S2/S4 无明显精度提升，或因无硬同步/卷帘导致 S3 误差劣化，或 P99 延迟 > 100 ms | 归档结论，不引入车上运行时复杂度；聚焦底盘闭环调优 |
| **B. 旁路建图模式（定位仍用 FAST-LIO2）** | 离线彩色建图/地图质量好，但实时延迟、CPU 或旋转鲁棒性不足以替代主定位 | 实车仍由 FAST-LIO2 发布 `/Odometry`；仅在需要彩色地图时录包离线跑 FAST-LIVO2 |
| **C. 进入实车影子评估（候选替换主定位）** | **同时满足**：① S1–S4 全部稳定无发散；② S2/S4 闭合误差 **≤ FAST-LIO2**（且 S4 退化段显著更优）；③ `/Odometry` 频率 ≥ 10 Hz、单帧 P99 耗时 < 60 ms、无丢帧尖峰；④ CPU 占用 < 50% | 保持 `ros2 topic info /Odometry` 的 `Publisher count: 1` 硬门禁，单独起 FAST-LIVO2 走 `docs/closed-loop-runbook.md` 的 V2b 影子模式验证 |

---

## 7. 风险清单与回滚策略

| 风险 | 概率 | 影响 | 预防与止损 |
| --- | --- | --- | --- |
| **D435i 掉回 USB 2.1 / 接触不良断流** | 高 | 图像中断，FAST-LIVO2 视觉更新饥饿或崩溃 | 锁紧带螺丝/扎带固定 USB-C 线；V0 强制检查 `USB Type: 3.2`；优先测试相机断流时算法是否能优雅退化为纯 LIO |
| **忘记关红外散斑投射器** | 中 | 左 IR 画面满屏网格点，直接法跟踪全部错误 | 启动命令强制写死 `depth_module.emitter_enabled:=0`，并在 V0 目视截图确认 |
| **软同步时间抖动导致视觉拖后腿** | 高 | 转向时点云重影、位姿跳变 | S3 专门暴露该问题；先试 `img_time_offset` 补偿与降低视觉权重；若仍无法收敛，不强行上车，按决策门禁保留 FAST-LIO2 或补硬同步 |
| **系统 `Sophus` / `OpenCV` 库版本冲突** | 中 | `fast_livo_ws` 编译报错或影响既有包 | `Sophus`（`a621ff`）装在独立前缀，不碰 `/usr/local`；工作空间严格隔离 |
| **回滚需求** | 低 | 需立刻恢复当前可用系统 | 因为 `gps_ws` 与 `/home/w/fastlio` 零侵入，**直接不 source `/home/w/fast_livo_ws` 即 100% 回滚** |

---

## 8. 验收记录表（待实测回填）

### 8.1 硬件与软件版本锁存

| 字段 | 实测值（待回填） |
| --- | --- |
| D435i 序列号 / 固件版本 | `262522075627` / `5.15.1.55`（推荐 `5.17.0.10`，IMU `BMI085`） |
| D435i USB 速率 | `2.1`（2026-12-26 16:13 经 Bridgesil Hub 降速；**待换直连/USB 3.0 线升至 `3.2`**） |
| D435i 出厂 640×480 内参（初值，待标定复核） | 左 IR（Y8）：`fx=385.592, fy=385.592, cx=323.223, cy=240.838, D=0`；RGB：`fx=603.353, fy=601.976, cx=323.496, cy=256.845, D=0` |
| FAST-LIVO2 ROS 2 仓库与 commit SHA | `待拉取后填入` |
| `rpg_vikit` 仓库与 commit SHA | `待拉取后填入` |
| `Sophus` commit SHA | `a621ff`（目标） |
| 外参标定工具与重投影误差 (px) | `待 V1 填入` |
| 归档 bag 路径（`tmp_data/gps_runs/...`） | `待录包归档后填入` |

### 8.2 V0–V3 门禁与定量结果

| 阶段 / 场景 | FAST-LIO2（基线） | FAST-LIVO2 方案 A（左 IR） | FAST-LIVO2 方案 B（RGB） | 结论 |
| --- | --- | --- | --- | --- |
| V0 硬件与 CI 基线 | — | — | — | 待测 |
| V1 重投影错位 (< 3 px) | — | 待填 | 待填 | 待测 |
| S1 静止 30 s 漂移 (mm / °) | 待填 | 待填 | 待填 | 待测 |
| S2 闭合回零误差 (cm / °) | 待填 | 待填 | 待填 | 待测 |
| S3 原地转体回位误差 (cm / °) | 待填 | 待填 | 待填 | 待测 |
| S4 单墙面退化段误差 (cm / °) | 待填 | 待填 | 待填 | 待测 |
| 单帧耗时 P50 / P99 (ms) | 待填 | 待填 | 待填 | 待测 |
| CPU 峰值 (%) / 内存 RSS (GB) | 待填 | 待填 | 待填 | 待测 |
| **最终 Go / No-Go 决策** | | | | **待定** |
