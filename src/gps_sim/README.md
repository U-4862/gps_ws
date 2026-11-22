# gps_sim

`gps_ws` 的最小 Gazebo Classic 仿真：一台差速两轮底盘，带 IMU、GPS、2D 雷达，
用来在没有实车（Livox / 串口底盘 / RealSense）的情况下验证订阅关系和跑图。

## 为什么有 `sim_env.sh`

这台机器只装了 Gazebo 本体，**没有** `ros-humble-gazebo-ros-pkgs`，当前会话也没有 sudo。
所以三个 deb（`gazebo-ros` / `gazebo-plugins` / `gazebo-msgs`）被解包到：

```
~/.gazebo_ros_local/root/opt/ros/humble
```

`scripts/sim_env.sh` 负责把这些路径挂进 `AMENT_PREFIX_PATH` / `LD_LIBRARY_PATH` /
`GAZEBO_PLUGIN_PATH` / `PYTHONPATH`。以后有 sudo 了，直接 `apt install
ros-humble-gazebo-ros-pkgs`，然后把 `sim_env.sh` 删掉即可。

## 构建

```bash
cd ~/projects/projects/gps_ws
source src/gps_sim/scripts/sim_env.sh   # 构建/运行都要先 source
colcon build --packages-select gps_sim
```

## 运行

最省事（自动 source 环境，bash/zsh 都行）：

```bash
./src/gps_sim/scripts/run_sim.sh                       # 带 gzclient 界面
./src/gps_sim/scripts/run_sim.sh gui:=false            # 无界面 / 远程
```

或者手动先 source 再 launch：

```bash
source src/gps_sim/scripts/sim_env.sh     # 每个新终端都要，zsh 也支持
ros2 launch gps_sim gps_sim.launch.py
```

> **常见报错**：如果看到
> `Failed to load plugin libgazebo_ros_init.so ... cannot open shared object file`
> 或 `package 'gazebo_ros' not found`，都是**没 source `sim_env.sh`**。
> launch 里加了检查，现在会直接提示这一句。

想让它自己跑一圈方形轨迹：

```bash
ros2 run gps_sim demo_drive.py
```

### 跑 Gps_node 里的 tst_path_1

`Gps_node.cpp` 里的那条路径（`(0,0.1) → (0.1,0.1) → (0.3,0.1) → (2,1)`，纯追踪
`Ld_min=0.3, k=1.0, v=0.15, 到达容差 0.15`）由 `pp_path_driver` 原样执行，
它直接编译 gps 包里**未改动**的 `PurePursuit.cpp` / `Sensor.cpp`，只把串口帧换成
`/cmd_vel`。实车是全向底盘，所以用 planar 模式（`planar_move` 插件吃 vx/vy/wz）：

```bash
# 终端 A
ros2 launch gps_sim gps_sim.launch.py gui:=false \
    odom_topic:=/odom_map motion_model:=planar
# 终端 B（必须 use_sim_time，否则看门狗用系统时间和仿真时间比会一直停车）
ros2 run gps_sim pp_path_driver --ros-args \
    -p odom_topic:=/odom_map -p use_sim_time:=true
```

**已知结果**：原始 4 点路径**到不了终点**，会卡在 `(0.56, 0.24)` 附近来回抖——
最后一段 `(0.3,0.1) → (2,1)` 有 1.9 m 没有中间点，纯追踪的“最近点”一直停在拐点；
车离拐点超过 `Ld=0.3` 后，前瞻循环第一个满足 `dist>=Ld` 的点就变成了拐点自己
（在车后方），速度反向；靠近后目标又切回终点，形成极限环。

```bash
# 把同一条折线加密到 0.2m 一点再看（只改采样，不改几何形状）
ros2 run gps_sim pp_path_driver --ros-args \
    -p odom_topic:=/odom_map -p use_sim_time:=true -p densify:=0.2
```

加密后约 14 s 到达 `(1.92, 0.96)`（容差内）。所以要么给路径补中间点（间隔 ≤ Ld），
要么改 `PurePursuit` 的最近点逻辑：按线段投影取投影点，而不是拿离散点当目标。

### 在容器 / 沙箱里跑

Fast DDS 默认优先走共享内存；如果仿真和 `ros2 topic echo` 不在同一个
`/dev/shm` 命名空间（容器、沙箱、跨用户），会发现能 `topic list` 但收不到数据。
用包里自带的 UDP-only 配置启动即可：

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/src/gps_sim/config/fastdds_udp_only.xml
ros2 launch gps_sim gps_sim.launch.py
```

## 话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/odom`（`odom_topic:=` 可改） | `nav_msgs/Odometry` | 里程计 + `odom -> base_link` TF；planar 模式常配 `/odom_map` |
| `/cmd_vel` | `geometry_msgs/Twist` | diff 模式用 linear.x/angular.z；planar 模式吃 linear.x/linear.y/angular.z |
| `/livox/imu` | `sensor_msgs/Imu` | 100 Hz IMU，**刻意和 gps_ws 的默认 IMU 话题同名** |
| `/gps/fix` | `sensor_msgs/NavSatFix` | 10 Hz GPS（场地球面坐标在 `world/gps_sim.world` 里） |
| `/scan` | `sensor_msgs/LaserScan` | 360 线 2D 雷达，0.15–15 m |
| `/clock` | `rosgraph_msgs/Clock` | Gazebo 仿真时钟 |
| `/tf` | `tf2_msgs/TFMessage` | `odom -> base_link` + 各固定传感器坐标系 |

## 和 gps_ws 怎么接

`gps_node` 默认订阅 `/odom_corrected` + `/livox/imu`，并且要打开串口
`/dev/ttyUSB0`。仿真里没有下位机，所以：

- **只验证感知/坐标**：直接 echo 上面的话题即可；
- **想让 gps_node 吃到仿真里程计**：把 launch 参数改掉，让里程计直接发到它要的话题：

  ```bash
  ros2 launch gps_sim gps_sim.launch.py odom_topic:=/odom_corrected
  ```

  但 `gps_node` 仍然会去开串口，没有 `/dev/ttyUSB0` 时会报错退出——仿真目前只覆盖
  「传感器 -> ROS 话题」这一段，串口下行没有模拟。

## 目录

```
urdf/gps_bot.urdf.xacro   # 底盘 + 传感器 + gazebo 插件
world/gps_sim.world       # 12m x 12m 围墙 + 几个障碍物
launch/gps_sim.launch.py  # xacro -> URDF -> SDF，起 gzserver/gzclient 并 spawn
src/pp_path_driver.cpp    # 跑 Gps_node 的 tst_path_1（复用未改动的 PurePursuit/Sensor）
scripts/demo_drive.py     # 方形轨迹，验证 /cmd_vel -> /odom
scripts/sim_env.sh        # 本地 gazebo_ros 环境（bash/zsh 自适应）
scripts/run_sim.sh        # 自动 source + launch 的包装
config/fastdds_udp_only.xml  # 容器里收不到数据时用
```
