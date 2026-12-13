# CLion 环境配置（gps_ws）

> 结论先放前面：**代码模型交给 colcon 导出的编译数据库，构建/安装仍然只走 colcon，Debug 用独立的 debug 构建目录。**
> 不在 CLion 里维护第二套 CMake 构建——那是之前 `src/gps/cmake-build-debug/` 留下的旧做法，也是"头文件全红"反复出现的原因。

---

## 1. 问题定位（为什么要这么配）

CLion 里 `#include "rclcpp/rclcpp.hpp"`、`#include "behaviortree_cpp/bt_factory.h"` 飘红，**根因不在 IDE**：

- ROS 2 的 include 路径不是写死在 `CMakeLists.txt` 里的，而是 `find_package` + `ament_target_dependencies` 在 configure 阶段算出来的，分布在 `/opt/ros/humble/include/*` 三十多个目录里。
- 手写 `c_cpp_properties.json`（`.vscode/` 里那份就只有一行 `/opt/ros/${ROS_DISTRO}/include/**`）只能覆盖一层，`rclcpp` 的子目录和 `-isystem` 顺序都还原不出来。
- 让 CLion 自己再 configure 一遍 `src/gps` 会生成 `src/gps/cmake-build-debug/`：那是**与 colcon 并行的第二套构建**，参数漂一点（`CMAKE_BUILD_TYPE`、`CMAKE_PREFIX_PATH`、宏定义），索引就和真实构建对不上；而且 CLion 的 CMake 不会执行 ament 的 install 语义（share 拷贝、环境 hook），所以"CLion 里 Build 成功"≠"`ros2 run` 能跑"。

**唯一不会漂的真相源**：colcon 这一次真正下发给编译器的命令行 → `compile_commands.json`。
CLion 的 Compilation Database 项目直接读它，索引与真实构建逐参数一致。

本机事实（2026-12-13 实测）：

| 项目 | 值 |
| --- | --- |
| CLion | 2026.3.1（snap，classic confinement，可读 `/opt/ros` 与 `/usr/local`） |
| ROS | humble，`/opt/ros/humble` |
| behaviortree_cpp | 4.9.0，`/usr/local`（**不是** `/opt/ros/humble` 里的 `behaviortree_cpp_v3`） |
| 代码模型现状 | 项目 `.iml` 已是 `classpath="CIDR"`（编译数据库项目），但根目录没有 `compile_commands.json`，所以索引为空 |

---

## 2. 一次性配置（3 步）

### 步骤 1：生成编译数据库

```bash
./scripts/clion/gen-compile-db.sh          # 生成 + 摘要 + 缺口检查
./scripts/clion/gen-compile-db.sh --check  # 额外做抽样 -fsyntax-only（验证用）
```

脚本做三件事：

1. `source scripts/env.sh`（环境唯一真相源：ROS + con_ws/livox/slam_ws/gps_ws 四个 overlay，加载顺序都在那里定）；
2. 对 `gps`、`gps_sim` 各跑一次 `colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON --cmake-target help`——**只 configure 不编译**，源码正在改也不影响导出；
3. 把两个包的数据库合并成根目录 `compile_commands.json`（去重键 `(file, command)`，因为 `PurePursuit.cpp`/`Sensor.cpp` 同时属于 `gps_node` 与 `gps_pp_test`，两条参数必须都留）。

实测输出（2026-12-13）：

```
per-package: gps=8, gps_sim=6
merged entries: 14
unique source files: 8
include dirs: 36（其中 /opt/ros: 31）
头可达 rclcpp/rclcpp.hpp                  OK
头可达 behaviortree_cpp/bt_factory.h      OK
```

`--check` 抽样（每个 target 取一个代表文件，把数据库里的命令行原样喂给编译器、只换成 `-fsyntax-only`）：

```
OK   src/gps/src/SerialPort/usart.cpp
OK   src/gps/src/gps_node.cpp
OK   src/gps/src/Nav/PurePursuit.cpp
OK   src/gps/src/Sensor/Sensor.cpp
OK   src/gps/src/Gps_node.cpp
OK   src/gps/src/Chassis/SerialChassis.cpp
抽样结果: 6 通过 / 0 失败
```

六条全过 = 数据库里的路径足以让编译器解析全部头文件，等同于"CLion 的索引有料"。

### 步骤 2：让 CLion 读这份数据库

- 新开：`File ▸ Open` 选**工作空间根目录** `gps_ws`（不要选 `src/gps`）。
- 已打开：`Tools ▸ Compilation Database ▸ Reload`（CLion 通常会自动检测根目录的 `compile_commands.json`）。
- 确认：`Settings ▸ Build, Execution, Deployment ▸ Compilation Database`，auto-detection 打开、路径指向工作空间根目录。
- 如果列表里还挂着旧的 CMake profile（`src/gps`）：`Settings ▸ Build, Execution, Deployment ▸ CMake` 里把那个 profile 删掉/设为不加载，避免两套模型打架（`src/gps/cmake-build-debug/` 可以整个删掉，它只是旧索引缓存）。

### 步骤 3：验收（三条，都能亲眼看到）

1. 打开 `src/gps/src/Gps_node.cpp`：`#include "rclcpp/rclcpp.hpp"`、`#include "behaviortree_cpp/bt_factory.h"` 不再飘红。
2. `Ctrl+点击` `rclcpp.hpp` → 跳到 `/opt/ros/humble/include/rclcpp/rclcpp.hpp`。
3. `Ctrl+点击` `bt_factory.h` → 跳到 `/usr/local/include/behaviortree_cpp/bt_factory.h`（4.9.0）。

---

## 3. 构建：仍然只走 colcon

CLion 的 Build 按钮在编译数据库项目里没有 target 语义，别指望它。两种用法：

**终端（推荐）**

```bash
colcon build --packages-select gps
```

**CLion 里点一下**（可选，`Settings ▸ Tools ▸ External Tools ▸ +`）

| 字段 | 值 |
| --- | --- |
| Name | `colcon build gps` |
| Program | `$ProjectFileDir$/scripts/rosenv` |
| Arguments | `colcon build --packages-select gps` |
| Working directory | `$ProjectFileDir$` |

`scripts/rosenv` 负责把环境装进隔离子进程，点完不留残留。

> 注意：改了 `CMakeLists.txt` / `package.xml` 之后**编译参数就变了**，必须重跑 `gen-compile-db.sh`，否则索引还是旧的（这是唯一需要人记住的一条）。

---

## 4. 调试：先解决"Release 断点乱跳"

当前 `build/gps` 的编译参数是 `-O3 -DNDEBUG`（configure 时实测），在这个二进制上打断点会被优化打散、行号对不上。所以另建一份带符号的构建，**与 `build/`、`install/` 完全隔离**：

```bash
scripts/rosenv colcon build --packages-select gps \
  --build-base build-debug --install-base install-debug \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug
```

### 4.1 已知阻塞项：`gps_node` 目标当前链接不出来

上面的 `colcon build` 在现在的工作树上会停在链接阶段（13.7 s 后 `exited with code 2`），**与 IDE / 环境无关**：

```
undefined reference to `SerialChassis::emergency_stop()'
undefined reference to `SerialChassis::set_velocity(radar_msg const&)'
undefined reference to `vtable for SerialChassis'
```

对照 `src/gps/CMakeLists.txt` 就能确认：

```cmake
add_executable(gps_node
  src/gps_node.cpp
  src/Nav/PurePursuit.cpp
  src/Sensor/Sensor.cpp        # ← 没有 Chassis/SerialChassis.cpp
)
```

也就是说工作树里的 `gps_node.cpp` 已经改用 `SerialChassis`，但 `SerialChassis.cpp` 目前只被编进 `gps_pp_test`。这是迁移做了一半，**我没有替你补**：`Gps_node.cpp` 是明令不动的文件，而 `CMakeLists.txt` 补上这一行等于替你把迁移的另一半做完，需要你点头。补法是这两行：

```cmake
 add_executable(gps_node
   src/gps_node.cpp
   src/Nav/PurePursuit.cpp
   src/Sensor/Sensor.cpp
+  src/Chassis/SerialChassis.cpp
 )
+target_include_directories(gps_node PRIVATE src/Chassis)   # SerialChassis.hpp 里是 "ChassisMsg.hpp" 这种相对 include
```

补完之后 `colcon build` 就能过，`install-debug/gps/lib/gps/gps_node` 才会出现。

### 4.2 现在就能用的调试目标

`gps_pp_test` 与 `gps_node` 同属一个包、同一套 CMake 配置，用它先把链路验通：

```bash
scripts/rosenv cmake --build build-debug/gps --target gps_pp_test
```

实测产物 `build-debug/gps/gps_pp_test`：`ELF 64-bit ... with debug_info, not stripped` —— 断点可用。CLion 的 Executable 先填这个；等 4.1 补完再换成 `gps_node`。

### CLion 里的 Run Configuration

`Run ▸ Edit Configurations ▸ + ▸ C/C++ Application`（旧版本叫 `CMake Application`）：

| 字段 | 值 |
| --- | --- |
| Name | `gps_node (debug)` |
| Executable | 4.1 补完前：`$PROJECT_DIR$/build-debug/gps/gps_pp_test`；补完后：`$PROJECT_DIR$/install-debug/gps/lib/gps/gps_node` |
| Working directory | `$PROJECT_DIR$` |
| Program arguments | `--ros-args -p motion_port:=/dev/ttyUSB0 -p imu_topic:=/livox/imu -p tick_period_ms:=50`（用 `gps_pp_test` 时留空） |
| Environment variables | 把下面这条命令的整行输出粘进去 |

```bash
./scripts/clion/env-list.sh --clion
```

它只导出会影响 ROS 启动的变量（`AMENT_PREFIX_PATH` / `LD_LIBRARY_PATH` / `CMAKE_PREFIX_PATH` / `PYTHONPATH` / `ROS_DISTRO` …，实测约 1.6 KB），不会把 `HOME`、`PATH` 之外的一堆 shell 状态灌进 IDE。要 `KEY=VALUE` 一行一个的格式就去掉 `--clion`。

### 终端等价物（换个 IDE 也不会丢）

```bash
./scripts/clion/debug-gps-node.sh                                    # gdb 里直接 run
./scripts/clion/debug-gps-node.sh --ros-args -p motion_port:=/dev/ttyUSB0
```

---

## 5. 排障表

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| 头文件飘红，跳不进 `/opt/ros` | 根目录没有数据库 / 索引没重扫 | `gen-compile-db.sh` → `Tools ▸ Compilation Database ▸ Reload` |
| 昨天好的，今天全红 | `install/` 被清过、或 overlay 没加载 | 先 `source scripts/env.sh` 再生成；看脚本摘要里 `/opt/ros: 31` 是否还在 |
| 只有 `gps_sim` 里的文件飘红 | 合并时那个包 configure 失败（日志 `/tmp/ccdb-gps_sim.log`） | 按日志修依赖后重跑 |
| 断了 CMakeLists 仍然红 | 数据库是旧参数 | 重跑 `gen-compile-db.sh` |
| 断点位置乱跳 / 不命中 | 二进制是 `-O3 -DNDEBUG` | 用 `install-debug/` 那份（见第 4 节） |
| Debug 启动报 rmw/plugin 加载失败 | Run Configuration 没带 ROS 环境 | `env-list.sh --clion` 的内容贴进 Environment variables |
| `undefined reference to SerialChassis::…` | `gps_node` target 缺 `Chassis/SerialChassis.cpp`（迁移未完成） | 见 4.1，或先调 `gps_pp_test` |
| CLion 里点 Build 没反应 | 编译数据库项目没有 target | 用 External Tool 或终端 `colcon build` |

---

## 6. 边界与可逆性

- 没有改 `src/gps/CMakeLists.txt`，也没有改 `src/gps/src/Gps_node.cpp`（项目规则：这两个不动）。
- 新增文件：`scripts/clion/gen-compile-db.sh`、`scripts/clion/env-list.sh`、`scripts/clion/debug-gps-node.sh`、本文件。
- 生成物：根目录 `compile_commands.json`、`build-debug/`、`install-debug/` —— 都已写进 `.gitignore`，删掉即可回到原状。
- 顺带发现：`src/gps/src/Map/map.cpp` 不在任何 target 的编译单元里（缺口检查器报的），要不要接线由你决定，这里没有动它。
