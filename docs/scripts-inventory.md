# scripts/ 清单与去乱指南

> 2026-12-13 · 现状：`scripts/` 下 **22 个可执行脚本 + 6 个子目录**，其中 **6 组功能重叠**。
> 本文只做清点与标注，**不移动、不删除任何文件**（移动会打断 `test-gpsnode.sh` / `gps-test-bag.sh` / `run-tests.sh` 里的相对路径引用）。

---

## 0 一句话结论

三份脚本在做同一件事（ψ/Δ 标定）、四份在抢同一根串口、两个仿真、三条跑测入口。**混乱不是数量，是没有"该用哪个"的单一入口**。下面 §1 按用途给出唯一推荐，§2 列重叠项，§3 给收敛路径。

---

## 1 按用途查（推荐入口）

| 我要干什么 | 用这个 | 别用 |
| --- | --- | --- |
| **完整跑一遍 tst_path_3** | **`run-tst3.sh`**（`--sim` 仿真 / `--live` 真车，带前置 gate 与归档） | 手敲一长串命令 |
| 环境（source） | `env.sh` / `rosenv` | 自己手写 source 链 |
| 串口通不通（只读） | `check-serial.sh` | `chassis-scan.py`（会发帧） |
| 点一下底盘看动不动 | `chassis-jog.py` | — |
| 四方向闭环直线跑测 | `closed-jog.py`（薄包装 → `gps_pp_test`） | — |
| 量 ψ / Δ（真源） | **`imu3-probe.py`**（三源） | `axis-probe.py`（单源）、`chassis-frame-probe.py` |
| 量线速度/角速度标定 | `calib-speed.py` / `calib-wz.py` | — |
| 开跑前看四周净空 | `clearance.py` | — |
| 跑 C++ 控制器（不录包） | `test-gpsnode.sh`（`--sim` / `--live`） | — |
| 跑测 + 录 bag | `gps-test-bag.sh` | — |
| 跑 Python 版纯追踪 | `path-follow.py` | — |
| 判"车走得怎么样" | `judge-run.py` | 肉眼看终端 |
| 从 bag 复算到达 | `bag-odom-check.py` | — |
| 无硬件跑真二进制 | `gpsnode_sim.py`（被 `test-gpsnode.sh` 调用） | — |
| Gazebo 场地仿真 | `src/gps_sim/scripts/*`（**不在本目录**） | `gpsnode_sim.py` |
| 保存先验地图 | `save-map.sh` | 直接 `ros2 service call`（不校验） |
| 关掉一切 | `kill-all.sh` | `pkill -f`（会杀自己） |
| 回归测试 | `run-tests.sh` | — |
| 协议层单测（无硬件） | `test-protocol.sh` | — |
| 纯追踪离线单测 | `test-pp.sh` | — |

---

## 2 全量清单

### A 环境与构建（4）

| 脚本 | 作用 | 备注 |
| --- | --- | --- |
| `env.sh` | 多 workspace overlay 环境单源（幂等，bash/zsh 双兼容） | 所有脚本都应 source 它 |
| `rosenv` | 在隔离子 shell 里跑 ROS 命令 | 避免污染当前 shell |
| `build-test.sh` | 用 g++ 直编 TestChassis 自测程序 | 不经 CMake，独立于 colcon |
| `run-tests.sh` | 一键回归：跑完离线检查并归档（日志/摘要/报告/环境快照） | 32K，最大的壳 |

### B 串口与底盘直控（5）

| 脚本 | 作用 | 风险 |
| --- | --- | --- |
| `check-serial.sh` | 串口体检，**只读不发帧** | 无 |
| `chassis-scan.py` | 波特率 × DTR/RTS 电平扫描，只发零速帧 | 会独占 tty |
| `chassis-jog.py` | 开环点动（30 字节帧），`build_frame()` 被四处复用 | 会独占 tty |
| `chassis-spin.py` | 原地旋转 / 摇杆量直发 | 会独占 tty |
| `test-protocol.sh` | L0 协议层：g++ 直编并跑协议单测，**不碰串口/ROS** | 无 |

### C 标定与探针（6，含本次新增）

| 脚本 | 作用 | 状态 |
| --- | --- | --- |
| **`imu3-probe.py`** | **三源 ψ 复核**（`/livox/imu` + 底盘 `0xEF` 帧 + `/Odometry`），按 `docs/psi-3src-assertion.md` 的 A1–A7 在线判定，落三份 CSV | **新增（2026-12-13）**，待真机验证 |
| `axis-probe.py` | 底盘轴 ↔ 世界系夹角，**只读 `/odom_map` 一个源** | 与下一行重复；单源，判不出 ψ 是常量还是噪声 |
| `chassis-frame-probe.py` | 标定"底盘世界系 vs odom 世界系"夹角 Δ | 20K，功能覆盖 `axis-probe.py` |
| `calib-speed.py` | 线速度标定（stick ↔ m/s），burst 间持续发零速帧 | 在用 |
| `calib-wz.py` | z 通道验证（偏航增量判 z 是否被固件吞掉） | 在用 |
| `clearance.py` | 极坐标净空图（开跑前必看） | 在用 |

### D 运动与判读（4）

| 脚本 | 作用 |
| --- | --- |
| `move.py` | 闭环挪车：给世界系位移，用 odom 反馈挪到位 |
| `closed-jog.py` | 四方向闭环跑测薄包装（参数对标 `chassis-jog.py`，只调 `ros2 run gps gps_pp_test`，不自开串口） |
| `maneuver.py` | 靠墙 + 摆正：两阶段闭环机动 |
| `path-follow.py` | 定速跑 `tst_path_1` 折线（Python 版纯追踪，带 `--calibrate` 实测 ψ） |
| `judge-run.py` | 车体判读：从 bag/csv 复算均速、σ/CV、停顿、速度方向偏差、横偏、跳变、航向抖动 |

### E 测试与录制（4）

| 脚本 | 作用 | 与谁重叠 |
| --- | --- | --- |
| `test-gpsnode.sh` | `gps_pp_test` 测试（`--sim`/`--live`/`--replay`），LD_PRELOAD 垫片把串口劫持到 pty | 与 `gps-test-bag.sh` 同源 |
| `gps-test-bag.sh` | 同样的测试 **+ rosbag 录制 + 报告** | 与上一行同源 |
| `gpsnode_sim.py` | 硬件在环替身：pty + 假 `/odom_map` + 运动学积分，跑**真二进制** | 被 `test-gpsnode.sh` 调用 |
| `test-pp.sh` | PurePursuit 离线仿真 / 实机跑两个模式 | — |
| **`run-tst3.sh`** | **一键跑完 `tst_path_3`**：`--sim` 走 gps_sim 一条龙并把 `/tmp` 的 CSV/日志搬进产物目录；`--live` 走 5 道前置 gate（串口/雷达/LIO/`/odom_map`/锚点）→ 录包 → 控制器 → 判读；`--archive` **两种模式都归档**（独立时间戳目录 + 逐文件 cmp/md5 + manifest，不覆盖） | **新增（2026-12-13）**，仿真侧已实跑验证（含归档落 `tmp_data`）；真车侧 gate 已验证会拒绝假跑 |

### F 数据与收尾（3）

| 脚本 | 作用 | 状态 |
| --- | --- | --- |
| `odom_to_map.py` | `/Odometry` → `/odom_map` 改名中继（**不改数值**） | **已决定退役**（"去掉中间层"），但 `test-gpsnode.sh:99-101` 仍提示它 |
| `save-map.sh` | 调 `/map_save` 服务 + 复核 PCD 文件（服务会静默失败） | 在用 |
| `kill-all.sh` | 一键关：雷达驱动 → FAST_LIO → relay → 测试脚本 → 底盘节点 | 在用 |

### 子目录（6）

`bashrc/` `clion/` `git-graph/` `hooks/` `zsh/` `__pycache__/`
—— 前 5 个是配置/钩子，`__pycache__/` 是 importlib 加载 `chassis-jog.py` 的副产物（已被 `.gitignore:16` 的 `__pycache__/` 覆盖，未入库）。

---

## 3 六个重叠/混乱点（带证据）

| # | 现象 | 证据 | 影响 |
| --- | --- | --- | --- |
| 1 | **ψ/Δ 标定三份** | `axis-probe.py`（8K，单源）、`chassis-frame-probe.py`（20K，功能覆盖前者）、`imu3-probe.py`（三源，新） | 不知道该信谁；历史上报的 162/172 就是这类多份脚本混出的 |
| 2 | **串口体检两份** | `check-serial.sh`（只读）与 `chassis-scan.py`（会发帧） | 想只看链路却动了车 |
| 3 | **发帧四份** | `chassis-jog.py` / `chassis-spin.py` / `move.py` / `maneuver.py` 都自己开 tty | 同时跑 = 抢口，表现为"帧乱/奇偶错"，容易被误判成链路故障 |
| 4 | **跑测入口三条** | `test-gpsnode.sh`（C++，不录包）、`gps-test-bag.sh`（C++ + bag）、`path-follow.py`（Python 版同一控制律） | 三条各有一套参数与判据，结论不可直接比 |
| 5 | **仿真两套** | `gpsnode_sim.py`（pty 假串口，验二进制）与 `src/gps_sim/`（Gazebo，验控制律/几何） | 报告里说"仿真过了"必须写清是哪一套 |
| 6 | **坐标中继已退役但仍在** | `odom_to_map.py` 仍在 `scripts/`，且被 `test-gpsnode.sh:99-101` 的提示文案引用 | 新人会照着它把中间层加回来 |

命名小事：`gpsnode_sim.py` 是唯一用下划线分词的可执行脚本（其余统一连字符）。

---

## 4 收敛路径（建议，尚未执行）

按**破坏性从小到大**排：

| 步骤 | 动作 | 破坏性 |
| --- | --- | --- |
| S1 | 本文档作为唯一索引入口；`AGENTS.md` 里加一行指向它 | 无 |
| S2 | 在 `axis-probe.py` / `chassis-frame-probe.py` / `odom_to_map.py` 的文件头各加一行 **`⚠ 已被 X 取代/退役`** | 无（只加注释） |
| S3 | `test-gpsnode.sh:99-101` 的提示文案从"跑 odom_to_map.py"改成"节点直接订阅 `/Odometry`" | 小（改文案） |
| S4 | `.gitignore` 补 `scripts/__pycache__/` | **已满足**（`.gitignore:16` 的 `__pycache__/` 已覆盖，且未入库） |
| S5 | 把 `chassis-*.py` 与 `calib-*.py` 收进 `scripts/chassis/`、`scripts/calib/` | **大**：所有相对路径引用都要改，暂不建议 |
| S6 | 三份 ψ 标定脚本合并成一份（以 `imu3-probe.py` 为主，其余转为 `--single-source` 模式） | 中 |

**建议只做 S1–S4**：能解决"该用哪个"和"被误导"，且零路径风险。

---

## 5 相关文档

| 文档 | 管什么 |
| --- | --- |
| `docs/psi-3src-assertion.md` | 三源 ψ 复核的断言（A1–A7）+ 三源口径表 |
| `docs/psi-recheck.md` | 单源版的较早复核单（被上面那份取代，保留作历史） |
| `docs/data-retention.md` | 实测数据保留的验证方案（V0–V3） |
| `AGENTS.md`「实测数据保留」 | 每次实测必须落盘的原始数据与起始信息 |
