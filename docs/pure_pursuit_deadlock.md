# 纯追踪「原地抖死」问题复盘

> 整理自 2026-11-22 的会话记录（DSH `f1144530-a2a7-47a4-a070-88d879129d69`，
> 当地时间 14:51–16:54）。所有实验都在 Gazebo 仿真里完成，`src/gps/` 源码**一个字节没动**，
> 复现驱动是另外写的 `src/gps_sim/src/pp_path_driver.cpp`，它直接编译 gps 包里未改动的
> `PurePursuit.cpp` / `Sensor.cpp`。

## 一句话结论

**控制器把「最近的离散路径点」当成了追踪目标。** 当路径最后一段很长（1.9 m 中间没有点），
车一旦离开这个拐点的距离超过前瞻距离 `Ld`，前瞻循环第一次判断就命中，目标点变成拐点自己
——而它在车**身后**。前进指令和后退指令每 50 ms 翻转一次，净位移 ≈ 0，车钉死在原地。

这是**算法缺陷**，不是参数没调好，也不是仿真器的问题：用纯 Python 复刻同一段逻辑
（无 ROS、无 Gazebo）轨迹完全一致。

---

## 1. 现象

`Gps_node.cpp` 里的 `tst_path_1`，纯追踪参数 `Ld_min=0.3, k=1.0, v=0.15, arrive_tol=0.15`，
20 Hz 控制，30 s 超时。

| 运行 | 结果 |
|---|---|
| 原始 4 点路径 `(0,0.1)→(0.1,0.1)→(0.3,0.1)→(2,1)` | ✗ 30 s 超时，卡在 **(0.56, 0.24)** 来回抖，`lateral_err` 稳定在 **0.30** |
| 同一条折线加密到 0.2 m（4 → 13 点） | ✓ **14.3 s** 到达 (1.916, 0.956) |

日志里的关键特征：速度在 `(+0.133, +0.070)` 和 `(-0.130, -0.075)` 之间**整段翻转**，
不是噪声，是目标点在两个位置之间跳变。

## 2. 根因

### 2.1 出问题的代码

`src/gps/src/Nav/PurePursuit.cpp:34-38`（`computeOmega` 的 82-90 行是同一段逻辑，一处要改两处都要改）：

```cpp
const float Ld = std::max(Ld_min_, k_ * v);        // max(0.3, 1.0*0.15) = 0.3
Location target = path.back();                     // 默认终点
for (std::size_t i = nearest; i < path.size(); ++i) {
    if (std::hypot(path[i].x - s.x, path[i].y - s.y) >= Ld) {
        target = path[i]; break;                   // ← 关键：从 nearest 本身开始扫
    }
}
```

问题在循环的**起点** `i = nearest`：

- `nearest` 是最近**离散点**，不是车在路径上的投影点；
- 循环允许「最近点自身」当选目标。

标准纯追踪的语义是「从车在路径上的投影点往前走 `Ld`」，目标**永远在前方**；这里是
「在离散点里找第一个够远的」，一旦离散点稀疏、车已经离开它超过 `Ld`，这个点就在身后。

### 2.2 逐步推演

`Ld = 0.3 m`，拐点 `C=(0.3, 0.1)`，终点 `G=(2, 1)`：

| t | 车位置 | 最近点 | 到 C 距离 | 目标 |
|---|---|---|---|---|
| 0 s | (0, 0) | (0,0.1) | 0.32 | 沿路径往前 |
| 2 s | (0.28, 0.14) | C | 0.04 | 过了 C，目标切到 G |
| 3 s | (0.41, 0.20) | C | 0.14 | 朝 G 走，正在远离 C |
| 4 s | (0.54, 0.27) | C | 0.29 | 快碰阈值 |
| 4.4 s | — | C | **≥ 0.3** | 循环立刻命中 C，**目标在身后** |
| 之后 | ≈(0.566, 0.240) | C | 0.300 | 前进/后退每秒翻转，净位移 ≈ 0 |

被钉住的点可以解析算出来：`C` 沿「指向 `G` 的单位向量」走 `Ld`

```
u = (G - C)/|G - C| = (0.884, 0.468)
C + 0.3·u = (0.565, 0.240)     纯数学复刻 (0.568, 0.242)；Gazebo 实测 (0.56, 0.24)  ✓
```

### 2.3 为什么是「抖」不是「绕圈」

目标只在两个状态间跳：`G`（在前方）和 `C`（在后方）。速度每 50 ms 翻转约 180°，
单步位移只有 7.5 mm，平均速度 ≈ 0 —— 这是一个**零振幅的抖振平衡点**，轨迹静止在
以 `C` 为圆心、半径正好 `Ld` 的圆上。这也解释了为什么 `lateral_err` 一直报 0.30。

### 2.4 为什么加密就恢复

13 个点之后，最近点永远在车前方 ≤ 0.1 m 处，`dist(nearest)` 永远 < `Ld`，目标始终落在
前方，控制器退化成正常的追点行为 —— 14.3 s 到达。

## 3. 为什么不是「Ld 设小了」

拿离线模型把 `Ld` 扫了一遍（同一份 `compute` 逻辑、`v=0.15`、同一条 4 点路径）：

| Ld | 结果 | 停在哪 |
|---|---|---|
| 0.3（现状） | ✗ 40 s 未到 | (0.562, 0.238) |
| 0.6 | ✗ 40 s 未到 | (0.826, 0.379) |
| 0.96 / 1.0 / 1.2 | ✓ 13.95 s | (1.87, 0.94) |
| 0.3 + 加密 0.2 m | ✓ 14.25 s | (1.91, 0.95) |

停住的位置精确落在 `C + Ld·u` 上 —— **看起来像 Ld 的锅，只是因为死锁半径恰好等于 Ld**。

在仿真里把 `Ld` 改成 1.0 跑一遍（5 点新路径）：**能到，但是「直奔终点」，不是循迹**。

```
10.6 s 到达 (1.283, 0.916)，容差内
轨迹斜率恒为 1.4/1.0 —— 一条从 (0,0) 直奔终点的直线
```

原因：车起点 (0,0) 到终点 (1.4,1.0) 的直线距离 1.72 m 已经 ≥ `Ld=1.0`，
前瞻循环**第一个**满足条件的点就是终点，后面 4 个路点全部被跳过。

| 配置 | 结果 | 横向偏差（到折线） |
|---|---|---|
| Ld=0.3，原始 5 点 | ✗ 卡在 (0.68, 0.71) | — |
| Ld=1.0，原始 5 点 | ✓ 10.6 s | 最大 0.239 m，平均 0.139 m |
| Ld=0.3 + densify 0.2 | ✓ 从卡点续跑 ~5 s 到终点 | ≈0.02 m（沿路径） |

> 坑：日志里 `err=0.53` 是「到最近**离散点**」的距离，稀疏路径下会虚高，
> 不能当横向误差看。

为什么 `Ld=1.0` 在这里「碰巧」行：这条 5 点折线长 1.725 m，起点到终点直线 1.720 m，
几乎就是直线，抄 24 cm 看不出来。换成真有直角/弯的路径，1 m 前瞻会把角整个切掉
（横向抄近路约 `Ld²κ/2`），而且 0.42 m 的小车用 1 m 前瞻，横向偏差一大更容易失控。

**结论：根因是「稀疏路径 + 最近点本身可以当目标」两个条件同时成立。**
判据是采样间距相对 `Ld` 太大：

```
最大点距 < 2·Ld        （这里 1.92 m ≫ 0.6 m）
```

`Ld=0.3` 与 `v=0.15` 是匹配的（约 2 s 前视），不该背这个锅。

## 4. 成熟方案怎么做的

查了三个来源，共同点是：**目标点永远在当前投影的前方，且允许落在两个路点之间（插值）**，
所以点距再大也不会把目标甩到车后。

| 来源 | 关键做法 |
|---|---|
| Coulter 1992《Implementation of the Pure Pursuit Path Tracking Algorithm》([CMU-RI-TR-92-01 / DTIC ADA255524](https://apps.dtic.mil/sti/pdfs/ADA255524.pdf)) | 前视点是**路径上**距车 L 的点，曲率由 `κ = 2sinα/L` 得到；点在路径上连续取，不是从路点里挑 |
| nav2 **Regulated Pure Pursuit**（[论文](https://ar5iv.labs.arxiv.org/html/2305.20026)、[README](https://api.nav2.org/nav2-humble/html/md_nav2_regulated_pure_pursuit_controller_README.html)） | 先做路径投影、裁掉已过点，再沿路径**插值**出 carrot 点；前视距离随曲率自适应，速度按曲率/终点距离调节 |
| [PythonRobotics `pure_pursuit.py`](https://github.com/AtsushiSakai/PythonRobotics/blob/master/PathTracking/pure_pursuit/pure_pursuit.py) | 最简参考实现也至少「从当前索引**向前**搜」，不会回头选点 |

换句话说：成熟实现里**没有「把 Ld 调大」这一招**，改的是前视点的定义方式。

## 5. 解法：投影 + 弧长前视

```
1) 逐段投影，得到弧长 s_p 和横向误差
   t = clamp(((p-a)·(b-a))/|b-a|², 0, 1)
   s_p = Σ|seg| + t·|seg_i|,  lateral = |p - (a+t(b-a))|
2) 只往前看：s_t = min(s_p + Ld, s_total)     // 终点前自动收缩
3) 按弧长在折线上插值出 target（可落在两点之间）
4) 全向底盘：v_vec = v·(target-p)/|target-p|
   差速底盘：κ = 2·y_body/L², ω = v·κ         // Coulter 的曲率公式
5) 到达：dist(p, path.back()) < tol 且 s_total - s_p < tol
```

核心就是两句话：**把 `nearest` 换成 `s_p`，把离散挑选换成弧长插值。**

参考实现已经在仓库里：`src/gps_sim/src/pp_lookahead.hpp`（`pp_lookahead::compute`，
接口与 `PurePursuit::compute` 同构），driver 加了开关。

**实测对比**（同一条 5 点稀疏路径、同样 `Ld=0.3`、不加密）：

| 算法 | 结果 | 横向误差 |
|---|---|---|
| legacy（现状） | ✗ 30 s 卡在 (0.68, 0.71) | — |
| projected | ✓ 11.0 s 到 (1.266, 0.945) | 均值 0.029 m，最大 0.10 m（含起点离线 0.1 m） |

也就是说 **`Ld` 根本不用动**：修好之后 `Gps_node.cpp` 里那个 `1.0f` 可以改回 `0.3f`。

## 6. 落地建议（按优先级）

1. **改投影逻辑（推荐）**：把 `PurePursuit::compute` / `computeOmega` 里同一段前视逻辑
   抽成私有函数 `findLookahead()`，两处共用，换成投影式。这是治本。
2. **路径补点（最省事）**：相邻点间距 ≤ `Ld`（0.2–0.3 m）。几何完全不变，已验证有效。
   实车路径如果是人工点出来的，这一条性价比最高，但属于绕开 bug 而不是修 bug。
3. **可选，第二步**：加 nav2 那层「调节」——曲率大或接近终点时降速，横向误差超阈值就停车。
4. **不要**：只调 `Ld_min`。调小只会把死锁点拉近（`~Ld` 处），治标不治本。

## 7. 当前状态（截至整理时）

| 项 | 状态 |
|---|---|
| `src/gps/src/Nav/PurePursuit.cpp` | **未改**，仍是「最近离散点 + 从 nearest 开始扫」 |
| `Gps_node.cpp` 的 `PurePursuit pp(...)` | 仍是 `(1.0f, 1.0f)`（`Ld_min=1.0`） |
| `src/gps_sim/src/pp_lookahead.hpp` | 已写好，**未提交**（untracked） |
| `pp_path_driver.cpp` 的 `algo/ld_min/k_gain` 参数 | 工作区已改，**未提交** |
| commit `e87c0f5` | 只含 `gps_sim` 包骨架 + `densify` 参数，不含 `algo` 开关 |
| 仿真侧顺带的修复 | `motion_model:=planar`（`planar_move` 吃 vx/vy/wz，planar 下轮子摩擦置 0，否则被地面拽出偏航）；把挡在终点前的 `box_1` 从 (2.0,1.2) 挪到 (3.5,2.0) |

## 8. 复现步骤

```bash
# 终端 A：全向底盘 + /odom_map
ros2 launch gps_sim gps_sim.launch.py gui:=false \
    odom_topic:=/odom_map motion_model:=planar

# 终端 B：原始路径（会超时卡死）
ros2 run gps_sim pp_path_driver --ros-args \
    -p odom_topic:=/odom_map -p use_sim_time:=true

# 同一条线加密到 0.2m（会到达）
ros2 run gps_sim pp_path_driver --ros-args \
    -p odom_topic:=/odom_map -p use_sim_time:=true -p densify:=0.2

# 投影式前瞻（需要工作区里未提交的 pp_lookahead.hpp）
ros2 run gps_sim pp_path_driver --ros-args \
    -p odom_topic:=/odom_map -p use_sim_time:=true \
    -p algo:=projected -p ld_min:=0.3
```

**必须加 `use_sim_time:=true`**，否则看门狗拿系统时间去比仿真时间戳，会一直判超时、只发零速。
容器/沙箱里还要 `export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/src/gps_sim/config/fastdds_udp_only.xml`。

## 9. 复现时踩过的坑

- `gps_pp_test` 编不出来（`Gps_node.cpp` 里孤立的 `c`、`std::hrono` 拼错），所以另写 driver
  而不是改主程序 —— 也顺便满足「不要改 `Gps_node.cpp`」这条约束。
- 仿真里第一版 yaw 漂到 -0.4：planar 模式下轮子有摩擦，被地面拽出偏航；`mu1/mu2` 置 0 解决。
- 看门狗拿系统时间去比仿真时间戳会一直停车（同 `use_sim_time` 那条）。
- `box_1` 原来挡在终点前，加密测试撞它停在 x=1.6，误以为是控制器问题。
- 日志里的 `err` 是到最近**离散点**的距离，不是横向误差。

## 10. 前置知识（读通并改对这段代码）

最小闭环：**高中解析几何 + 一点向量**就够。

| 知识 | 具体到什么程度 | 用在哪 |
|---|---|---|
| 2D 向量与投影 | 点积、`t = (p-a)·(b-a)/|b-a|²`、把 t 夹到 [0,1] | `pp_lookahead.hpp` 的逐段投影 |
| 折线参数化 | 每段长度、累计弧长、按弧长插值取点 | `s_p`、`s_t = s_p + Ld`、`pointAt()` |
| 坐标系变换 | 旋转矩阵 `[cosθ sinθ; -sinθ cosθ]`（world→body） | `compute()` 里的 `lx/ly` |
| 曲率 | `κ = 1/R`、`κ = 2y/L²`、`ω = v·κ` | `computeOmega()`、差速底盘 |
| 前视几何 | 前视圆与路径的交点、`Ld` 的物理含义（约等于 `v·前视时间`） | 整个纯追踪 |

要解释「为什么抖、怎么调稳」，再加：反馈与稳定性直觉（极限环、死区）、采样与离散化
（控制周期 vs 路径点距）、底盘运动学（差速 unicycle vs 全向 holonomic）、状态估计基础
（odom 从哪来、`map`/`odom`/`base_link`、时间戳）。

---

## 附：相关历史

- **2026-11-04**「能用先验地图跑一遍底盘的 purepursuit 吗 先给方案」：方案层分析
  （全向轮不需要算曲率、三个阻塞、独立节点方案），产出
  `/home/w/scurmlio_ws/docs/pure_pursuit_plan.md`，代码落在 commit `b2b57d6`（11-05）。
  会话：DSH `session-cc5d7a2e-639c-4234-9798-b5a879500d10`。
- **2026-11-13** 三小时复盘把 11-04 15:17–18:17 全量重放成 HTML：
  `/home/w/timeline-audit/three-hours/三小时详细复盘.html`。
- **2026-11-22** 本文整理自的这次会话，产出 `gps_sim` 仿真包（commit `e87c0f5`）。

会话日志是 zstd 压缩的 jsonl，原文可以这样翻：

```bash
zstd -dc ~/.dsh/sessions/--home-w--/f1144530-a2a7-47a4-a070-88d879129d69/session.v4.jsonl.zstd \
  | python3 -c "import sys,json
for l in sys.stdin:
    d=json.loads(l)
    if d.get('type')=='assistant/message':
        m=d['data']['message']
        t=' '.join(c.get('text','') for c in m['content'] if c.get('type')=='text')
        if t.strip(): print(t)
"
```
