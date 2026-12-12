# Pure Pursuit 前端讲解 · 交叉复核

> 对象：`docs/pp-explainer.html` 及其对应的 C++/Python 导航代码。
> 复核方式：两个独立 Codex 会话，只读审查，不改代码。
> 结论：6 条核心代码事实中，1–4、6 确认；第 5 条部分正确。页面已按两次复核修正。

## 1. 复核者

| 会话 | 模型/方式 | 结果 |
|---|---|---|
| Codex CLI | `gpt-6.2-sol high`，`codex exec --sandbox read-only`，约 104k tokens | 6 条逐项核对，指出 5 处页面问题 |
| Orca Codex coworker | `gpt-6.2-sol high`，Orca `gps_ws` 工作树内只读审查，1m59s | 6 条逐项核对，补充 3 处页面问题 |

Orca 侧参考文档：

- [Bots quickstart](https://orca.dev/docs/bots)
- [Codex in Orca](https://orca.dev/docs/agents/codex)
- [HTML, Mermaid, PDF & image viewers](https://orca.dev/docs/editing/viewers)

## 2. 六条代码事实

| # | 结论 | 证据 |
|---|---|---|
| 1 | **确认**：`lateral_err` 是点到最近线段的无符号距离，不能单独区分左右 | `src/gps/src/Nav/PurePursuit.cpp:108`、`:151-177` |
| 2 | **确认**：`s_proj` 是起点到投影点 Q 的弧长；每段 `t` 夹在 `[0,1]`，取最近非退化段 | `PurePursuit.cpp:101-105`、`:157-175` |
| 3 | **确认**：`s* = min(s_proj + Ld, s_total)`，`Ld = clamp(k·abs(v), Ld_min, Ld_max)`，C 在 `s*` 处插值 | `PurePursuit.cpp:110`、`:179-181` |
| 4 | **确认**：`Gps_node.cpp` 只在 `lateral_err > 0.35` 时把 `msg.x/y` 乘 0.3，不拿它转向 | `src/gps/src/Gps_node.cpp:48-52` |
| 5 | **部分正确**：内部先算 odom 世界系速度，返回的 `msg` 已经按 `−delta` 旋转并编码成底盘系摇杆量；`msg.z=0`，无航向闭环 | `PurePursuit.cpp:211-223`、`src/gps/src/Chassis/SerialChassis.hpp:85-104` |
| 6 | **确认**：旧 `MoveToLocation` 是五阶段、原地 bang-bang 转向、矩形 0.2 m 到达容差、Pose2D | `src/gps/src/gps_node.cpp:570-584`、`:603-646` |

第 6 条补充：单轴行驶阶段另有 0.15 m 切阶段阈值；`DONE` 直接返回成功，所以整体是“两轴各 < 0.2 m”的矩形框。

## 3. 两次复核共同指出的页面问题（已修）

1. **“路径点稀疏也不会跳”过于绝对**  
   插值只解决离散点间距导致的跳变；路径自交、近邻段或等距时，最近段仍可能切换，`s_proj` 仍会跳。页面已改成“不会因为离散点间距而跳；交叉或近邻段仍可能切换”。

2. **“`lateral_err` 始终是正数”不准确**  
   它是非负距离，车在路径上时为 0。页面已改为“非负；车在路径上时为 0”。

3. **`Ld` 公式少了 `abs`**  
   页面说明里的 `clamp(1.0·v, ...)` 已改为 `clamp(1.0·|v|, ...)`；公式区原本就有 `|v|`。

4. **`C = s* ... m` 混淆点和弧长**  
   已改为 `s* = ... m`；C 是点，`s*` 是它的弧长。

5. **以车为圆心、`Ld` 为半径的虚线圆有误导**  
   `Ld` 是从 Q 沿路径量取的弧长，C 一般不在这个欧氏圆上。该圆已删除。

## 4. Orca Codex coworker 额外补充（已修）

1. **“在路径上（0.00 m）”不等于代码里严格为 0**  
   页面用 5 mm 阈值判定“接近路径”；3 mm 时仍可能非零。已改为“≈0，接近路径”，说明里的“代码里也是 0”改为“约为 0，不一定严格为 0”。

2. **端点附近不能一律说“左右不明确”**  
   只有叉积约为 0（共线/延长线）时才无法判左右；叉积非零时仍能判断相对当前有向线段的左右。已改为：
   - 共线/延长线：`共线/延长线，左右不明确`；
   - 端点附近但叉积非零：仍显示左右，并加“端点附近，方向按当前段算”。

3. **全局拦截空格会覆盖滑块/复选框键盘操作**  
   已在 `keydown` 里过滤 `input/button/select/textarea/contentEditable`，焦点在控件上时不抢空格和 `R`。

## 5. 仍然保留的边界

- 页面里的**有符号横向误差**是讲解用的额外计算，`Command.lateral_err` 里没有这个符号；`Command` 只有无符号距离。
- 页面播放是**几何演示**，不是 C++ 测试的完整仿真：速度恒定、`Ld` 独立可调、到终点 0.055 m 停止；C++ 测试是 0.15 m/s、`Ld=0.3`、带横向降速和 0.15 m 到达条件。
- `PurePursuit` 的最近段选择没有时间一致性约束；路径自交/近邻段时 `s_proj` 可能跳变。页面已加注，但控制器本身没有修。
- 两次复核都只做静态审查；页面渲染由 Chrome headless 和 Orca browser 实测通过，但未在实车上验证。

## 6. 文件

- 页面：`docs/pp-explainer.html`
- 复核记录：`docs/pp-explainer-crosscheck.md`
