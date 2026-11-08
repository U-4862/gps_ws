# BehaviorTree.CPP：让决策生长

BEHAVIORTREE.CPP · THE SHAPE OF DECISION

视频分镜与旁白脚本 · 第一版

## 创作定位

介绍对象为 BehaviorTree.CPP，简称 BT.CPP。面向会一点编程、初次接触行为树的观众；采用约 **4 分 23 秒**的动画介绍片形式。

参考 `/home/w/projects/LibVault/abstract-algebra-promo/promo.html` 的黑底、金色标题、发光几何、章节编号、节拍转场、中英双语字幕与首尾视觉呼应。内容沿着一台机器人的任务展开，让每个概念都有可见的结果。以下为原创脚本，不复用参考片音乐或画面资产。

从第一性原理出发，主线问题是：**当动作需要时间、结果可能失败、环境还在变化时，程序如何决定下一步？** 观众看完应能理解：节点报告结果，树组织执行，BT.CPP 将这种结构落实为 C++ 程序。

设定一个贯穿全片的示意任务：带机械臂的移动机器人取走金色方块，将它送到目标台。途中出现道路不可用、电量不足等变化。机器人场景及节点均为教学示意，不代表当前 gps 工程已经实现对应能力。

制作规格：1920 × 1080，30 fps；音乐可从参考片的 90 BPM 起步。下列时间码均为绝对时间，最终按试读微调。中文列可直接录音，英文列为字幕；画面说明和技术注释不口播。

## 视觉与声音约定

- 主色：黑色背景、暖白正文、金色章节标题。状态采用绿色 `SUCCESS`、红色 `FAILURE`、琥珀色 `RUNNING`；未激活节点为灰色，始终配文字，不只靠颜色传意。
- 贯穿图形：一枚光点代表 tick 的传播，细线组成行为树；世界中的变化与树上的状态同步呈现。
- 转场：路线转为树枝、树枝转为 XML 缩进、端口连线转为数据轨迹。大标题处可以粒子聚合，解释阶段保持画面稳定。
- 声音：低频脉冲建立节奏；成功用短而清晰的音符，失败用低音，运行用持续脉冲。失败音不做成程序崩溃警报。
- 每屏只突出一个规则。代码保留能说明问题的几行；其余内容以树和场景表现。

## 00｜00:00–00:16 · 下一步 / WHAT COMES NEXT

**画面**

00:00–00:04 黑场中一枚光点亮起。随节拍闪过：机械臂夹起方块、道路被挡住、电量下降、树枝转红。00:04 后镜头停在十字路口，机器人携带方块，目标台在远处发光。画面中央浮出“下一步？”；机器人周围散落的动作标签，逐渐连成树。

| 时间 | 中文旁白／字幕 | English subtitles |
| --- | --- | --- |
| 00:04–00:08 | 目标很简单：把它送到那里。 | A simple goal: deliver it over there. |
| 00:08–00:12 | 但路会被挡住，电量会下降。 | But routes can be blocked. Batteries run low. |
| 00:12–00:16 | 下一步，该做什么？ | What should happen next? |

**声音**：快切时短促重音；提出问题时抽去鼓点，只留一次心跳般的低频。

## 01｜00:16–00:24 · 片名 / TITLE

**画面**

散落标签聚成一棵小树，节点化作金色粒子，组成标题：

> BehaviorTree.CPP
>
> 让决策生长
>
> THE SHAPE OF DECISION

标题下方保留一枚发光根节点。最后两秒，镜头沿根节点进入树内。

**旁白**：无。让观众读完标题。

**声音**：弦乐或合成器和声展开，配一次清亮的金属泛音。

## Ⅰ｜00:24–00:46 · 结构 / STRUCTURE

**画面**

左侧机器人完成“到达取货点、抓取、送达”的预演；右侧三个动作节点依次出现，上方长出控制节点。镜头拉远，一棵树与一段 C++ 代码并置。树上的 `Pick` 与代码中的同名节点连线。

屏幕短句：**动作成为节点，规则成为结构。**

| 时间 | 中文旁白／字幕 | English subtitles |
| --- | --- | --- |
| 00:25–00:31 | 把任务拆成动作，再用一棵树组织它们。 | Break a task into actions, then organize them in a tree. |
| 00:32–00:37 | 树上的连接，规定动作如何被执行。 | The connections define how actions are executed. |
| 00:38–00:45 | BehaviorTree.CPP，是把行为树带进 C++ 程序的开源库。 | BehaviorTree.CPP is an open-source library for building behavior trees in C++. |

**声音**：节点落位与音乐中的单音对应；镜头稳定，留出辨认结构的时间。

*核对依据：官方仓库将 BT.CPP 定位为 C++ 行为树库；叶节点负责与外部系统交互。[官方仓库](https://github.com/BehaviorTree/BehaviorTree.CPP)、[基本概念](https://www.behaviortree.dev/docs/learn-the-basics/BT_basics/)。*

## Ⅱ｜00:46–01:08 · 脉搏 / TICK

**画面**

光点从根节点向下传播，抵达移动动作。机器人尚未到达，节点亮起琥珀色；下一次 tick，仍在移动；抵达时切为绿色。用一段独立短镜头展示动作失败，节点变红。

依次放大三张状态卡：`RUNNING · 进行中`、`SUCCESS · 成功`、`FAILURE · 失败`。

| 时间 | 中文旁白／字幕 | English subtitles |
| --- | --- | --- |
| 00:47–00:53 | 每一次 tick，都让树按规则推进执行。 | Each tick advances execution according to the tree's rules. |
| 00:54–01:00 | 动作还没完成，就返回 RUNNING。 | An unfinished action returns RUNNING. |
| 01:01–01:07 | 成功，或失败，决定接下来走向哪里。 | Success or failure determines what comes next. |

**声音**：tick 用规律轻响；运行期间保持低强度脉冲，成功时解决到稳定音。

*制作注：这是三个核心执行结果的入门说明，并非完整状态枚举。不要把每次 tick 画成全树同时执行。[基本概念](https://www.behaviortree.dev/docs/learn-the-basics/BT_basics/)。*

## Ⅲ｜01:08–01:30 · 顺序 / SEQUENCE

**画面**

`Sequence` 下方从左到右排列三个节点：`MoveToPickup`、`Pick`、`Deliver`。

移动成功，光点才进入抓取；抓取成功，再进入送达。随后短暂倒带：抓取节点返回失败，送达节点保持灰色。运行中的动作持续发光，后续动作保持未激活。

屏幕短句：**前一步成功，再走下一步。**

| 时间 | 中文旁白／字幕 | English subtitles |
| --- | --- | --- |
| 01:09–01:15 | 先到达，再抓取，最后送达。 | Arrive, pick up, then deliver. |
| 01:16–01:22 | Sequence，让动作依次完成。 | A Sequence runs the actions in order. |
| 01:23–01:29 | 一步失败，后面的动作就不再执行。 | If a step fails, the remaining actions are not executed. |

**声音**：三个动作对应三个递进音；失败示例中，第三个音保持空缺。

*制作注：子节点返回 RUNNING 时，普通 Sequence 后续会继续 tick 该子节点；不要画成每次重做已经成功的抓取等动作。[Sequence 官方语义](https://www.behaviortree.dev/docs/nodes-library/SequenceNode/)。*

## Ⅳ｜01:30–01:54 · 选择 / FALLBACK

**画面**

展开 `Deliver` 内部的路线选择：`Fallback` 下挂 `FollowPrimaryRoute` 和 `FollowAlternateRoute`。

主路线动作收到“路线不可用”的反馈，返回红色 FAILURE；光点进入备用路线节点。机器人沿第二条路线移动，节点保持 RUNNING；抵达后变绿，结果回传到父节点。

屏幕短句：**失败之后，还有下一种尝试。**

| 时间 | 中文旁白／字幕 | English subtitles |
| --- | --- | --- |
| 01:31–01:38 | 主路线走不通，就尝试备用路线。 | If the primary route fails, try an alternative. |
| 01:39–01:46 | Fallback，在失败之后继续尝试下一个分支。 | A Fallback tries the next branch after a failure. |
| 01:47–01:53 | 一个成功，就有了结果；全部失败，才返回失败。 | One success is enough. If all fail, it returns failure. |

**声音**：失败处轻微降调，备用路线亮起时旋律接续，形成“还能往下走”的听感。

*制作注：备用路线尚在 RUNNING 时，Fallback 也返回 RUNNING。道路检测、导航与失败判定由动作及其底层系统实现；Fallback 本身不生成路径。[Fallback 官方语义](https://www.behaviortree.dev/docs/nodes-library/FallbackNode/)。*

## Ⅴ｜01:54–02:23 · 变化 / REACTIVITY

**画面**

机器人仍在送货，电量图标逐渐下降。树形布局替换为：

```text
Fallback
├─ ReactiveSequence
│  ├─ BatteryOK
│  └─ Deliver
└─ ReturnAndRecharge
```

连续三次 tick，都先经过 `BatteryOK`，再抵达正在运行的 `Deliver`。电量条件转为 FAILURE；送达分支出现 `halt` 标记，调用取消逻辑；光点进入返航充电分支。

屏幕短句：**条件会变，执行也要能改变。**

| 时间 | 中文旁白／字幕 | English subtitles |
| --- | --- | --- |
| 01:55–02:01 | 任务还没结束，电量已经变了。 | The task is still running, but the battery level has changed. |
| 02:02–02:09 | ReactiveSequence，会在后续 tick 中重新检查前面的条件。 | A ReactiveSequence rechecks earlier conditions on subsequent ticks. |
| 02:10–02:16 | 条件不再成立，就中断正在执行的动作。 | When a condition fails, the running action is halted. |
| 02:17–02:22 | 这棵树，接着选择返航充电。 | This tree then selects the return-and-recharge action. |

**声音**：电量跨过阈值时，送货主题中止半拍，随后转入低沉而稳定的返航主题。

*制作注：此例中的 Deliver 是一个可取消的长时动作。取消回调负责通知底层停止或取消导航；halt 不等于机器人在物理上瞬间静止。返航完成后是否重启、如何恢复任务，需要另行设计，本镜头不演示自动断点续作。官方用电量检查示例说明了普通 Sequence 与 ReactiveSequence 的差异。[响应式行为教程](https://www.behaviortree.dev/docs/tutorial-basics/tutorial_04_sequence/)。*

## Ⅵ｜02:23–02:43 · 时间 / NON-BLOCKING ACTIONS

**画面**

将移动动作展开为一条时间轴。首次 tick 点亮 `onStart()`；后续 tick 点亮 `onRunning()`；若中断则转入 `onHalted()`。移动过程持续数秒，而每个回调只占很短的一格。

屏幕上三个词依次出现：**启动 · 检查 · 取消**。

| 时间 | 中文旁白／字幕 | English subtitles |
| --- | --- | --- |
| 02:24–02:30 | 移动需要时间，检查进度可以很快。 | Movement takes time. Checking its progress can be quick. |
| 02:31–02:37 | StatefulActionNode，把启动、运行和中断分开。 | StatefulActionNode separates starting, running, and halting. |
| 02:38–02:42 | 及时返回，才能及时响应。 | Return promptly to stay responsive. |

**声音**：时间轴下方保留连续运动声；tick 的短音叠在上面，两者节奏独立。

*制作注：非阻塞不等于自动创建线程。长任务可以由外部系统执行，也可以拆分推进；不要在 tick 回调中用长时间 sleep 等待完成。取消逻辑需要在 onHalted() 中妥善实现。[异步动作最佳实践](https://www.behaviortree.dev/docs/guides/asynchronous_nodes/)。*

## Ⅶ｜02:43–03:07 · 协作 / PORTS & BLACKBOARD

**画面**

识别节点 `FindTarget` 将一个目标坐标写入中央数据卡 `{target}`。移动节点 `MoveTo` 的输入端口从同一张卡片取出坐标；数据光点沿连线流动。坐标改变后，同一个移动节点驶向另一处目标。

上屏代码：

```xml
<Sequence>
  <FindTarget goal="{target}"/>
  <MoveTo goal="{target}"/>
</Sequence>
```

| 时间 | 中文旁白／字幕 | English subtitles |
| --- | --- | --- |
| 02:44–02:51 | 一个节点找到目标，另一个节点需要它的位置。 | One node finds the target. Another needs its position. |
| 02:52–02:58 | Blackboard 保存数据，端口声明节点的输入与输出。 | The Blackboard stores data. Ports declare a node's inputs and outputs. |
| 02:59–03:06 | 连接到同一份目标，动作就能协作。 | Connect them to the same target data, and the actions can work together. |

**声音**：数据写入与读取各用一个短音；两个音合成一个和弦。

*制作注：FindTarget 和 MoveTo 是示意自定义节点，前者声明 goal 输出端口，后者声明 goal 输入端口。花括号表示 blackboard 键映射，不能省略。示例使用顺序执行，不演示线程同步。[Blackboard 与端口教程](https://www.behaviortree.dev/docs/tutorial-basics/tutorial_02_basic_ports/)。*

## Ⅷ｜03:07–03:31 · 组合 / C++ & XML

**画面**

左侧为 C++ 自定义节点，右侧为 XML 和同步生成的树。展示 `Pick`、`MoveTo` 等已有节点被组合成不同任务；一段反复出现的取放流程折叠为 `SubTree`，再接入另一棵树。

屏幕短句：**写好动作，组合任务。**

| 时间 | 中文旁白／字幕 | English subtitles |
| --- | --- | --- |
| 03:08–03:15 | 用 C++ 实现动作，用 XML 描述它们的组合。 | Implement actions in C++. Describe their composition in XML. |
| 03:16–03:23 | 已有节点，可以重新编排成新的任务。 | Existing nodes can be rearranged into new tasks. |
| 03:24–03:30 | 一段完整流程，也能封装成子树，再次使用。 | A complete workflow can become a reusable subtree. |

**声音**：同一个音乐动机重新组合，呼应节点复用。

*制作注：只重组已有节点和参数时，可修改 XML 后重新加载；新增或修改 C++ 节点实现仍需编译。画面不暗示编辑 XML 会自动热更新正在运行的树。[官方仓库](https://github.com/BehaviorTree/BehaviorTree.CPP)、[XML 格式](https://behaviortree.dev/docs/learn-the-basics/xml_format/)。*

## Ⅸ｜03:31–03:59 · 看见 / OBSERVABILITY

**画面**

进入 Groot2 编辑界面，或明确标注“监控概念示意”的自制画面。播放同一段送货任务：移动节点长时间保持 RUNNING，随后转红，备用分支亮起。下方时间轴停在失败发生的瞬间，再往前回看。

最后分屏：左边是机器人，右边是执行路径，两者一一对应。

屏幕短句：**哪一步在运行，哪一步改变了走向。**

| 时间 | 中文旁白／字幕 | English subtitles |
| --- | --- | --- |
| 03:32–03:39 | 机器人停下了，程序走到了哪一步？ | The robot has stopped. Where is the program now? |
| 03:40–03:47 | 配合 Groot2，可以编辑行为树，观察节点状态。 | With Groot2, you can edit the tree and inspect node states. |
| 03:48–03:55 | 再沿着执行记录，回看哪一步改变了走向。 | Follow the execution log to see where the behavior changed. |

03:55–03:59 无旁白，留给时间轴回放和分支切换。

**声音**：降低音乐密度，突出时间轴上的点击声；回放完成时引入片尾主题。

*制作注：真实录屏需要配置节点模型及监控连接，并确认所用 Groot2 版本与许可证支持展示的功能；本稿不承诺所有功能免费。状态记录帮助定位执行路径，不自动证明底层故障原因。[Groot2 集成教程](https://www.behaviortree.dev/docs/tutorial-basics/tutorial_11_groot2/)、[Groot2 功能页](https://behaviortree.dev/groot/)。*

## 终章｜03:59–04:23 · 让决策生长 / THE SHAPE OF DECISION

**画面**

03:59–04:07 节拍蒙太奇：三种状态、顺序点亮、备用路线、条件重查、数据传递。

04:07–04:15 回到开头的目标台，机器人完成一次送达。镜头上升，地面轨迹与行为树重叠，再缓缓收束到最初的根节点。

04:15–04:23 金色片名出现，随后补上官网地址。最后一枚光点从根节点出发，淡出至黑场。

| 时间 | 中文旁白／字幕 | English subtitles |
| --- | --- | --- |
| 04:00–04:06 | 一个动作，报告自己的结果。 | An action reports its result. |
| 04:07–04:13 | 一棵树，组织下一步的选择。 | A tree organizes what happens next. |
| 04:15–04:20 | BehaviorTree.CPP，让决策生长。 | BehaviorTree.CPP. The shape of decision. |

**落版文字**

> BehaviorTree.CPP
>
> 让决策生长
>
> 从你的第一棵行为树开始。
>
> behaviortree.dev

**参考作品**：本片的视觉风格与叙事节奏参考本地仓库[《抽象代数：结构之美》](/home/w/projects/LibVault/abstract-algebra-promo)。

**声音**：回到片头的音色，和声在片名处解决；最后三秒只留泛音尾声。

## 制作附录：关键演示的语义约束

这些说明用于制作与技术审校，不进入旁白。

| 镜头 | 必须正确表达的行为 |
| --- | --- |
| Tick | 按控制节点规则传播；一次 tick 可以经过多个瞬间成功的节点，不固定等于“完成一个动作”。 |
| Sequence | 成功才推进；失败返回失败；运行中不执行后面的兄弟节点。 |
| Fallback | 失败才尝试下一个；成功停止尝试；运行中等待该分支后续结果。 |
| ReactiveSequence | 重新检查前置条件；条件失败时 halt 正在运行的后续子节点。 |
| 动作中断 | 展示取消请求与底层响应过程，避免把树状态变化画成机械系统瞬时停止。 |
| StatefulActionNode | 回调保持短小；RUNNING 表示工作未完成，不代表为该节点自动创建线程。 |
| Blackboard | 明确生产者、消费者和端口；教学示例在同一作用域内，不暗示子树会自动共享全部数据。 |
| XML | 使用已注册节点；XML 编排能力不等于内置导航、识别或抓取能力。 |
| Groot2 | 实际录屏核对功能授权；自制界面标注示意，不能冒充实际产品界面。 |

第五章的示意 XML 如下。`BatteryOK`、`Deliver` 和 `ReturnAndRecharge` 都需要自行实现并注册；此段用于动画核对，不是可直接控制机器人的程序。

```xml
<root BTCPP_format="4" main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <Fallback>
      <ReactiveSequence>
        <BatteryOK/>
        <Deliver/>
      </ReactiveSequence>
      <ReturnAndRecharge/>
    </Fallback>
  </BehaviorTree>
</root>
```

此树在送达失败或电量检查失败时都会进入返航充电分支。演示只表现后者。返航充电过程中，普通 Fallback 继续 tick 返航节点；该示例不承诺每轮重试送达，也不实现充电后续做原任务。

## 录音与剪辑交接

- 每个表格中文行作为独立录音句，句尾留出干净余量；英文不必另录，默认作为第二行字幕。
- `tick` 读作“踢克”；`Sequence`、`Fallback` 和类名首次出现时让屏幕文字先于旁白约半秒。录音可将 `ReactiveSequence` 读作“响应式顺序节点”，将 `StatefulActionNode` 读作“有状态动作节点”，英文 API 名仍保留在画面上。
- 画面中的状态文字与旁白字幕分层。长英文字幕按语义断成两行，避免覆盖树节点。
- 本稿时长为分镜目标，尚未进行配音试读。成片锁定 04:23 前，优先调整无旁白留白与转场长度，保持规则演示完整。
