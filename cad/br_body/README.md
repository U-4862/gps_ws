# BR 概念车「车身」重建

源文件：`/home/w/Downloads/BR概念车.STEP`（SolidWorks 2026 导出，AP203，447 KB，零件无产品名）。

## 1. 这个文件里到底是什么

一个零部件都没命名，4 个实体，181 个面（173 平面 + 8 圆柱面），单位 mm：

| 实体 | 体积 | 包围盒 (mm) | 判断 |
|---|---|---|---|
| body | 42.51 L | x ±405，y −26…746，z −300…745 | 车架/车身主体，159 面 |
| wheel A | 0.64 L | x 131…270，y −26…127，z −217…−90 | 轮子（R76.5 × 35 宽） |
| wheel B | 0.65 L | x 102…271，y −26…127，z 122…267 | 轮子（镜像位） |
| skid | 0.01 L | x 102…268，y 20…22，z −215…−72 | 2 mm 滑板（轮舱底下） |

**只有 2 个轮子**（+X 侧的两个角），另两个角只有轮舱开口——所以它是概念件，不是可装配的整机。

### 结构（从面法向/平面偏距反推）

- **底盘板** 575 (X) × 570 (Z) × 20 厚，y 0…20；四角切角；四个轮舱口 **165 × 143**，位置 |x| 102.5…267.5，z 122…265 与 −215…−72。
- **轮子** R **76.5**，宽 **35**，轮心 (±210, 50.5, ±193)，**轮平面绕 Y 偏 49.1°**（轴线 (0.655, 0, 0.756)）——四轮 45° 斜置的全向底盘布局，不是常规阿克曼。
  - 轮心离地 76.5，所以地面在 **y = −26**，轮顶 127，比底盘面高 107。
- **中央箱体** 200 (X) × 700 (Y) × 550 (Z)，壁厚 20，z −235…315，顶面 y=720 上有一块 200×200 顶板（z 85…285）。
- **两根斜臂板**：20 厚平板，按 y = 278.6 / 498.6 两个高度成对出现，从箱体前上方 (±100, 315) 斜向伸到 (±405, 295)，再前伸到 (±325…345, 590)，端头各挂一块小板——不是实心翼板，是我第一版理解错的地方。
- **前立柱**：x ±305 两片 20 厚竖板，z 500…745，y 467…550，顶上还有一块面板。

## 2. 交付了什么

### A. 1:1 版：`BR_body_remaster.step` / `.stl`（推荐先用这个）

`remaster.py`：**几何一毫米不改**，只做四件事——补全轮子（+X 侧 2 个镜像到 −X，凑齐 4 个）、把地面移到 y=0、按零件命名、导出。

- `BR_body_remaster.step` — 装配体：`chassis_body` / `wheel_1..4` / `plate_1`
- `BR_body_remaster.stl` — 三角化，可直接进 Gazebo/3D 打印
- `chassis_plate.dxf` — 底盘板 0…20 切片，1:1 平面图（激光切割/放样）
- `BR_body_remaster_report.json` — 每个零件的包围盒与体积

总体积 **45.10 L**（原 43.82 L + 补的 2 个轮子 1.29 L，差在镜像面片重合，属正常）。

### B. 参数化版：`build_br_body.py` → `BR_body_rebuild.step` / `.stl`

所有尺寸集中在文件顶部的常量里，改一个数就能重出。体积 **42.66 L**，包围盒 x ±405、y 0…772、z −285…745。

四视图轮廓 IoU（原图 vs 参数化版，同一正交投影）：

| 视图 | iso | front | side | top |
|---|---|---|---|---|
| IoU | 0.67 | 0.54 | 0.90 | 0.47 |

**这个分数就是它现在的诚实水平**：侧视 0.90（箱体+柱+轮位对得上），俯视 0.47 是因为我把斜臂做成了实心板、原模型是斜置的细臂 + 端板。要拿去用，用 A 版；要让尺寸可改、结构可简化，用 B 版再迭代。

## 3. 怎么重跑

```bash
cd cad/br_body
python3 remaster.py            # A 版：补轮、定向、命名、出 DXF
python3 build_br_body.py       # B 版：参数化重建
python3 build_br_body.py --check   # 只打印体积/包围盒
```

## 4. 还没做 / 需要你定的事

- **斜臂的精确形状**（现在是近似）。要 1:1 就得按面顶点重建那 6~8 块斜板，我可以做，但要逐面抄坐标。
- **轮子结构**：原文件轮子是「圆柱 + 轮毂凸台」的实心体，没有辐条/轴承位。要出加工图得重画。
- ~~要不要出 URDF/SDF~~ → **已做**，见第 5 节（目前只做了四个轮子 + 底盘板，没有车身/斜臂）。

## 5. 已经接进 Gazebo（四轮版）

按「只要四个轮子」做的仿真模型：**底盘板 + 4 个 45° 切向全向轮**，车身、斜臂、天线都没进来。

| 项 | 值 | 出处 |
|---|---|---|
| 底盘板 | 570 (X) × 575 (Y) × 20 mm，四角切角 + 4 个 165×143 轮舱口 | `chassis_plate.dxf` |
| 轮径 / 轮宽 | R 76.5 / 35 mm | STEP 实测 |
| 轮心 | (±193, ±210) mm（URDF 系），轮轴高 76.5 | STEP 实测 |
| 轮轴方向 | 沿半径向外（切向滚动，O-drive），47.41° = atan2(210,193) | 面法向拟合 |
| 整备质量 | 板 3.2 kg + 轮 4×0.35 kg | 假设，`base_link` 惯量按板算 |
| 雷达 | base 上方 0.20 m（离地 0.20） | 跟旧 `gps_bot`（离地 0.23）对齐，可改 |

文件：

- `src/gps_sim/urdf/gps_bot_br.urdf.xacro` — 机器人描述，`motion_model` 只接受 `planar`
- `src/gps_sim/meshes/chassis_plate.stl` — 由 `scripts/export_br_meshes.py` 从 STEP 抠出（已转到 URDF 坐标系、单位 m）
- `src/gps_sim/launch/gps_sim.launch.py` — 新增 `robot:=gps_bot|gps_bot_br`（默认仍是 `gps_bot`）
- `src/gps_sim/scripts/run_path.sh` — 新增 `ROBOT=` 环境变量，透传 `robot:=`

跑法：

```bash
# 只看车
./src/gps_sim/scripts/run_sim.sh robot:=gps_bot_br odom_topic:=/odom_map \
    motion_model:=planar spawn_x:=10.65 spawn_y:=0.35 spawn_yaw:=3.14159

# 跑一条折线（和两轮车同一条判据）
ROBOT=gps_bot_br OUT=docs/pp_br_path_2027 ./src/gps_sim/scripts/run_path.sh \
    "10.65,0.35 10.65,1.00 10.65,1.45 10.20,1.45 9.65,1.45 9.25,1.45 9.25,1.90"
```

验证（2026-12-13）：

- `base_link -> wheel_fl_link`：平移 (0.193, 0.210, 0.076)、yaw 47.41° —— 和 STEP 对得上
- `/odom_map` 出生点 = (10.65, 0.35, z≈1e-7)，基座落地
- 同一条 `tst_path_3`：2.54 m / 16.9 s / 横向 max 8.8 cm / 终点差 12.1 cm，和两轮版（2.54 m / 16.9 s / 9.0 cm / 12.4 cm）一致 —— 因为运动学还是 `planar_move`

**两个必须知道的坑**

1. `gz sdf -p` 会把 `package://gps_sim/meshes/x.stl` 转成 `model://gps_sim/meshes/x.stl`，而 `GAZEBO_MODEL_PATH` 里没有 gps_sim 的 share → 网格加载失败时**连模型插件一起废掉**（`/odom_map` 直接不出）。现在 `sim_env.sh` 已把 `install/gps_sim/share` 加进 `GAZEBO_MODEL_PATH`，`CMakeLists.txt` 也补了 `install(DIRECTORY … meshes …)`。
2. URDF 里没有 `joint_state_publisher` 插件，`/joint_states` 没有发布者，`robot_state_publisher` 就算不出 `base_link -> wheel_*`，RViz 里四个轮子不显示。BR 的 xacro 已经加上 `libgazebo_ros_joint_state_publisher.so`。

**没做的**：轮子只是外观（`planar_move` 直接置位、轮子摩擦设 0、不转）；真全向动力学要 4 路 `joint_velocity` 控制器 + 一个 /cmd_vel → 4 轮速的解算节点，`/odom` 也得自己积分。要就说一声。
