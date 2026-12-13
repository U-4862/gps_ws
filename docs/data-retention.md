# 实测数据保留 · 验证方案

> 对象：2026-12-13 落地的两条改动 —— `AGENTS.md` 的「实测数据保留」章节、`scripts/gps-test-bag.sh` 的默认录制话题。
> 用法：**每次真机实测收尾**按 §3 逐层过一遍，把结果填进 §5 的表。
> 原则：只在真机上验不到的项，明确标为「未验证」，不用仿真结论顶替（仿真只代表模型内行为）。

---

## 1. 验证对象

| 改动 | 位置 | 期望的生效形态 |
| --- | --- | --- |
| 规则条文 | `AGENTS.md` → `## 实测数据保留（2026-12-13 用户要求）` | 后续会话开篇即加载；收尾必须提醒落盘 |
| 默认录制话题 | `scripts/gps-test-bag.sh:61` `DEFAULT_TOPICS` | `/livox/lidar` 在列；不覆盖时自动生效 |
| （配套）判定口径 | `scripts/gps-test-bag.sh:238-280` `render_bag_report()` | 单条 topic 缺数据**不**判 FAIL，只有 metadata 缺失或总消息为 0 才 FAIL |

---

## 2. 分层

| 层 | 环境 | 验什么 | 耗时 |
| --- | --- | --- | --- |
| **V0** | 任意 | 改动本身存在且语法正确（静态） | 10 s |
| **V1** | 无硬件（`--sim`） | 多一个话题**没有把原有流程搞坏**（回归） | ~1 min |
| **V2** | 真机 | `/livox/lidar` 真能录到；PCD 真能存；起始信息真能记 | ~5 min |
| **V3** | 任意 | 归档到 `tmp_data` 且逐文件核对 | ~1 min |

V1 是**唯一能在本机闭环的一层**，也是本次改动最大的回归风险所在——必须跑。

---

## 3. 每层的命令与判据

### V0 · 静态

```bash
cd /home/w/projects/projects/gps_ws

bash -n scripts/gps-test-bag.sh                          # 语法
grep -n 'DEFAULT_TOPICS=' scripts/gps-test-bag.sh        # 应为 61 行，且含 /livox/lidar
grep -c '/livox/lidar' scripts/gps-test-bag.sh           # ≥2（注释 1 次 + 数组 1 次）
grep -c '实测数据保留' AGENTS.md                          # =1
git diff --stat AGENTS.md scripts/gps-test-bag.sh        # 只应有这两处
```

| 判据 | 通过 |
| --- | --- |
| `bash -n` | 退出码 0 |
| `DEFAULT_TOPICS` 行 | 同时出现 `/livox/lidar` 与 `/livox/imu` |
| `git diff --stat` | 只有 `AGENTS.md` 与 `scripts/gps-test-bag.sh`（`Gps_node.cpp` 的改动属用户本人，不算本次） |

### V1 · 无硬件回归（必跑）

```bash
cd /home/w/projects/projects/gps_ws
scripts/gps-test-bag.sh 2>&1 | tail -20
echo "退出码=$?"
```

看三个地方：

| 检查点 | 通过判据 | 失败就说明 |
| --- | --- | --- |
| 退出码 | `0`（`1` 也可以接受，但需在 `gpsnode/report.md` 里找到与本改动无关的原因） | `2`/`4` = 前置或 bag 空，改动引入了问题 |
| `test-reports/<stamp>/bag-report.md` 的 `topics：` 行 | 含 `/livox/lidar` | 数组没生效或被 `--topics` 覆盖 |
| `bag-report.md` 的「每条 topic 录到的量」 | `/livox/lidar` 显示 0 条**或**干脆不出现——**两者都算通过**（无硬件本来就没有点云；依据 `gps-test-bag.sh:242-247`，单话题缺数据不判 FAIL） | — |
| `bag.log` 里 | 不应出现 `Unknown message type` / `Failed to create subscription` | livox `CustomMsg` 类型解析问题（真机上会致命） |

**反向判据（这一层真正要防的）**：加了 `/livox/lidar` 之后，原来 `--sim` 模式必须仍然 `PASS`。若从 PASS 掉成 FAIL，说明 rosbag2 对「声明了但没出现的自定义消息话题」处理不当，那就得改成「真机模式下才追加该话题」。

### V2 · 真机（唯一能证明「雷达原始数据真的留下来了」）

```bash
# 1) 前置：驱动 + FAST_LIO 在跑，点云有频率
ros2 topic hz /livox/lidar          # 期望 ≈10 Hz（低于 5 Hz 先查驱动/网络 192.168.1.123）

# 2) 跑测 + 录包（显式列话题，比默认更严，避免漏 tf）
scripts/gps-test-bag.sh --live --yes-move \
  --topics /livox/lidar,/livox/imu,/Odometry,/odom_map,/tf,/tf_static

# 3) 验 bag 里真有点云
ros2 bag info test-reports/<stamp>/bag | grep -A3 'livox/lidar'
```

| 判据 | 通过 |
| --- | --- |
| `/livox/lidar` 消息数 | **> 0**，且与时长匹配（10 Hz × 秒数，允许 −20%） |
| bag 体积 | 显著大于纯 odom 的包（点云是主要体积） |
| `bag-report.md` | 结论行 `✓ PASS`；`metadata.yaml` = 有 |
| `scripts/bag-odom-check.py` 或 `judge-run.py` | 能读到 odom，不因新增话题而报错 |

**PCD 落盘（建图任务才需要）**：

```bash
ros2 service call /map_save std_srvs/srv/Trigger {}
scripts/save-map.sh          # 复核：文件存在、点数 >0、mtime 是刚才
```

判据：`map_file_path` 指向的文件字节数 >0 **且** mtime 晚于服务调用时刻（服务不检查写失败，会静默返回 success，见 AGENTS.md）。

**起始信息**（当前**手工**记录，`run.json` 尚未有脚本生成）：

```bash
# 与 bag 同目录，手工落一份；字段固定，后续脚本才好读
cat > test-reports/<stamp>/run.json <<'EOF'
{
  "start_field_xy": [10.65, 0.35],
  "heading_field_deg": 0.0,
  "psi_deg": null,
  "env": {"GPS_FRAME_DELTA_DEG": null, "GPS_FRAME_DELTA_FROM_YAW": "1"},
  "lio_boot_time": null,
  "first_odom": {"x": null, "y": null, "yaw_deg": null},
  "speed_mps": 0.15,
  "note": ""
}
EOF
```

判据：`start_field_xy` 与 `first_odom` 都在，且 `first_odom` 能证明「锚点就是摆放点」（P1/P2 口径见 `docs/psi-recheck.md`）。

### V3 · 归档

```bash
D=/home/w/projects/projects/tmp_data/gps_runs/$(date +%Y%m%d)_<用途>
mkdir -p "$D"
cp -a test-reports/<stamp>/bag test-reports/<stamp>/run.json "$D"/

# 逐文件核：字节数 + md5，两侧都要一致才允许删源
for f in "$D"/bag/*.db3*; do
  b=$(basename "$f")
  cmp -s "$f" "test-reports/<stamp>/bag/$b" && echo "OK $b" || echo "MISMATCH $b"
  md5sum "$f" "test-reports/<stamp>/bag/$b"
done
```

| 判据 | 通过 |
| --- | --- |
| 每个文件 | 字节数 + md5 全一致 |
| 删源后 | `ros2 bag info "$D/bag"` 仍能正常打开、消息数不变 |

---

## 4. 本机验不了、必须真机确认的项

| 项 | 为什么验不了 | 什么时候补 |
| --- | --- | --- |
| `/livox/lidar` 的 `CustomMsg` 能否被 rosbag2 订阅 | 需要 livox 驱动与 `livox_ros_driver2` 类型支持在线，本机无硬件 | 第一次真机跑测（V2） |
| 点云录制对 CPU/磁盘的负担（10 Hz 点云 ≈ MB/s 级） | 同上 | V2 时看 `bag.log` 有无丢帧告警、`df -h` 余量 |
| PCD 静默失败的最终判定 | 服务不检查返回值 | V2 时以文件字节数与 mtime 为准 |
| `run.json` 自动化 | 生成脚本尚未实现 | 见 §6 待补 |

---

## 5. 验收记录表（每次跑测填一行）

| 日期 | 模式 | topics | `/livox/lidar` 条数 | bag 大小 | 退出码 | 判定 | 备注 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| | | | | | | | |

---

## 6. 未完成项（缺口，不当作已落地）

1. **`run.json` 没有生成脚本** —— 规则要求了字段，但目前靠手工 `cat >`。建议补 `scripts/run-info.py`：读 ROS 参数 + 首个 odom 样本 + 环境变量 → 写 JSON，带 `--dry-run`。
2. **`gps-test-bag.sh` 没有「起始信息」采集** —— 它只录话题，不记摆位/朝向/ψ。
3. **点云录制体积未评估** —— 10 Hz MID360 转 bag 的体积/分钟尚无实测值，长期跑要考虑 `--compress`（zstd）或分卷。

---

## 7. 回滚

```bash
# 只回滚本次两处改动
git checkout -- scripts/gps-test-bag.sh AGENTS.md

# 文档类新文件直接删
rm -f docs/data-retention.md docs/psi-recheck.md
```

回滚后 `scripts/gps-test-bag.sh` 的 `DEFAULT_TOPICS` 恢复为不含 `/livox/lidar`——**此时雷达原始数据将不被保留**，回滚前请确认这是有意为之。
