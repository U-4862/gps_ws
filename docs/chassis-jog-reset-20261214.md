# 底盘 jog 复位现象记录 — 2026-12-14

- 记录时间：2026-12-14 23:21 CST（本地）
- 设备：`/dev/ttyUSB0`
- 命令（原样）：

```bash
python3 scripts/chassis-jog.py --device /dev/ttyUSB0 --axis y --stick 35 --rate 30 --duration 1.2 --ramp 0.3 --hold-after-stop 0.3
```

- 用户描述：执行该命令时，需要在底盘板上持续、快速地按复位键；约 1/10 的概率能成功驱动一次。其余情况不驱动。
- 备注：成功率为用户口述估计，未做计数统计、未留日志/波形。

（本条仅为现场记录，不含分析。）
