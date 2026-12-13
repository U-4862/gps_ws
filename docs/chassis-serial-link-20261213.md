# 底盘串口断链排查记录 — 2026-12-13

> **状态**：**未闭环**。现场确认「底盘接线有问题」，等硬件修复后按本文 §7 判据复测。
> **一句话结论**：我方链路（设备节点 / 驱动 / 权限 / 帧编码 / 写入）逐层验证健康，
> **故障在下位机侧** —— 主控未运行，或 CH340 与下位机之间 TX/RX 接线断/接错口/未共地。

## 1. 现象

| 时间 | 动作 | 期望 | 实测 |
|---|---|---|---|
| 17:35 | `chassis-jog.py --axis x --stick 50 --duration 1.5`（46 帧） | 前进 ≈0.4 m | 车未动 |
| 17:38 | `--stick 60 --duration 1.5`（54 帧，带 odom 量测） | 前进 0.5–0.8 m | 位移 **8.9 mm** |
| 17:43 | `chassis-scan.py` 8 波特率 × 4 电平 × 12 零帧 | 任一组有回传 | **32/32 组 `bytes=0`** |
| 17:44 | 静置只读 5.0 s | ≥100 帧 `0xEF`（约 2700 B） | **0 字节** |
| 17:52 | `--stick 120 --duration 1.2`（47 帧） | 前进约 0.9 m | 位移 **9.0 mm** |
| 17:53 | 静置只读 3.0 s | ≥60 帧 `0xEF`（约 1600 B） | **0 字节** |

三个不同 stick 量（50/60/120）得到的位移是 8.9 / 9.0 / 9.0 mm —— **与指令大小完全无关**，
是 FAST_LIO 的固定噪声底，不是运动。同时 `twist.linear` 峰值恒 `0.0000 m/s`。

## 2. 环境快照

```
/dev/ttyUSB0        crw-rw---- root:dialout 188,0   17:35 打开过
/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 -> ../../ttyUSB0   17:11:27 枚举
lsusb               Bus 001 Device 012: ID 1a86:7523 QinHeng CH340 serial converter
权限                w 用户在 dialout 组
占用                /proc/*/fd 扫描：无任何进程持有 ttyUSB0
USB 全枚举          只有 CH340；无 0483 STM32 / DFU / CDC 设备
modem 线状态        仅 DTR+RTS（我方拉高），CTS/DSR/CAR 全 0
tty 节点时间        仍为 17:35，by-id 仍为 17:11 → 期间未拔插重枚举
```

与固化事实一致：`docs/calibration-speed.md:25` 记录底盘串口 =
`/dev/ttyUSB0`、CH340（`1a86:7523`）、**115200 8N1**。

## 3. 归因推理

固件对 `0xEF` 帧的处理是**无条件发送**，不依赖上位机握手：

- 帧格式 27 B、头 `0xEF`、尾 `0xFE`、`Σ[0..24] & 0xFF`（含帧头）
- 20 Hz 输出（`IMU_TX_DECIM = 5`，底层采样 100 Hz）
- 出处：`docs/psi-3src-assertion.md:21`、`app/usart_it.c:635`

因此 **零回传只有两个可能性**：

1. 主控 MCU 没在跑（未上电 / BOOT0 烧写模式 / 固件未烧入 / 卡死在初始化）
2. 下位机 TX → CH340 RX 这段物理链路断（断线 / 接到其它 UART / TX-RX 接反 / 未共地）

**关键辨析**：急停只能解释「车不动」，不能解释「零回传」。急停切断的是电机驱动电源，
主控仍会继续按 20 Hz 发 IMU 帧。既然一个字节都没有，就不该往急停/速度/门禁方向找。

## 4. 已排除

| 假说 | 排除依据 |
|---|---|
| 摇杆量太小 / 落在死区 | `stick 120` 远超死区 10.9，位移仍是 9 mm |
| 波特率不对 | 9600–921600 共 8 档全扫，均零回传 |
| DTR/RTS 当复位/使能，电平不对 | 4 种电平组合 × 8 档波特率 = 32 组，全零 |
| 串口被别的进程占着（一 tty 一读者） | `/proc/*/fd` 全表扫描无持有者 |
| 权限不足 / 设备不存在 | `dialout` 组正常，`by-id` 链接正常 |
| 门禁拦截 | 全程走 `chassis-jog.py` 开环路径，不读 odom、无任何前置检查 |
| 「新协议只有下行」 | 那是 `gps_ws` 侧没有解析器；固件侧照样在发，见 §3 |
| 下位机被动等握手帧才回 | 发帧（100+ 帧）与读回传同进程同 fd 并发进行，仍然零字节 |
| CH340 与内核驱动故障 | 写入 100+ 帧全部成功无 `OSError`；`TIOCM_LOOP` 返回 `EINVAL` 只能说明 ch341 没实现内核回环，不构成健康证明 |

## 5. 未验证项（需人手或仪表）

- 下位机主控灯色/闪烁、OLED、蜂鸣器状态 —— 区分「板子死了」与「板子活着但串口断」
- CH340 模块 TXD↔RXD 物理短接回环（`chassis-scan.py --loopback`）—— 分清转接板与下位机
- 万用表量 CH340 模块 RX 脚对 GND 电压 —— 最能一步定死，判据见 §6

## 6. 现场定位树

**① 看板子（10 s）**
主控灯亮且闪？→ 板子在跑，问题在线。
亮但不闪 / 不亮 → 查供电、电源开关、**BOOT0 跳线是否被拨到 1**（上电、灯亮、
串口完全无响应的典型故障）。

**② 短接回环（1 min）**
拔掉接底盘那一头，把 CH340 模块 **TXD 与 RXD 两针短接**：

```bash
cd /home/w/projects/projects/gps_ws && python3 scripts/chassis-scan.py --loopback --combos 1
```

收回自己发出的字节 → 转接板+驱动+代码全好，故障在模块与下位机之间。
收不回 → 换 USB 线、换 USB 口，再看 `dmesg | grep -i ch34`。

**③ 量电压（万用表）** — CH340 模块 **RX 脚对 GND**：

| 读数 | 结论 |
|---|---|
| 稳定 3.3 V | 线通，下位机没在发 → **MCU 没在跑** |
| 0 V / 悬空 | **线断或下位机没电** |
| 1.5–3.3 V 间乱跳 | 下位机在发 → 回到接收配置/波特率，需继续查 |

## 7. 修复后的复测判据（唯一验收口径）

```bash
# 判据：3 s 内收到 ≥60 帧 0xEF（≥1600 字节），且 0xEF 计数 ≥60
cd /home/w/projects/projects/gps_ws && python3 - <<'PY'
import os, termios, time
fd=os.open('/dev/ttyUSB0', os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
a=termios.tcgetattr(fd); a[0]=a[1]=0
a[2]=termios.CLOCAL|termios.CREAD|termios.CS8; a[3]=0
a[4]=a[5]=termios.B115200
a[6]=list(a[6]); a[6][termios.VMIN]=0; a[6][termios.VTIME]=0
termios.tcsetattr(fd, termios.TCSANOW, a)
buf=bytearray(); t0=time.time()
while time.time()-t0 < 3.0:
    try: d=os.read(fd, 65536)
    except BlockingIOError: d=b''
    if d: buf+=d
    else: time.sleep(0.02)
os.close(fd)
print(f'{len(buf)} 字节, 0xEF {buf.count(0xEF)} 次 -> '
      + ('PASS 链路已恢复' if buf.count(0xEF) >= 60 else 'FAIL 仍然断链'))
PY
```

PASS 后再按顺序验：
1. `scripts/imu3-probe.py --dry-run` — 三源就绪门禁（A 雷达 IMU / B 底盘 0xEF / C odom）
2. 低速点动确认方向与增益：`scripts/chassis-jog.py --axis x --stick 50 --duration 1.0`
3. 提速：`--stick 120`（≈0.94 m/s）→ `--stick 150 --allow-full`（慢档实测 **1.17 m/s**，
   见 `docs/calibration-speed.md:11`）

## 8. 复现命令全集

```bash
# 只读探测（不开环、不驱动）
python3 - <<'PY'  # 见 §7
PY
# 波特率 × 电平扫描（只发零帧，不驱动电机）
python3 scripts/chassis-scan.py --device /dev/ttyUSB0
# 转接板回环自测（需先物理短接 TXD-RXD）
python3 scripts/chassis-scan.py --loopback --combos 1
# 开环点动 + odom 量测
python3 /tmp/jog_measure.py --axis x --stick 60 --duration 1.5
```

## 9. 待办

- [ ] 现场按 §6 定位到具体环节（板子 / 线 / 转接板）
- [ ] 接线修复后跑 §7 判据，PASS 才继续
- [ ] 复测通过后回填本文件结论段，并更新 `docs/scripts-inventory.md` 的排查入口
