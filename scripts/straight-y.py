#!/usr/bin/env python3
"""只发「世界系 +y」一个方向的指令帧 —— 不读 odom 也能跑，可选带量测。

为什么需要它
------------
`tst_path_3` 首段就是纯 +y（10.65,0.35 → 10.65,1.00 → 10.65,1.45），
但**底盘要的 x/y 不是 odom 世界系**，两者差一个帧间夹角 Δ：

    Δ = 「底盘世界系 +x」相对「odom 世界系 +x」的夹角

所以直接发 cy≠0 并不等于往 odom +y 走。本脚本按 Δ 反解，只发这一个方向：

    cx = cos(90° − Δ) · stick
    cy = sin(90° − Δ) · stick

2026-12-13 实测该批次：底盘 +y → odom +x，故 Δ = −90.1°，
反解后要往 odom +y 走必须发 **cx ≈ −stick**（即底盘 −x）。

⚠ Δ 只在**本次底盘上电批次**有效。底盘掉电、或串口断 > 200 ms 触发的
   世界系重锚，都会让 Δ 失效 —— 那时必须重标（scripts/chassis-frame-probe.py）。

用法
----
    scripts/straight-y.py --dry-run                     # 只打印会发的帧，不碰串口
    scripts/straight-y.py --stick 35 --duration 3       # 发 3 s 的 odom +y
    scripts/straight-y.py --delta-deg -90.1 --measure   # 同时用 odom 量位移/速度
    scripts/straight-y.py --frame chassis               # 跳过 Δ 转换，直接发底盘 +y
    scripts/straight-y.py --stick 80 --allow-full       # 超过软上限 60 必须显式放行

安全约定
--------
  · 退出路径（含 Ctrl-C / 异常）无条件补发停车帧；
  · 摇杆量 > STICK_SOFT_CAP 默认拒发，需 --allow-full；
  · 一条 tty 只能有一个读者：跑之前确认没有别的进程占着 --device；
  · 总位移 ≈ 实测速度 × duration。本机实测 2026-12-13：stick 35 短脉冲约
    0.19 m/s（长脉冲因 1.4 s 启动延迟会明显偏低），跑之前先清空前方。
"""
from __future__ import annotations

import argparse
import math
import os
import struct
import sys
import termios
import time

STICK_FULL_SCALE = 150.0     # 摇杆满量程
STICK_DEADZONE = 10.9        # 下位机死区折算值
STICK_SOFT_CAP = 60.0        # 超过默认拒发
FRAME_LEN = 30
HEAD, TAIL = 0xFF, 0xFE
TARGET_DEG = 90.0            # 想要的世界系方向：+y


def build_frame(x: float = 0.0, y: float = 0.0, z: float = 0.0) -> bytes:
    """30 字节定长帧（与 Chassis/SerialChassis.hpp 的 chassis_protocol 一致）。"""
    payload = struct.pack("<fff", float(x), float(y), float(z))
    payload += struct.pack("<fff", 0.0, 0.0, 0.0)      # translation/high_err/front_err
    payload += bytes([0, 0, 0])                        # route / block / error（协议顺序）
    csum = sum(payload) & 0xFF
    return bytes([HEAD]) + payload + bytes([csum, TAIL])


def open_port(device: str, baud_const: int) -> int:
    fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_SYNC)
    attrs = termios.tcgetattr(fd)
    cc = list(attrs[6])
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW,
                      [0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL, 0,
                       baud_const, baud_const, cc])
    return fd


def holders(device: str) -> list[str]:
    """谁占着这个 tty（不含本进程）。"""
    out = []
    me = str(os.getpid())
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or pid == me:
            continue
        fddir = f"/proc/{pid}/fd"
        try:
            for fd in os.listdir(fddir):
                try:
                    if os.readlink(f"{fddir}/{fd}") == device:
                        cmd = open(f"/proc/{pid}/cmdline", "rb").read().replace(b"\0", b" ").decode(errors="replace")
                        out.append(f"PID {pid}: {cmd[:80]}")
                        break
                except OSError:
                    continue
        except OSError:
            continue
    return out


def solve(delta_deg: float, stick: float) -> tuple[float, float]:
    """把「世界系 +y」反解成底盘世界系的两个分量。"""
    delta = math.radians(delta_deg)
    th = math.radians(TARGET_DEG)
    return (math.cos(th - delta) * stick, math.sin(th - delta) * stick)


def main() -> int:
    ap = argparse.ArgumentParser(description="只发世界系 +y 方向的 30 字节底盘帧")
    ap.add_argument("--device", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--frame", choices=["odom", "chassis"], default="odom",
                    help="odom=按 Δ 反解后发（默认，往 odom +y 走）；chassis=直接发底盘 +y")
    ap.add_argument("--delta-deg", type=float, default=-90.1,
                    help="帧间夹角 Δ（度），本批上电实测 -90.1，换批次须重标")
    ap.add_argument("--stick", type=float, default=35.0, help="摇杆量 0~150（默认 35）")
    ap.add_argument("--duration", type=float, default=3.0, help="保持时长 s（默认 3）")
    ap.add_argument("--rate", type=float, default=20.0, help="帧率 Hz（默认 20）")
    ap.add_argument("--ramp", type=float, default=0.2, help="起停斜坡 s（默认 0.2）")
    ap.add_argument("--hold-after-stop", type=float, default=0.4, help="停车帧补发时长 s")
    ap.add_argument("--measure", action="store_true", help="用 /Odometry 量位移与速度（需 ROS 环境）")
    ap.add_argument("--odom-topic", default="/Odometry")
    ap.add_argument("--allow-full", action="store_true", help="允许摇杆量 > 60")
    ap.add_argument("--dry-run", action="store_true", help="只打印帧，不打开串口")
    args = ap.parse_args()

    baud_const = getattr(termios, f"B{args.baud}", None)
    if baud_const is None:
        print(f"termios 里没有 B{args.baud}", file=sys.stderr)
        return 2

    if abs(args.stick) > STICK_SOFT_CAP and not args.allow_full:
        print(f"✗ 摇杆量 {args.stick:g} 超过软上限 {STICK_SOFT_CAP:g}；"
              f"确认前方净空后加 --allow-full", file=sys.stderr)
        return 2
    if abs(args.stick) < STICK_DEADZONE:
        print(f"⚠ 摇杆量 {abs(args.stick):g} 低于死区 {STICK_DEADZONE:g}，底盘多半不动",
              file=sys.stderr)

    if args.frame == "chassis":
        cx, cy = 0.0, abs(args.stick)
        desc = f"底盘系 +y 直发（不做 Δ 转换）"
    else:
        cx, cy = solve(args.delta_deg, abs(args.stick))
        desc = f"世界 +y（Δ={args.delta_deg:+.1f}° → 底盘 x={cx:+.2f} y={cy:+.2f}）"

    motion = build_frame(cx, cy, 0.0)
    stop = build_frame(0.0, 0.0, 0.0)
    synth = math.hypot(cx, cy)

    print(f"▶ {args.device}  stick={args.stick:g}/{STICK_FULL_SCALE:g}  合成 {synth:.1f}")
    print(f"  {desc}")
    print(f"  运动帧 {motion.hex(' ')}")
    print(f"  停车帧 {stop.hex(' ')}")
    print(f"  计划 ramp {args.ramp}s + hold {args.duration}s + stop {args.hold_after_stop}s @ {args.rate} Hz")

    if args.dry_run:
        return 0

    if not os.path.exists(args.device):
        print(f"✗ {args.device} 不存在（板子没插？）", file=sys.stderr)
        return 2
    busy = holders(args.device)
    if busy:
        print(f"✗ {args.device} 已被占用（一 tty 一读者，先停掉那个进程）：", file=sys.stderr)
        for b in busy:
            print(f"    {b}", file=sys.stderr)
        return 4

    sampler = None
    samples: list[tuple[float, float, float, float]] = []
    if args.measure:
        try:
            import rclpy
            from nav_msgs.msg import Odometry
            from rclpy.node import Node
            rclpy.init()
            node = Node("straight_y_measure")

            def cb(msg):
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                 1 - 2 * (q.y * q.y + q.z * q.z))
                samples.append((time.monotonic(), p.x, p.y, yaw))

            node.create_subscription(Odometry, args.odom_topic, cb, 100)
            sampler = (rclpy, node)

            def spin(sec: float) -> None:
                end = time.monotonic() + sec
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.02)

            spin(1.2)                       # 起点采样
            if len(samples) < 5:
                print(f"⚠ {args.odom_topic} 样本不足，量测关闭", file=sys.stderr)
                sampler = None
        except Exception as exc:            # noqa: BLE001
            print(f"⚠ 量测不可用（{exc}），继续只发帧", file=sys.stderr)
            sampler = None

    fd = open_port(args.device, baud_const)
    sent = 0
    dt = 1.0 / args.rate

    def send(buf: bytes) -> None:
        nonlocal sent
        os.write(fd, buf)
        sent += 1

    try:
        steps = max(1, int(args.ramp / dt))
        for i in range(1, steps + 1):
            send(build_frame(cx * i / steps, cy * i / steps, 0.0))
            if sampler:
                sampler[0].spin_once(sampler[1], timeout_sec=0.02)
            time.sleep(dt)
        end = time.monotonic() + args.duration
        while time.monotonic() < end:
            send(motion)
            if sampler:
                sampler[0].spin_once(sampler[1], timeout_sec=0.02)
            time.sleep(dt)
        for i in range(steps, 0, -1):
            send(build_frame(cx * i / steps, cy * i / steps, 0.0))
            if sampler:
                sampler[0].spin_once(sampler[1], timeout_sec=0.02)
            time.sleep(dt)
    except KeyboardInterrupt:
        print("\n中断，立刻停车")
    finally:
        end = time.monotonic() + args.hold_after_stop
        while time.monotonic() < end:
            try:
                send(stop)
            except OSError:
                break
            time.sleep(dt)
        os.close(fd)

    print(f"✓ 发完 {sent} 帧，末帧为停车帧")

    if sampler:
        rclpy, node = sampler
        end = time.monotonic() + 0.6
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
        if len(samples) >= 5:
            t0, x0, y0, yaw0 = samples[0]
            t1, x1, y1, yaw1 = samples[-1]
            d = math.hypot(x1 - x0, y1 - y0)
            ang = math.degrees(math.atan2(y1 - y0, x1 - x0))
            v = d / max(1e-6, t1 - t0)
            print(f"  量测：位移 {d*1000:.1f} mm  方向 {ang:+.1f}°（目标 {TARGET_DEG:+.0f}）"
                  f"  偏差 {ang-TARGET_DEG:+.1f}°")
            print(f"        平均速度 {v:.4f} m/s   yaw 变化 {math.degrees(yaw1-yaw0):+.1f}°")
            if d < 0.015:
                print("        ✗ 位移 <15 mm：车没动 —— 先查卡滞/底盘供电，别继续加力")
        node.destroy_node()
        rclpy.shutdown()

    return 0


if __name__ == "__main__":
    sys.exit(main())
