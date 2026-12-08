#!/usr/bin/env python3
"""开环点动底盘：不依赖 ROS、不依赖 odom，直接往 30 字节帧里塞很小的摇杆量。

为什么需要它：Gps_node（gps_pp_test）订阅 /odom_map，没 odom 时 30 s 一帧都不发；
要「先确认底盘能不能动、串口通不通、协议对不对」，一条最短路径就是用本脚本开环
发几帧。它不闭环、不知道车在哪——所以默认又短又慢，退出必发停车帧。

协议（与 Chassis/SerialChassis.hpp 的 chassis_protocol 一致，30 字节定长）：
  [0]      0xFF
  [1..4]   x   float LE   摇杆量，满量程 ±150 ↔ 目标世界速度 ±3.75 m/s
                           （板上还有慢档 6.0 / 快档 12.0 缩放：±150 实车约 1.2 / 2.4 m/s）
  [5..8]   y   float LE
  [9..12]  z   float LE
  [13..16] translation_distance  float LE (mm)
  [17..20] high_err              float LE (mm)
  [21..24] front_err             float LE (mm)
  [25]     route_flag
  [26]     transmit_block_flag
  [27]     error_flag
  [28]     checksum = (Σ[1..27]) & 0xFF
  [29]     0xFE

用法：
    scripts/chassis-jog.py --dry-run                 # 只打印字节，不碰串口
    scripts/chassis-jog.py                            # 默认：x 前进 0.15 m/s × 1.2 s
    scripts/chassis-jog.py --axis y --speed 0.15 --duration 1.0
    scripts/chassis-jog.py --axis z --speed 0.5      # 自转，z 满量程也是 150
    scripts/chassis-jog.py --device /dev/ttyUSB0 --speed 0.12 --duration 2.0

安全约定：Ctrl-C / 异常退出都会补发停车帧；总位移 ≈ speed × duration。
0.15 m/s × 1.2 s ≈ 0.18 m。先架空轮子或清空前方再说。
"""
from __future__ import annotations

import argparse
import math
import os
import struct
import sys
import termios
import time

STICK_FULL_SCALE = 150.0    # 摇杆满量程
WORLD_FULL_SCALE = 3.75     # 满量程对应的「目标世界速度」m/s（Docs/xcom_测试报文.txt）
SLOW_GEAR_ACTUAL = 1.2      # CH[8]=慢档时 ±150 的实车速度（快档 2.4）
STICK_DEADZONE = 10.9       # 下位机死区折算值；低于它大概率不动
FRAME_LEN = 30
STICK_SAFE = 25.0      # 实车验证的工作点：校准式 stick=v*95.48+10.9 → 约 0.15 m/s
STICK_SOFT_CAP = 60.0  # 超过这个量默认不发，必须 --allow-full
HEAD, TAIL = 0xFF, 0xFE


def build_frame(x: float, y: float, z: float,
                trans_mm: float = 0.0, high_err: float = 0.0, front_err: float = 0.0,
                route: int = 0, block: int = 0, error: int = 0) -> bytes:
    payload = struct.pack("<fff", float(x), float(y), float(z))
    payload += struct.pack("<fff", float(trans_mm), float(high_err), float(front_err))
    payload += bytes([route & 0xFF, block & 0xFF, error & 0xFF])   # 协议顺序≠结构体顺序
    csum = sum(payload) & 0xFF
    frame = bytes([HEAD]) + payload + bytes([csum, TAIL])
    assert len(frame) == FRAME_LEN, len(frame)
    return frame


def mps_to_stick(v: float) -> float:
    return v / WORLD_FULL_SCALE * STICK_FULL_SCALE


def open_port(dev: str, baud_const: int) -> int:
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0                                    # iflag：raw
    attrs[1] = 0                                    # oflag
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0                                    # lflag
    attrs[4] = baud_const                           # ★ 必须是 B115200=4098，不是 115200
    attrs[5] = baud_const
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    got = termios.tcgetattr(fd)
    if got[4] != baud_const or got[5] != baud_const:
        raise RuntimeError(f"波特率没设上：ispeed={got[4]} ospeed={got[5]}，期望 {baud_const}")
    return fd


def main() -> int:
    ap = argparse.ArgumentParser(description="开环点动底盘（30 字节协议）")
    ap.add_argument("--device", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200, help="人类数字，内部换成 Bxxxx")
    ap.add_argument("--axis", choices=["x", "y", "z"], default="x")
    ap.add_argument("--stick", type=float, default=None,
                    help="直接给摇杆量 0~150（推荐，和 Docs/xcom_测试报文.txt 同口径；默认 50）")
    ap.add_argument("--speed", type=float, default=None,
                    help="目标世界速度 m/s（±150 ↔ ±3.75）；慢档实车约 0.32 倍")
    ap.add_argument("--duration", type=float, default=1.2, help="保持时长，秒")
    ap.add_argument("--ramp", type=float, default=0.3, help="起停斜坡时长，秒")
    ap.add_argument("--rate", type=float, default=20.0, help="帧率 Hz")
    ap.add_argument("--hold-after-stop", type=float, default=0.3, help="停车帧补发时长，秒")
    ap.add_argument("--hex", default=None,
                    help="直接发这一段十六进制（如文档现成报文），忽略 --axis/--stick/--speed")
    ap.add_argument("--allow-full", action="store_true",
                    help="允许摇杆量 > 60（默认拦下：实车 150 太快，2026-12-05 实测）")
    ap.add_argument("--dry-run", action="store_true", help="只打印字节")
    args = ap.parse_args()

    baud_const = getattr(termios, f"B{args.baud}", None)
    if baud_const is None:
        print(f"termios 里没有 B{args.baud}", file=sys.stderr)
        return 2

    if args.stick is None and args.speed is None:
        args.stick = STICK_SAFE               # 实车已验证的工作点，约 0.15 m/s
    sign = -1.0
    if args.stick is not None:
        stick_peak = abs(args.stick)
        sign = -1.0 if args.stick < 0 else 1.0
        desc = f"摇杆 {stick_peak:.1f}/150（慢档实车约 {stick_peak / STICK_FULL_SCALE * SLOW_GEAR_ACTUAL:.2f} m/s）"
    elif args.axis == "z":
        stick_peak = max(0.0, min(1.0, abs(args.speed))) * STICK_FULL_SCALE
        sign = -1.0 if args.speed < 0 else 1.0
        desc = f"摇杆 {stick_peak:.1f}/150"
    else:
        stick_peak = mps_to_stick(abs(args.speed))
        sign = -1.0 if args.speed < 0 else 1.0
        desc = f"目标 {abs(args.speed):.3f} m/s → 摇杆 {stick_peak:.1f}"
    if stick_peak < STICK_DEADZONE:
        print(f"⚠ 摇杆量 {stick_peak:.1f} 低于死区 {STICK_DEADZONE}，底盘多半不动；"
              f"试试 --stick {STICK_SAFE:g}", file=sys.stderr)
    if stick_peak > STICK_SOFT_CAP and not args.allow_full:
        print(f"✗ 摇杆量 {stick_peak:.1f} 超过安全上限 {STICK_SOFT_CAP:g}/150。"
              f"2026-12-05 实测：链路已通，150 满量程在慢档约 1.2 m/s，太快。"
              f"工作区间用 {STICK_DEADZONE:g}~{STICK_SOFT_CAP:g}（0.1~0.5 m/s）；"
              f"真要满速加 --allow-full，并确保车前 2 m 净空。", file=sys.stderr)
        return 2
    dt = 1.0 / args.rate

    def frame_at(stick: float) -> bytes:
        xyz = {"x": 0.0, "y": 0.0, "z": 0.0}
        xyz[args.axis] = sign * stick
        return build_frame(xyz["x"], xyz["y"], xyz["z"])

    raw = bytes.fromhex(args.hex.replace(",", " ")) if args.hex else None
    if raw is not None and len(raw) != FRAME_LEN:
        print(f"--hex 必须是 {FRAME_LEN} 字节，给了 {len(raw)}", file=sys.stderr)
        return 2
    stop = frame_at(0.0)
    if args.dry_run:
        print(f"axis={args.axis}  {desc}")
        print(f"运动帧 {(raw or frame_at(stick_peak)).hex(' ')}")
        print(f"停车帧 {stop.hex(' ')}")
        print(f"计划：ramp {args.ramp}s + hold {args.duration}s + stop {args.hold_after_stop}s"
              f" @ {args.rate} Hz")
        return 0

    if not os.path.exists(args.device):
        print(f"{args.device} 不存在（板子没插？）", file=sys.stderr)
        return 2

    fd = open_port(args.device, baud_const)
    sent = 0

    def send(buf: bytes) -> None:
        nonlocal sent
        try:
            os.write(fd, buf)
        except OSError as exc:
            print(f"写串口失败：{exc}", file=sys.stderr)
            raise
        sent += 1

    def hold(stick: float, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            send(motion_frame(stick))
            time.sleep(dt)

    def motion_frame(stick: float) -> bytes:
        return raw if raw is not None else frame_at(stick)

    print(f"▶ {args.device}  axis={args.axis}  {'raw hex' if raw else desc}")
    try:
        steps = max(1, int(args.ramp / dt))
        for i in range(1, steps + 1):                 # 起斜坡，避免速度突变
            hold(stick_peak * i / steps, dt)
        hold(stick_peak, args.duration)               # 匀速段
        for i in range(steps, 0, -1):                 # 落斜坡
            hold(stick_peak * i / steps, dt)
    except KeyboardInterrupt:
        print("\n中断，立刻停车")
    finally:
        end = time.monotonic() + args.hold_after_stop
        while time.monotonic() < end:
            send(stop)
            time.sleep(dt)
        os.close(fd)

    print(f"✓ 发完 {sent} 帧，末帧为停车帧 {stop.hex(' ')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
