#!/usr/bin/env python3
"""四方向闭环点动薄包装：参数风格对齐 chassis-jog.py，底层唯一调用 gps_pp_test。

设计原则（单一控制核，不造第二份串口发帧脚本）：
  - 本脚本**不打开串口、不拼协议字节、不写控制律**；
  - 仅把 chassis-jog 风格命令行参数翻译成 `ros2 run gps gps_pp_test --ros-args ...`；
  - 方向为 2D 平动四方向（+x / -x / +y / -y，或 --axis x|y 配合正负位移/速度/摇杆）；
  - 默认启用相对起点锚定（首帧 /Odometry 平移），支持原地 +y → -y → +x → -x 往返；
  - 遵守闭环 C1 下限（min_stick=30）与软上限 60（超 60 需显式 --allow-full）。

用法：
    scripts/closed-jog.py --dir +y --distance 1.0 --dry-run
    scripts/closed-jog.py --dir -x --distance 0.8 --stick 35 --frame-delta-deg -82.1
    scripts/closed-jog.py --axis y --distance -1.0 --speed 0.28 --log-csv /tmp/ny.csv
    scripts/closed-jog.py --axis x --stick -35 --distance 1.0 --ramp 0.3 --hold-after-stop 0.3
    scripts/closed-jog.py --dir +x --distance 1.0 --print-cmd   # 仅打印命令，无需 ROS 环境
"""
from __future__ import annotations

import argparse
import shlex
import signal
import subprocess
import sys

VALID_DIRS = ("+x", "-x", "+y", "-y", "px", "nx", "py", "ny")


def fmt_double(v: float) -> str:
    """格式化为带小数点的十进制浮点串，避免 ROS 2 把 1 / 30 解析成 INTEGER。"""
    s = f"{float(v):.6f}".rstrip("0")
    if s.endswith("."):
        s += "0"
    return s


def normalize_argv(argv: list[str]) -> list[str]:
    """允许直接写 `--dir -x` / `--dir -y`，不被 argparse 误判为短选项。"""
    out: list[str] = []
    i = 0
    while i < len(argv):
        if argv[i] == "--dir" and i + 1 < len(argv) and argv[i + 1] in ("-x", "-y"):
            out.append(f"--dir={argv[i + 1]}")
            i += 2
        else:
            out.append(argv[i])
            i += 1
    return out


def build_ros_cmd(args: argparse.Namespace) -> list[str]:
    if args.dir is None and args.axis is None:
        raise ValueError("必须指定 --dir (+x|-x|+y|-y) 或 --axis (x|y)")
    if args.dir is not None and args.axis is not None:
        raise ValueError("--dir 与 --axis 不能同时指定")
    if args.stick is not None and args.speed is not None:
        raise ValueError("--stick 与 --speed 不能同时指定")

    params: list[str] = [
        "mode:=closed",
        f"law:={args.law}",
        f"port:={args.device}",
        f"odom_topic:={args.odom_topic}",
        f"distance:={fmt_double(args.distance)}",
        f"rate_hz:={fmt_double(args.rate)}",
        f"ramp_s:={fmt_double(args.ramp)}",
        f"hold_after_stop:={fmt_double(args.hold_after_stop)}",
        f"timeout_s:={fmt_double(args.timeout)}",
        f"arrive_tol:={fmt_double(args.arrive_tol)}",
        f"abort_lat_err:={fmt_double(args.abort_lat_err)}",
        f"min_stick:={fmt_double(args.min_stick)}",
        f"max_stick:={fmt_double(args.max_stick)}",
        f"allow_full:={'true' if args.allow_full else 'false'}",
        f"dry_run:={'true' if args.dry_run else 'false'}",
        f"relative_start:={'false' if args.absolute_start else 'true'}",
    ]

    if args.dir is not None:
        params.append(f"dir:={args.dir}")
    else:
        # YAML 1.1 会把未加引号的 y 解析为 bool(true)，显式加引号确保按字符串传递
        params.append(f'axis:="{args.axis}"')

    if args.stick is not None:
        params.append(f"stick:={fmt_double(args.stick)}")
    elif args.speed is not None:
        params.append(f"speed_mps:={fmt_double(args.speed)}")

    if args.frame_delta_deg is not None:
        params.append(f"frame_delta_deg:={fmt_double(args.frame_delta_deg)}")

    if args.log_csv:
        params.append(f"log_csv:={args.log_csv}")

    cmd = ["ros2", "run", "gps", "gps_pp_test", "--ros-args"]
    for p in params:
        cmd.extend(["-p", p])
    return cmd


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="四方向闭环跑测薄包装（对齐 chassis-jog.py 参数，底层调用 gps_pp_test）"
    )
    ap.add_argument("--dir", choices=VALID_DIRS, default=None,
                    help="世界系四方向：+x | -x | +y | -y | px | nx | py | ny")
    ap.add_argument("--axis", choices=["x", "y"], default=None,
                    help="对标 chassis-jog --axis（仅平动 x/y；负向可通过负 --distance/--stick/--speed 指定）")
    ap.add_argument("--distance", type=float, default=1.0,
                    help="闭环目标位移 (m)，默认 1.0（替代开环 --duration）")
    ap.add_argument("--stick", type=float, default=None,
                    help="按摇杆量指定速度（走 SerialChassis 唯一标定换算；>60 需 --allow-full）")
    ap.add_argument("--speed", type=float, default=None,
                    help="目标巡航线速度 (m/s)，默认沿用 gps_pp_test 的 0.28 m/s")
    ap.add_argument("--device", default="/dev/ttyUSB0", help="底盘串口设备")
    ap.add_argument("--odom-topic", default="/Odometry", help="里程计话题")
    ap.add_argument("--frame-delta-deg", type=float, default=None,
                    help="当次上电标定的帧间夹角 Δ (deg)；不传则读取环境变量 GPS_FRAME_DELTA_DEG")
    ap.add_argument("--law", choices=["ff_fb", "pp"], default="ff_fb",
                    help="闭环控制律：ff_fb（默认）| pp")
    ap.add_argument("--ramp", type=float, default=0.3, help="起步斜坡时长 (s)")
    ap.add_argument("--rate", type=float, default=30.0, help="控制频率 (Hz)")
    ap.add_argument("--hold-after-stop", type=float, default=0.3,
                    help="到位/中止后零速停车帧保持时长 (s)")
    ap.add_argument("--timeout", type=float, default=20.0, help="单次最大运行超时 (s)")
    ap.add_argument("--arrive-tol", type=float, default=0.15, help="到达终点容差 (m)")
    ap.add_argument("--abort-lat-err", type=float, default=0.35, help="横偏中止阈值 (m)")
    ap.add_argument("--min-stick", type=float, default=30.0,
                    help="C1 行进推力下限（默认 30，防掉入启动死区）")
    ap.add_argument("--max-stick", type=float, default=60.0,
                    help="推力上限（默认 60 软上限，超限需 --allow-full）")
    ap.add_argument("--allow-full", action="store_true",
                    help="允许摇杆量超过 60 安全软上限")
    ap.add_argument("--absolute-start", action="store_true",
                    help="禁用相对起点平移，固定从 odom (0,0) 起算")
    ap.add_argument("--log-csv", default="", help="输出 20 列 ctrl.csv 路径")
    ap.add_argument("--dry-run", action="store_true",
                    help="透传 dry_run:=true：打印路径与 30 字节预览帧，不碰串口")
    ap.add_argument("--print-cmd", action="store_true",
                    help="仅打印拼接后的 ros2 run 命令并退出（不执行）")
    raw_argv = list(sys.argv[1:] if argv is None else argv)
    args = ap.parse_args(normalize_argv(raw_argv))

    try:
        cmd = build_ros_cmd(args)
    except ValueError as exc:
        print(f"✗ 参数错误：{exc}", file=sys.stderr)
        return 2

    cmd_str = " ".join(shlex.quote(x) for x in cmd)
    if args.print_cmd:
        print(cmd_str)
        return 0

    print(f"▶ {cmd_str}", flush=True)
    try:
        proc = subprocess.Popen(cmd)
    except FileNotFoundError:
        print("✗ 找不到 ros2 命令（请先 source /opt/ros/humble/setup.bash 与 install/setup.bash）",
              file=sys.stderr)
        return 2

    def _forward_sig(signum: int, _frame: object) -> None:
        if proc.poll() is None:
            proc.send_signal(signum)

    signal.signal(signal.SIGINT, _forward_sig)
    signal.signal(signal.SIGTERM, _forward_sig)

    return proc.wait()


if __name__ == "__main__":
    sys.exit(main())
