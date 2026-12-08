#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用 Python 跑 Gps_node.cpp 里那条 tst_path_1，速度快慢随便调。

为什么需要它：`gps_pp_test`（Gps_node.cpp）把巡航速度写死在
`src/gps/src/Gps_node.cpp:31` → `pp.compute(current_state, tst_path_1, 0.15)`，
0.15 m/s 只能改源码。这个脚本把同一套东西（同一条折线、同样的纯追踪、
同样的 30 字节帧）搬到 Python，用 `--speed` 直接给线速度，用来做「快点跑一遍
路径」的定速验证；控制律仍是纯追踪，不改任何 C++。

与 C++ 的对应关系：
  * 路径       = Gps_node.cpp:12-20 的 tst_path_1 逐点照抄（--goal 可改最后一点）
  * 坐标系     = delta = 装配偏角 ψ + 当前 odom yaw θ
  * 摇杆换算   = 实测标定 stick ≈ v × 95.48（慢档），默认增益 110 稍微顶过死区

**ψ 每次起动都不一样**（FAST_LIO 的世界系 yaw 以第一帧 IMU 为基准，随机），
所以别写死 `--frame-delta-deg`，用 `--calibrate` 让脚本自己量：
起跑前发一小段 +x 摇杆，用 /odom_map 的位移方向反算 ψ，然后立刻刹停。

用法：
    python3 scripts/path-follow.py --calibrate --speed 0.26        # 推荐
    python3 scripts/path-follow.py --calibrate --speed 0.5 --max-stick 60
    python3 scripts/path-follow.py --dry-run                       # 不写串口
    python3 scripts/path-follow.py --speed 0.3 --log /tmp/path.csv

安全：默认只在 |stick| ≤ --max-stick(60) 内工作；Ctrl-C / 异常 / 到达 / 超时 /
LIO 位姿跳变 / 长时间不收敛 都会补发停车帧。跑之前确认车前有约 2 m + 0.5 m 余量。

退出码：0 到达；1 未到达；2 环境/参数问题；6 LIO 位姿跳变；7 长时间不收敛。
"""

from __future__ import annotations

import argparse
import csv
import importlib.util
import math
import os
import statistics
import sys
import termios
import time

HERE = os.path.dirname(os.path.abspath(__file__))

# Gps_node.cpp:12-20 的 tst_path_1，逐点照抄
PATH = [(0.0, 0.0), (0.0, 0.2), (0.0, 0.4), (0.0, 0.6), (0.0, 0.7),
        (1.0, 0.8), (1.5, 0.8)]

DEFAULT_PSI_DEG = 172.0        # 多次实测的中位值（+162~+178），仅作兜底


def _load(name: str, fn: str):
    spec = importlib.util.spec_from_file_location(name, os.path.join(HERE, fn))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def polyline(path):
    """→ [(x0,y0,x1,y1,len,heading)], 总长"""
    segs, total = [], 0.0
    for (x0, y0), (x1, y1) in zip(path, path[1:]):
        L = math.hypot(x1 - x0, y1 - y0)
        if L < 1e-9:
            continue
        segs.append((x0, y0, x1, y1, L, math.atan2(y1 - y0, x1 - x0)))
        total += L
    return segs, total


def project(segs, x, y):
    """→ (s_proj, lateral_err)：把当前位置投到折线上"""
    best = (0.0, float("inf"), 0.0, 0.0)
    s0 = 0.0
    for x0, y0, x1, y1, L, _ in segs:
        ux, uy = (x1 - x0) / L, (y1 - y0) / L
        t = max(0.0, min(L, (x - x0) * ux + (y - y0) * uy))
        px, py = x0 + ux * t, y0 + uy * t
        d = math.hypot(x - px, y - py)
        if d < best[1]:
            best = (s0 + t, d, px, py)
        s0 += L
    return best[0], best[1]


def point_at(segs, s):
    if s <= 0:
        return segs[0][0], segs[0][1]
    acc = 0.0
    for x0, y0, x1, y1, L, _ in segs:
        if acc + L >= s:
            t = (s - acc) / L
            return x0 + (x1 - x0) * t, y0 + (y1 - y0) * t
        acc += L
    return segs[-1][2], segs[-1][3]


def world_to_chassis(vx, vy, delta):
    c, s = math.cos(delta), math.sin(delta)
    return vx * c + vy * s, -vx * s + vy * c


def main() -> int:
    ap = argparse.ArgumentParser(description="定速跑 tst_path_1 折线（纯追踪）")
    ap.add_argument("--device", default="/dev/ttyUSB0")
    ap.add_argument("--odom-topic", default="/odom_map")
    ap.add_argument("--speed", type=float, default=0.26, help="线速度 m/s（默认 0.26）")
    ap.add_argument("--stick-gain", type=float, default=130.0,
                    help="m/s → stick 增益（实测慢档 95.48，默认 130 顶过死区 10.9）")
    ap.add_argument("--max-stick", type=float, default=60.0, help="单轴摇杆上限（默认 60）")
    ap.add_argument("--lookahead", type=float, default=0.40, help="前瞻距离 m（默认 0.40）")
    ap.add_argument("--arrive-tol", type=float, default=0.15, help="到达容差 m")
    ap.add_argument("--frame-delta-deg", type=float, default=None,
                    help="装配偏角 ψ（度）。不给就按 --calibrate 实测，两者都没有时用 %.0f"
                         " 并告警" % DEFAULT_PSI_DEG)
    ap.add_argument("--calibrate", action="store_true",
                    help="起跑前自动实测 ψ（发一小段 +x 摇杆量位移方向），推荐每次都开")
    ap.add_argument("--cal-stick", type=float, default=30.0, help="标定时用的摇杆量（默认 30）")
    ap.add_argument("--cal-dist", type=float, default=0.14, help="标定走多远就够（m，默认 0.14）")
    ap.add_argument("--cal-timeout", type=float, default=3.0, help="单次标定超时 s")
    ap.add_argument("--cal-samples", type=int, default=2, help="标定采样次数（取中位，默认 2）")
    ap.add_argument("--jump-guard", type=float, default=0.35,
                    help="相邻两帧 odom 位移超过这个值就判 FAST_LIO 跳变（m，默认 0.35）")
    ap.add_argument("--jump-limit", type=int, default=3, help="容许跳变次数，超了停车退出")
    ap.add_argument("--stuck-timeout", type=float, default=8.0,
                    help="距终点这么久没创新低就判不收敛停车（s，默认 8）")
    ap.add_argument("--timeout", type=float, default=90.0, help="总超时 s")
    ap.add_argument("--rate", type=float, default=20.0, help="发帧频率 Hz")
    ap.add_argument("--log", default=None, help="csv 落盘路径")
    ap.add_argument("--no-yaw", action="store_true",
                    help="delta 只用常量 ψ，不叠加 odom yaw（默认即如此；保留给旧命令）")
    ap.add_argument("--with-yaw", action="store_true",
                    help="delta = ψ + odom yaw（只在确认 LIO yaw 可信时用）")
    ap.add_argument("--absolute", action="store_true",
                    help="用绝对坐标跑（默认把路径平移到车当前位姿）")
    ap.add_argument("--dry-run", action="store_true", help="不写串口，只算指令")
    args = ap.parse_args()

    jog = _load("chassis_jog", "chassis-jog.py")

    # 路径起点默认平移到车当前位姿：FAST_LIO 的 odom 原点在"启动那一刻"，
    # 车被挪过之后原点就不在车底下了，每次都重启 FAST_LIO 太麻烦。
    path = list(PATH)
    segs, total_len = polyline(path)
    gx, gy = path[-1]

    if args.dry_run:
        psi = math.radians(args.frame_delta_deg if args.frame_delta_deg is not None
                           else DEFAULT_PSI_DEG)
        s = 0.0
        for _ in range(6):
            s = min(total_len, s + args.lookahead)
            tx, ty = point_at(segs, s)
            dx, dy = tx, ty
            L = math.hypot(dx, dy) or 1.0
            cx, cy = world_to_chassis(args.speed * dx / L, args.speed * dy / L, psi)
            fr = jog.build_frame(cx * args.stick_gain, cy * args.stick_gain, 0.0)
            print(f"s={s:4.2f} target=({tx:+.2f},{ty:+.2f}) chassis=({cx:+.3f},{cy:+.3f}) "
                  f"{fr.hex(' ').upper()}")
        print(f"(dry-run) 路径总长 {total_len:.2f} m，{args.speed} m/s 约需 "
              f"{total_len / args.speed:.1f} s")
        return 0

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from nav_msgs.msg import Odometry
    except Exception as exc:                      # noqa: BLE001
        print(f"✗ 起不来 rclpy：{exc}（先 source /opt/ros/humble/setup.bash）", file=sys.stderr)
        return 2

    rclpy.init()
    node = Node("path_follow")
    holder = {"x": None, "y": None, "yaw": 0.0}
    qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST)

    def cb(msg) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        holder["x"], holder["y"] = p.x, p.y
        holder["yaw"] = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                   1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    node.create_subscription(Odometry, args.odom_topic, cb, qos)

    def spin() -> None:
        rclpy.spin_once(node, timeout_sec=0.0)

    print(f"等 {args.odom_topic} 的第一帧…", flush=True)
    t_end = time.monotonic() + 8.0
    while holder["x"] is None and time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if holder["x"] is None:
        print(f"✗ {args.odom_topic} 8 s 内没数据（FAST_LIO / relay 没起？）", file=sys.stderr)
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:                          # noqa: BLE001
            pass
        return 2

    if not args.absolute:
        ox, oy = holder["x"], holder["y"]
        path = [(px + ox, py + oy) for px, py in PATH]
        segs, total_len = polyline(path)
        gx, gy = path[-1]
        print(f"路径平移到车当前位姿 ({ox:+.2f}, {oy:+.2f}) → 终点 ({gx:+.2f}, {gy:+.2f})",
              flush=True)

    fd = jog.open_port(args.device, termios.B115200)
    stop = jog.build_frame(0.0, 0.0, 0.0)
    dt = 1.0 / args.rate
    rows = []
    t0 = time.monotonic()
    reason = "?"
    min_dist = float("inf")
    travelled = 0.0
    last = (holder["x"], holder["y"])
    arrive = False
    rc = 1

    def send(frame: bytes) -> None:
        os.write(fd, frame)
        spin()

    def brake(sec: float = 0.5) -> None:
        t_b = time.monotonic() + sec
        while time.monotonic() < t_b:
            try:
                os.write(fd, stop)
            except OSError:
                return
            spin()
            time.sleep(dt)

    delta_deg = args.frame_delta_deg
    psi = math.radians(delta_deg if delta_deg is not None else DEFAULT_PSI_DEG)

    try:
        if args.calibrate:
            print(f"▶ 标定 ψ：发 +x 摇杆 {args.cal_stick:.0f}，走约 {args.cal_dist:.2f} m，"
                  f"采样 {args.cal_samples} 次", flush=True)
            samples = []
            for k in range(max(1, args.cal_samples)):
                x0, y0 = holder["x"], holder["y"]
                t_c = time.monotonic()
                while time.monotonic() - t_c < args.cal_timeout:
                    if math.hypot(holder["x"] - x0, holder["y"] - y0) >= args.cal_dist:
                        break
                    os.write(fd, jog.build_frame(args.cal_stick, 0.0, 0.0))
                    spin()
                    time.sleep(dt)
                brake(0.4)
                dx, dy = holder["x"] - x0, holder["y"] - y0
                d = math.hypot(dx, dy)
                if d < 0.05:
                    print(f"  样本{k + 1}: 只走了 {d * 100:.1f} cm，丢弃（卡住或死区）", flush=True)
                    continue
                ang = math.degrees(math.atan2(dy, dx))
                samples.append(ang)
                print(f"  样本{k + 1}: 位移 {d * 100:.1f} cm → ψ={ang:+.1f}°", flush=True)
            if not samples:
                print("✗ 标定失败：车没动。检查串口/接线/遥控器对频后重跑", file=sys.stderr)
                return 2
            delta_deg = statistics.median(samples)
            spread = max(samples) - min(samples) if len(samples) > 1 else 0.0
            psi = math.radians(delta_deg)
            print(f"  ⇒ ψ = {delta_deg:+.1f}°（样本极差 {spread:.1f}°）", flush=True)
        elif delta_deg is None:
            print(f"⚠ 没给 --frame-delta-deg 也没开 --calibrate，先用兜底 ψ={DEFAULT_PSI_DEG:+.0f}°；"
                  f"每次重启 FAST_LIO 都应重新标定", file=sys.stderr)

        print(f"▶ 目标 {args.speed} m/s，路径 {total_len:.2f} m，ψ={math.degrees(psi):+.1f}°，"
              f"叠加yaw={'是' if args.with_yaw else '否'}", flush=True)
        send(stop)
        jumps = 0
        best_dist = float("inf")
        best_t = time.monotonic()
        while True:
            now = time.monotonic()
            if now - t0 > args.timeout:
                reason = "超时"
                break
            x, y = holder["x"], holder["y"]
            step = math.hypot(x - last[0], y - last[1])
            if step > args.jump_guard:
                jumps += 1
                print(f"  ⚠ LIO 位姿跳变 {step:.2f} m（第 {jumps} 次）→ "
                      f"({x:+.2f},{y:+.2f})", flush=True)
                last = (x, y)
                if jumps > args.jump_limit:
                    send(stop)
                    reason = "LIO 位姿跳变"
                    rc = 6
                    break
            else:
                travelled += step
            last = (x, y)

            dist_goal = math.hypot(gx - x, gy - y)
            min_dist = min(min_dist, dist_goal)
            s_proj, lat = project(segs, x, y)
            left = total_len - s_proj

            if dist_goal < args.arrive_tol:
                arrive = True
                reason = "到达"
                send(stop)
                rc = 0
                break

            if dist_goal < best_dist - 0.02:
                best_dist = dist_goal
                best_t = now
            elif now - best_t > args.stuck_timeout:
                send(stop)
                reason = f"不收敛（{args.stuck_timeout:.0f}s 内没靠近终点，最近 {best_dist:.2f} m）"
                rc = 7
                break

            # 末端把前瞻收紧，减少绕圈
            look = args.lookahead if left > 0.5 else max(0.18, args.lookahead * 0.5)
            tx, ty = point_at(segs, min(total_len, s_proj + look))
            dx, dy = tx - x, ty - y
            L = math.hypot(dx, dy)
            if L < 1e-3:
                send(stop)
                time.sleep(dt)
                continue
            v = args.speed if left > 0.35 else max(0.12, args.speed * 0.6)
            delta = psi if not args.with_yaw else psi + holder["yaw"]
            cx, cy = world_to_chassis(v * dx / L, v * dy / L, delta)
            sx, sy = cx * args.stick_gain, cy * args.stick_gain
            peak = max(abs(sx), abs(sy))
            if peak > args.max_stick:
                sx, sy = sx * args.max_stick / peak, sy * args.max_stick / peak
            send(jog.build_frame(sx, sy, 0.0))
            rows.append((round(now - t0, 3), round(x, 3), round(y, 3),
                         round(math.degrees(holder["yaw"]), 1),
                         round(s_proj, 3), round(lat, 3), round(sx, 2), round(sy, 2),
                         round(dist_goal, 3), jumps))
            if len(rows) % max(1, int(args.rate)) == 0:
                print(f"  t={now - t0:5.1f}s  pos=({x:+.2f},{y:+.2f}) s={s_proj:4.2f}/{total_len:.2f}"
                      f" 横偏={lat:+.2f} 摇杆=({sx:+.1f},{sy:+.1f}) 距终点={dist_goal:.2f}",
                      flush=True)
            time.sleep(dt)
    except KeyboardInterrupt:
        reason = "Ctrl-C"
        rc = 130
    finally:
        for _ in range(25):
            try:
                os.write(fd, stop)
            except OSError:
                break
            time.sleep(0.02)
        os.close(fd)
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:                          # noqa: BLE001  已被外部 shutdown
            pass

    dur = time.monotonic() - t0
    print(f"\n=== {reason}：{dur:.1f}s，走过 {travelled:.2f} m，"
          f"最近距终点 {min_dist:.3f} m（容差 {args.arrive_tol}）===")
    if holder["x"] is not None:
        print(f"终点 ({gx:.2f}, {gy:.2f})，末位姿 ({holder['x']:+.2f}, {holder['y']:+.2f})，"
              f"机头 {math.degrees(holder['yaw']):+.1f}°")
    if args.log:
        with open(args.log, "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["t_s", "x", "y", "yaw_deg", "s_proj", "lateral", "sx", "sy",
                        "dist_goal", "jumps"])
            w.writerows(rows)
        print(f"轨迹 → {args.log}")
    return rc


if __name__ == "__main__":
    sys.exit(main())
