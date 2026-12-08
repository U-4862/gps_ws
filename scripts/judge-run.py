#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""车体判断：从一次运行的 odom 轨迹里算出车到底走得怎么样。

为什么需要它：`summary.json` 只告诉你「有没有到」，看不出「走得稳不稳」。
真正能判断车体的是轨迹本身 —— 速度是不是平稳、有没有卡顿、姿态和运动方向
差了多大（滑移角）、转弯有没有滞后、是不是在原地抖。

输入两种：
  * rosbag2 目录（含 .db3 或 .db3.zstd）→ 解 /odom_map（或 /Odometry）
  * path-follow.py 的 --log csv       → 直接读 x/y/yaw 列

用法：
    scripts/judge-run.py test-reports/20261205-211013/bag
    scripts/judge-run.py test-reports/20261205-211013/bag --goal 1.5,0.8 --json
    scripts/judge-run.py /tmp/path.csv          # path-follow.py 的轨迹

判断口径（阈值按底盘 0.15~0.3 m/s 慢档经验给的）：
  * 平均速度   应≈指令速度；低于 60% 说明打滑/阻力/死区没顶过去
  * 停顿率     速度 < 0.02 m/s 的时长占比；> 15% 说明中途卡
  * 速度抖动   速度标准差 / 平均速度；> 0.35 说明一顿一顿
  * 滑移角     |速度方向 − 机头朝向| 的中位数；> 15° 说明机器人横着蹭
  * 横偏       到理想折线的最大偏离；> 0.25 m 说明跟线差
  * 航向抖动   yaw 二阶差分的 RMS；> 3°/帧 说明转向在抖

退出码：0 读到了并给结论；2 输入读不出来。
"""

from __future__ import annotations

import argparse
import csv
import importlib.util
import json
import math
import os
import sqlite3
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))

PATH = [(0.0, 0.0), (0.0, 0.2), (0.0, 0.4), (0.0, 0.6), (0.0, 0.7),
        (1.0, 0.8), (1.5, 0.8)]


def _load(name: str, fn: str):
    spec = importlib.util.spec_from_file_location(name, os.path.join(HERE, fn))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def quat_to_yaw(qx, qy, qz, qw):
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def read_bag(bag_dir, want):
    bc = _load("bag_odom_check", "bag-odom-check.py")
    db, tmp = bc.find_db(bag_dir)
    conn = sqlite3.connect(db)
    topic = bc.pick_topic(conn, want)
    tid = conn.execute("select id from topics where name=?", (topic,)).fetchone()[0]
    rows = conn.execute(
        "select timestamp, data from messages where topic_id=? order by timestamp",
        (tid,)).fetchall()
    conn.close()
    if tmp:
        import shutil
        shutil.rmtree(tmp, ignore_errors=True)
    out = []
    for ts, data in rows:
        x, y, _z, qx, qy, qz, qw = bc.Cdr(data).odom_full()
        out.append((ts * 1e-9, x, y, quat_to_yaw(qx, qy, qz, qw)))
    return topic, out


def read_csv(path):
    out = []
    with open(path, newline="", encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            try:
                out.append((float(r["t_s"]), float(r["x"]), float(r["y"]),
                            math.radians(float(r.get("yaw_deg") or 0.0))))
            except (KeyError, ValueError):
                continue
    return os.path.basename(path), out


def polyline(path):
    segs, total = [], 0.0
    for (x0, y0), (x1, y1) in zip(path, path[1:]):
        L = math.hypot(x1 - x0, y1 - y0)
        if L < 1e-9:
            continue
        segs.append((x0, y0, x1, y1, L))
        total += L
    return segs, total


def tangent_at(segs, x, y):
    """→ 离 (x,y) 最近那段折线的方向角"""
    best_d, best_a = float("inf"), 0.0
    for x0, y0, x1, y1, L in segs:
        ux, uy = (x1 - x0) / L, (y1 - y0) / L
        t = max(0.0, min(L, (x - x0) * ux + (y - y0) * uy))
        d = math.hypot(x - (x0 + ux * t), y - (y0 + uy * t))
        if d < best_d:
            best_d, best_a = d, math.atan2(uy, ux)
    return best_a


def lateral(segs, x, y):
    best = float("inf")
    for x0, y0, x1, y1, L in segs:
        ux, uy = (x1 - x0) / L, (y1 - y0) / L
        t = max(0.0, min(L, (x - x0) * ux + (y - y0) * uy))
        best = min(best, math.hypot(x - (x0 + ux * t), y - (y0 + uy * t)))
    return best


def analyse(samples, path, goal, speed_cmd):
    if len(samples) < 5:
        return None
    t0 = samples[0][0]
    ts = [s[0] - t0 for s in samples]
    xs = [s[1] for s in samples]
    ys = [s[2] for s in samples]
    yaws = [s[3] for s in samples]

    # 参考折线（平移到起点），滑移/横偏都要用
    segs_pre = []
    if path:
        _ox, _oy = xs[0], ys[0]
        segs_pre, _ = polyline([(px + _ox, py + _oy) for px, py in path])

    # 逐点速度（对相邻点，用 0.25 s 的窗口平滑）
    v, slip, pdev = [], [], []
    for i in range(1, len(samples)):
        dt = ts[i] - ts[i - 1]
        if dt <= 1e-6:
            v.append(v[-1] if v else 0.0)
            continue
        dx, dy = xs[i] - xs[i - 1], ys[i] - ys[i - 1]
        d = math.hypot(dx, dy)
        v.append(d / dt)
        if d > 0.004:                       # 位移太小的点，方向没意义
            move = math.atan2(dy, dx)
            slip.append(abs(wrap(move - yaws[i])))
            if segs_pre:
                pdev.append(abs(wrap(move - tangent_at(segs_pre, xs[i], ys[i]))))

    def smooth(a, w=3):
        out = []
        for i in range(len(a)):
            seg = a[max(0, i - w):i + w + 1]
            out.append(sum(seg) / len(seg))
        return out

    vs = smooth(v)
    dur = ts[-1] - ts[0]
    dist = sum(math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]) for i in range(1, len(xs)))
    v_mean = dist / dur if dur > 0 else 0.0
    v_med = statistics.median(vs) if vs else 0.0
    v_std = statistics.pstdev(vs) if len(vs) > 1 else 0.0
    still = sum(1 for x in vs if x < 0.02) / max(1, len(vs))

    # 航向二阶差分（抖动）
    yaw2 = []
    for i in range(1, len(yaws) - 1):
        yaw2.append(abs(wrap(wrap(yaws[i + 1] - yaws[i]) - wrap(yaws[i] - yaws[i - 1]))))
    yaw_jit = math.sqrt(sum(a * a for a in yaw2) / len(yaw2)) if yaw2 else 0.0

    segs = segs_pre
    lat_max = max((lateral(segs, x, y) for x, y in zip(xs, ys)), default=0.0) if segs else 0.0
    lat_mean = (sum(lateral(segs, x, y) for x, y in zip(xs, ys)) / len(xs)) if segs else 0.0

    # 最大跳变（LIO 异常）
    jump = max((math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1])
                for i in range(1, len(xs))), default=0.0)

    d_goal = math.hypot(goal[0] - xs[-1], goal[1] - ys[-1]) if goal else None
    min_goal = None
    if goal:
        min_goal = min(math.hypot(goal[0] - x, goal[1] - y) for x, y in zip(xs, ys))

    verdicts = []

    def flag(ok, msg):
        verdicts.append(("✓" if ok else "✗", msg))

    if speed_cmd:
        ratio = v_mean / speed_cmd
        flag(ratio >= 0.6, f"平均速度 {v_mean:.3f} m/s = 指令的 {ratio * 100:.0f}%"
                           + ("" if ratio >= 0.6 else "（打滑/阻力/死区没顶过去）"))
    flag(still <= 0.15, f"停顿率 {still * 100:.0f}%" + ("" if still <= 0.15 else "（中途卡过）"))
    cv = v_std / v_mean if v_mean > 1e-6 else 99
    flag(cv <= 0.35, f"速度抖动 CV={cv:.2f}" + ("" if cv <= 0.35 else "（一顿一顿）"))
    sl = statistics.median(slip) if slip else 0.0
    pd = statistics.median(pdev) if pdev else 0.0
    if pdev:
        flag(math.degrees(pd) <= 25.0,
             f"跟线方向偏差中位 {math.degrees(pd):.1f}°"
             + ("" if math.degrees(pd) <= 25.0 else "（走的方向和路径切线不一致）"))
    if segs:
        flag(lat_max <= 0.25, f"最大横偏 {lat_max:.2f} m（均值 {lat_mean:.2f}）"
                              + ("" if lat_max <= 0.25 else "（跟线差）"))
    flag(math.degrees(yaw_jit) <= 3.0, f"航向抖动 {math.degrees(yaw_jit):.2f}°/帧"
                                     + ("" if math.degrees(yaw_jit) <= 3.0 else "（转向在抖）"))
    flag(jump <= 0.35, f"最大单帧位移 {jump:.2f} m" + ("" if jump <= 0.35 else "（LIO 跳变）"))

    return {
        "samples": len(samples),
        "duration_s": round(dur, 2),
        "distance_m": round(dist, 3),
        "v_mean": round(v_mean, 4),
        "v_median": round(v_med, 4),
        "v_std": round(v_std, 4),
        "v_max": round(max(vs), 4) if vs else 0.0,
        "still_ratio": round(still, 3),
        "slip_vs_heading_deg": round(math.degrees(sl), 1),
        "path_dev_deg": round(math.degrees(pd), 1),
        "lateral_max": round(lat_max, 3),
        "lateral_mean": round(lat_mean, 3),
        "yaw_jitter_deg": round(math.degrees(yaw_jit), 2),
        "max_step_m": round(jump, 3),
        "yaw_start_deg": round(math.degrees(yaws[0]), 1),
        "yaw_end_deg": round(math.degrees(yaws[-1]), 1),
        "dist_to_goal_end": round(d_goal, 3) if d_goal is not None else None,
        "dist_to_goal_min": round(min_goal, 3) if min_goal is not None else None,
        "verdicts": verdicts,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="车体判断：odom 轨迹质量分析")
    ap.add_argument("src", help="rosbag2 目录，或 path-follow.py 的 --log csv")
    ap.add_argument("--topic", default=None, help="bag 里的 odom 话题（默认自动挑）")
    ap.add_argument("--goal", default="1.5,0.8", help="终点 x,y（默认 1.5,0.8）")
    ap.add_argument("--no-path", action="store_true", help="不算横偏（没有参考折线时）")
    ap.add_argument("--speed", type=float, default=None, help="本次的指令速度 m/s")
    ap.add_argument("--json", action="store_true", help="只输出 json")
    args = ap.parse_args()

    goal = None
    if args.goal:
        try:
            gx, gy = [float(x) for x in args.goal.split(",")]
            goal = (gx, gy)
        except ValueError:
            print(f"✗ --goal 格式不对：{args.goal}", file=sys.stderr)
            return 2

    if os.path.isdir(args.src):
        try:
            topic, samples = read_bag(args.src, args.topic)
        except SystemExit as exc:
            print(f"✗ {exc}", file=sys.stderr)
            return 2
    elif os.path.isfile(args.src):
        topic, samples = read_csv(args.src)
    else:
        print(f"✗ 找不到 {args.src}", file=sys.stderr)
        return 2

    path = None if args.no_path else PATH
    res = analyse(samples, path, goal, args.speed)
    if res is None:
        print(f"✗ {topic} 里样本太少（{len(samples)} 个），没法判断", file=sys.stderr)
        return 2
    res["source"] = args.src
    res["topic"] = topic

    if args.json:
        print(json.dumps(res, ensure_ascii=False, indent=2))
        return 0

    print(f"=== 车体判断：{topic} · {args.src} ===")
    print(f"样本 {res['samples']} 个 / {res['duration_s']} s / 走过 {res['distance_m']} m")
    print()
    print(f"  平均速度      {res['v_mean']:.3f} m/s   （中位 {res['v_median']:.3f}，"
          f"峰值 {res['v_max']:.3f}，σ {res['v_std']:.3f}）")
    print(f"  停顿率        {res['still_ratio'] * 100:.0f}%")
    print(f"  跟线方向偏差  {res['path_dev_deg']:+.1f}°   （速度方向 vs 路径切线）")
    print(f"  机头偏差      {res['slip_vs_heading_deg']:+.1f}°   （速度方向 vs 机头；"
          f"全向平台横移时天然很大，只作参考）")
    if path:
        print(f"  横偏          最大 {res['lateral_max']:.2f} m / 均值 {res['lateral_mean']:.2f} m")
    print(f"  航向抖动      {res['yaw_jitter_deg']:.2f}°/帧")
    print(f"  最大单帧位移  {res['max_step_m']:.2f} m")
    print(f"  机头          {res['yaw_start_deg']:+.1f}° → {res['yaw_end_deg']:+.1f}°")
    if goal:
        print(f"  离终点        末 {res['dist_to_goal_end']:.2f} m / 最近 {res['dist_to_goal_min']:.3f} m")
    print()
    for mark, msg in res["verdicts"]:
        print(f"  {mark} {msg}")
    bad = sum(1 for m, _ in res["verdicts"] if m == "✗")
    print()
    if bad == 0:
        print("判断：车体表现正常 —— 速度跟得上、没卡顿、没滑移、跟线好。")
    elif bad <= 2:
        print(f"判断：有 {bad} 项不理想，属于能跑但需要调（先看上面打 ✗ 的项）。")
    else:
        print(f"判断：有 {bad} 项不理想 —— 这次数据不能用来评价车体，"
              f"先排除死区/打滑/LIO 跳变。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
