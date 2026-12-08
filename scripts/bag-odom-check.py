#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 rosbag2 目录里抠出 odom 轨迹，算「离终点最近多远」。

为什么需要它：`gps_pp_test` 真机模式（--live）里 odom 是真实 FAST_LIO 给的，
summary.json 的 dist_to_target/arrived 只在仿真里有效（odom_sent=0 时它恒等于
起点到终点的距离），所以"车到底有没有开到"必须事后从录下来的 bag 里算。

用法：
    scripts/bag-odom-check.py test-reports/20261205-211013/bag
    scripts/bag-odom-check.py BAG --goal 1.5,0.8 --tol 0.15 --json
    scripts/bag-odom-check.py BAG --topic /odom_corrected

退出码：0 = 最小距离 ≤ 容差（算到达）；1 = 没到；2 = bag/轨迹读不出来。
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import shutil
import sqlite3
import struct
import subprocess
import sys
import tempfile

CANDIDATES = ("/odom_map", "/odom_corrected", "/Odometry", "/state_estimation")


class Cdr:
    """够用的 CDR 读：只认 Odometry 头部的那点字段。

    对齐基准是封装头（4 字节）之后的第 0 字节，所以 base=4。
    """

    def __init__(self, buf: bytes) -> None:
        self.b = buf
        self.o = 4
        self.base = 4

    def _align(self, n: int) -> None:
        self.o += (-(self.o - self.base)) % n

    def i32(self) -> int:
        self._align(4)
        v = struct.unpack_from("<i", self.b, self.o)[0]
        self.o += 4
        return v

    def u32(self) -> int:
        self._align(4)
        v = struct.unpack_from("<I", self.b, self.o)[0]
        self.o += 4
        return v

    def f64(self) -> float:
        self._align(8)
        v = struct.unpack_from("<d", self.b, self.o)[0]
        self.o += 8
        return v

    def string(self) -> str:
        n = self.u32()
        v = self.b[self.o:self.o + n - 1].decode("utf-8", "replace")
        self.o += n
        return v

    def odom_full(self):
        """→ (x, y, z, qx, qy, qz, qw)：完整位姿，给车体分析用"""
        self.i32()          # stamp.sec
        self.u32()          # stamp.nanosec
        self.string()       # header.frame_id
        self.string()       # child_frame_id
        x, y, z = self.f64(), self.f64(), self.f64()
        qx, qy, qz, qw = self.f64(), self.f64(), self.f64(), self.f64()
        return x, y, z, qx, qy, qz, qw

    def odom(self):
        """→ (x, y, yaw_rad)"""
        self.i32()          # stamp.sec
        self.u32()          # stamp.nanosec
        self.string()       # header.frame_id
        self.string()       # child_frame_id
        x, y = self.f64(), self.f64()
        self.f64()          # z
        self.f64()          # qx
        self.f64()          # qy
        qz, qw = self.f64(), self.f64()
        return x, y, 2.0 * math.atan2(qz, qw)


def find_db(bag_dir: str) -> tuple[str, str | None]:
    """→ (可读的 .db3 路径, 临时目录或 None)"""
    plain = sorted(glob.glob(os.path.join(bag_dir, "*.db3")))
    if plain:
        return plain[0], None
    zst = sorted(glob.glob(os.path.join(bag_dir, "*.db3.zstd")))
    if not zst:
        raise SystemExit(f"{bag_dir} 里既没有 .db3 也没有 .db3.zstd")
    if not shutil.which("zstd"):
        raise SystemExit("只有 zstd 压缩的 bag，但没装 zstd 命令行")
    tmp = tempfile.mkdtemp(prefix="bagodom-")
    out = os.path.join(tmp, "bag_0.db3")
    # 截断的 zstd 解压会返回非 0，但已解出的前缀仍然可读——所以不判返回值。
    with open(out, "wb") as fh:
        subprocess.run(["zstd", "-d", "-c", zst[0]], stdout=fh, stderr=subprocess.DEVNULL)
    return out, tmp


def pick_topic(conn: sqlite3.Connection, want: str | None) -> str:
    have = [r[0] for r in conn.execute("select name from topics")]
    if want:
        if want not in have:
            raise SystemExit(f"bag 里没有 {want}，只有：{', '.join(have)}")
        return want
    for t in CANDIDATES:
        if t in have:
            return t
    raise SystemExit(f"bag 里找不到 odom 话题，只有：{', '.join(have)}")


def main() -> int:
    ap = argparse.ArgumentParser(description="从 bag 算 odom 轨迹离终点最近多远")
    ap.add_argument("bag", help="rosbag2 目录")
    ap.add_argument("--goal", default="1.5,0.8",
                    help="终点 x,y（默认 1.5,0.8 = Gps_node.cpp 里 tst_path_1 的最后一个点）")
    ap.add_argument("--tol", type=float, default=0.15, help="到达容差 m（默认 0.15）")
    ap.add_argument("--topic", default=None, help="指定 odom 话题")
    ap.add_argument("--json", action="store_true", help="只输出 JSON")
    args = ap.parse_args()

    gx, gy = (float(v) for v in args.goal.split(","))
    db, tmp = find_db(args.bag)
    try:
        conn = sqlite3.connect(db)
        topic = pick_topic(conn, args.topic)
        tid = conn.execute("select id from topics where name=?", (topic,)).fetchone()[0]
        rows = conn.execute(
            "select timestamp, data from messages where topic_id=? order by timestamp", (tid,)
        ).fetchall()
    finally:
        if tmp:
            shutil.rmtree(tmp, ignore_errors=True)

    if not rows:
        print(f"{args.bag}: {topic} 一条消息都没有", file=sys.stderr)
        return 2

    t0 = rows[0][0]
    pts = []
    for ts, data in rows:
        try:
            x, y, yaw = Cdr(bytes(data)).odom()
        except Exception:                       # noqa: BLE001  坏帧跳过就行
            continue
        pts.append(((ts - t0) / 1e9, x, y, math.degrees(yaw)))

    if len(pts) < 2:
        print(f"{args.bag}: {topic} 有效帧只有 {len(pts)} 个", file=sys.stderr)
        return 2

    dists = [math.hypot(gx - x, gy - y) for _, x, y, _ in pts]
    i_min = min(range(len(dists)), key=dists.__getitem__)
    t_min, x_min, y_min, _ = pts[i_min]
    t_end, x_end, y_end, yaw_end = pts[-1]
    travelled = sum(
        math.hypot(pts[i][1] - pts[i - 1][1], pts[i][2] - pts[i - 1][2])
        for i in range(1, len(pts))
    )
    arrived = dists[i_min] <= args.tol

    res = {
        "topic": topic,
        "frames": len(pts),
        "duration_s": round(pts[-1][0], 2),
        "start": [round(pts[0][1], 3), round(pts[0][2], 3)],
        "end": [round(x_end, 3), round(y_end, 3)],
        "goal": [gx, gy],
        "closest_m": round(dists[i_min], 3),
        "closest_at_s": round(t_min, 2),
        "closest_point": [round(x_min, 3), round(y_min, 3)],
        "path_len_m": round(travelled, 3),
        "yaw_end_deg": round(yaw_end, 1),
        "tol_m": args.tol,
        "arrived": arrived,
    }
    if args.json:
        print(json.dumps(res, ensure_ascii=False))
    else:
        tag = "✓ 到达" if arrived else "✗ 没到"
        print(f"{tag}  {topic}: 最近 {res['closest_m']} m（容差 {args.tol}）"
              f" @ t={res['closest_at_s']}s ({res['closest_point'][0]}, {res['closest_point'][1]})")
        print(f"   起点 ({res['start'][0]}, {res['start'][1]}) → 终点 "
              f"({res['end'][0]}, {res['end'][1]})，走了 {res['path_len_m']} m，"
              f"{res['duration_s']}s，末态机头 {res['yaw_end_deg']}°")
    return 0 if arrived else 1


if __name__ == "__main__":
    sys.exit(main())
