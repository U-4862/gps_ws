#!/usr/bin/env python3
"""
gpsnode_sim.py —— Gps_node 的硬件在环替身（无硬件跑真二进制）

做的事：
  1. 开一对 pty，把 slave 路径通过 GPS_FAKE_SERIAL 交给 LD_PRELOAD 垫片，
     于是写死 "/dev/ttyUSB0" 的二进制会真的打开这根 pty；
  2. 以 50 Hz 往 /Odometry 发 Odometry，模拟车辆运动（与 Gps_node.cpp 订阅一致）；
  3. 从 pty master 收 30 字节帧，逐字节校验指令；
  4. 把指令按**源码里的换算常数**还原成速度，积分出"车实际会走到的位置"。

为什么不是纯回放：Gps_node 是闭环的（PurePursuit 每 50 ms 读 odom 重算）。
odom 必须由它自己的输出来驱动，否则测的是另一条路。

换算常数**从 SerialChassis.hpp 现读**，不在本文件里复制一份——第二真值源正是
scripts/run-tests.sh 的 audit 套件要防的东西。
"""
import argparse
import csv
import json
import math
import os
import re
import struct
import subprocess
import sys
import time

FRAME_LEN = 30
HEAD = 0xFF
TAIL = 0xFE
ARRIVE_TOL = 0.15


# ---------------------------------------------------------------- 常数提取
def read_constants(header_path):
    """从 SerialChassis.hpp 抓三个换算常数。抓不到就报错，绝不猜默认值。"""
    src = open(header_path, encoding="utf-8").read()

    def grab(name):
        m = re.search(re.escape(name) + r"\s*=\s*([0-9.]+)f", src)
        if not m:
            raise SystemExit(f"抓不到 {name}，请检查 {header_path}")
        return float(m.group(1))

    return {
        "stick_full_scale": grab("kStickFullScale"),
        "world_vel_full_scale": grab("kWorldVelFullScale"),
        "stick_deadzone": grab("kStickDeadzone"),
    }


def make_stick_to_mps(c):
    full_s = c["stick_full_scale"]
    full_v = c["world_vel_full_scale"]
    dz = c["stick_deadzone"]

    def f(stick):
        mag = abs(stick)
        if mag <= dz:
            return 0.0
        mps = (mag - dz) * (full_v / full_s)
        return mps if stick > 0.0 else -mps

    return f


# ---------------------------------------------------------------- 帧解析
class FrameDecoder:
    def __init__(self):
        self.buf = bytearray()
        self.frames = []          # [(t_s, dict)]
        self.bad_bytes = 0

    def feed(self, data, t_now):
        self.buf.extend(data)
        while True:
            i = self.buf.find(HEAD)
            if i < 0:
                self.bad_bytes += len(self.buf)
                self.buf.clear()
                return
            if i > 0:
                self.bad_bytes += i
                del self.buf[:i]
            if len(self.buf) < FRAME_LEN:
                return
            cand = bytes(self.buf[:FRAME_LEN])
            if cand[FRAME_LEN - 1] != TAIL:
                self.bad_bytes += 1
                del self.buf[:1]
                continue
            if (sum(cand[1:28]) & 0xFF) != cand[28]:
                self.bad_bytes += 1
                del self.buf[:1]
                continue
            del self.buf[:FRAME_LEN]
            self.frames.append((t_now, self._decode(cand)))

    @staticmethod
    def _decode(f):
        def f32(off):
            return struct.unpack("<f", f[off:off + 4])[0]

        return {
            "x": f32(1), "y": f32(5), "z": f32(9),
            "translation_distance": f32(13),
            "high_err": f32(17),
            "front_err": f32(21),
            "route": f[25], "block": f[26], "error": f[27],
            "csum": f[28],
        }


# ---------------------------------------------------------------- 主程序
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True, help="被测二进制（绝对路径）")
    ap.add_argument("--header", required=True, help="SerialChassis.hpp 路径")
    ap.add_argument("--out", required=True, help="输出目录")
    ap.add_argument("--path-json", help="覆盖默认路径 JSON：[[x,y],...]")
    ap.add_argument("--timeout", type=float, default=45.0)
    ap.add_argument("--rate", type=float, default=50.0, help="odom 发布频率")
    ap.add_argument("--v-max", type=float, default=2.0, help="仿真限速，防跑飞")
    ap.add_argument("--relay-to", help="真机模式：把 pty 收到的字节原样转发到这块真串口")
    ap.add_argument("--no-odom", action="store_true",
                    help="真机模式：不发 /Odometry（让真实的 FAST_LIO 喂 Gps_node），也不做积分")
    ap.add_argument("--expect-v", type=float, default=float("nan"),
                    help="期望巡航速度 m/s（由调用方从 Gps_node.cpp 的 compute 第三个参数抓来）")
    args = ap.parse_args()

    consts = read_constants(args.header)
    s2m = make_stick_to_mps(consts)
    os.makedirs(args.out, exist_ok=True)

    path = [(0.0, 0.0), (0.0, 0.2), (0.0, 0.4), (0.0, 0.6), (0.0, 0.7),
            (1.0, 0.8), (1.5, 0.8)]
    if args.path_json:
        path = [tuple(p) for p in json.load(open(args.path_json, encoding="utf-8"))]
    target = path[-1]

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node

    master_fd, slave_fd = os.openpty()
    slave_path = os.ttyname(slave_fd)
    os.set_blocking(master_fd, False)
    import tty as ttymod
    ttymod.setraw(slave_fd)

    relay_fd = None
    if args.relay_to:
        import termios
        relay_fd = os.open(args.relay_to, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(relay_fd)
        attrs[0] = 0                                        # iflag
        attrs[1] = 0                                        # oflag
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0                                        # lflag
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(relay_fd, termios.TCSANOW, attrs)

    env = dict(os.environ)
    env["GPS_FAKE_SERIAL"] = slave_path

    dec = FrameDecoder()
    state = {"x": 0.0, "y": 0.0, "vx": 0.0, "vy": 0.0}
    cmd = {"x": 0.0, "y": 0.0}
    counters = {"odom": 0}

    t0 = time.monotonic()
    last_t = {"t": t0}

    rclpy.init()
    node = Node("gpsnode_sim")
    pub = node.create_publisher(Odometry, "/Odometry", 10) if not args.no_odom else None

    def drain():
        while True:
            try:
                data = os.read(master_fd, 8192)
            except BlockingIOError:
                return
            except OSError:
                return
            if not data:
                return
            dec.feed(data, time.monotonic() - t0)
            if relay_fd is not None:
                try:
                    os.write(relay_fd, data)
                except OSError:
                    pass

    def on_timer():
        drain()
        if args.no_odom:
            return
        if dec.frames:
            c = dec.frames[-1][1]
            cmd["x"], cmd["y"] = c["x"], c["y"]

        now = time.monotonic()
        dt = now - last_t["t"]
        last_t["t"] = now

        state["vx"] = max(-args.v_max, min(args.v_max, s2m(cmd["x"])))
        state["vy"] = max(-args.v_max, min(args.v_max, s2m(cmd["y"])))
        state["x"] += state["vx"] * dt
        state["y"] += state["vy"] * dt

        if pub is None:
            return
        msg = Odometry()
        now_ns = node.get_clock().now().nanoseconds
        msg.header.stamp.sec = now_ns // 1_000_000_000
        msg.header.stamp.nanosec = now_ns % 1_000_000_000
        msg.header.frame_id = "map"
        msg.child_frame_id = "base_link"
        msg.pose.pose.position.x = state["x"]
        msg.pose.pose.position.y = state["y"]
        msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x = state["vx"]
        msg.twist.twist.linear.y = state["vy"]
        pub.publish(msg)
        counters["odom"] += 1

    timer = node.create_timer(1.0 / args.rate, on_timer)

    proc = subprocess.Popen([args.bin], env=env,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, errors="replace")

    killed = False
    while proc.poll() is None:
        rclpy.spin_once(node, timeout_sec=0.01)
        if time.monotonic() - t0 > args.timeout:
            proc.kill()
            killed = True
            break

    for _ in range(30):                      # 把 pty 里剩下的字节读干净
        before = len(dec.frames)
        drain()
        if len(dec.frames) == before and not dec.buf:
            break
        time.sleep(0.005)

    out_text = proc.stdout.read() if proc.stdout else ""
    exit_code = proc.returncode
    duration = time.monotonic() - t0

    node.destroy_node()
    rclpy.shutdown()
    os.close(master_fd)
    os.close(slave_fd)
    if relay_fd is not None:
        os.close(relay_fd)

    # ------------------------------------------------------------ 落盘
    with open(os.path.join(args.out, "frames.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["idx", "t_s", "x", "y", "z", "translation_distance",
                    "high_err", "front_err", "route", "block", "error", "csum"])
        for i, (t, c) in enumerate(dec.frames):
            w.writerow([i, f"{t:.4f}", f"{c['x']:.3f}", f"{c['y']:.3f}", f"{c['z']:.3f}",
                        f"{c['translation_distance']:.3f}", f"{c['high_err']:.3f}",
                        f"{c['front_err']:.3f}", c["route"], c["block"], c["error"],
                        c["csum"]])

    sticks = [math.hypot(c["x"], c["y"]) for _, c in dec.frames]
    zero_frames = [t for t, c in dec.frames
                   if abs(c["x"]) < 1e-6 and abs(c["y"]) < 1e-6 and abs(c["z"]) < 1e-6]
    # 起步零帧不算"看门狗误触发"：进程刚起来还没拿到 odom 时发零帧停车是设计行为。
    # 只有"已经动过之后又掉回零、且不是收尾那一帧"才是真问题。
    nonzero_times = [t for t, c in dec.frames
                     if abs(c["x"]) > 1e-6 or abs(c["y"]) > 1e-6 or abs(c["z"]) > 1e-6]
    first_move_t = min(nonzero_times) if nonzero_times else 0.0
    # 逐轴回算速度：这是"车实际会得到的指令速度"，比 stick 幅值有物理意义
    speeds = [math.hypot(s2m(c["x"]), s2m(c["y"])) for _, c in dec.frames]
    moving = [v for v in speeds if v > 0.0]
    z_nonzero = sum(1 for _, c in dec.frames if abs(c["z"]) > 1e-6)
    aux_nonzero = sum(1 for _, c in dec.frames
                      if abs(c["translation_distance"]) > 1e-6
                      or abs(c["high_err"]) > 1e-6 or abs(c["front_err"]) > 1e-6)
    dist = math.hypot(state["x"] - target[0], state["y"] - target[1])

    summary = {
        "exit_code": exit_code,
        "killed_by_timeout": killed,
        "duration_s": round(duration, 3),
        "frames_total": len(dec.frames),
        "frames_per_s": round(len(dec.frames) / duration, 2) if duration > 0 else 0.0,
        "bad_bytes": dec.bad_bytes,
        "residual_bytes": len(dec.buf),
        "zeros_total": len(zero_frames),
        "zeros_before_end": sum(1 for t in zero_frames
                                if first_move_t + 0.3 < t < duration - 0.3),
        "zeros_before_first_move": sum(1 for t in zero_frames if t <= first_move_t + 0.3),
        "stick_abs_median": round(sorted(sticks)[len(sticks) // 2], 2) if sticks else 0.0,
        "stick_abs_max": round(max(sticks), 2) if sticks else 0.0,
        "speed_median": round(sorted(moving)[len(moving) // 2], 4) if moving else 0.0,
        "speed_max": round(max(moving), 4) if moving else 0.0,
        "speed_expected": args.expect_v,
        "z_nonzero": z_nonzero,
        "aux_nonzero": aux_nonzero,
        "sim_final": {"x": round(state["x"], 3), "y": round(state["y"], 3)},
        "target": list(target),
        "dist_to_target": round(dist, 3),
        "arrive_tol": ARRIVE_TOL,
        "arrived": dist <= ARRIVE_TOL,
        "odom_simulated": not args.no_odom,
        "odom_sent": counters["odom"],
        "constants": consts,
        "stdout_tail": (out_text or "")[-2000:],
    }
    with open(os.path.join(args.out, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    brief = {k: summary[k] for k in
             ("exit_code", "frames_total", "frames_per_s", "arrived",
              "dist_to_target", "speed_median", "bad_bytes", "zeros_before_end",
              "z_nonzero", "aux_nonzero")}
    print("SUMMARY " + json.dumps(brief, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
