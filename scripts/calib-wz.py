#!/usr/bin/env python3
"""z 通道验证：发一串 wz，用 FAST_LIO odom 的偏航增量量真实转角。

判定标准：
  · 每个 burst 前后偏航差 ≈ 0        → 固件把 z 吞了（yaw hold 占着航道）
  · 偏航差有量级、符号跟 wz 一致      → z 通了
  · 偏航差方向跟 wz 相反              → 符号约定反了
"""
import argparse
import math
import os
import struct
import sys
import termios
import threading
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


def build_frame(x, y, z, td=0.0, he=0.0, fe=0.0, route=0, block=0, err=0):
    b = bytearray(30)
    b[0] = 0xFF
    struct.pack_into('<fff', b, 1, float(x), float(y), float(z))
    struct.pack_into('<fff', b, 13, float(td), float(he), float(fe))
    b[25] = route & 0xFF
    b[26] = block & 0xFF
    b[27] = err & 0xFF
    b[28] = sum(b[1:28]) & 0xFF
    b[29] = 0xFE
    return bytes(b)


ZERO = build_frame(0.0, 0.0, 0.0)


def open_port(device):
    if not os.path.exists(device):
        sys.exit(f'[ERR] 串口不存在: {device}')
    fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_SYNC)
    iflag, oflag, cflag, lflag, ispeed, ospeed, cc = termios.tcgetattr(fd)
    cc = list(cc)
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW,
                      [0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL, 0,
                       termios.B115200, termios.B115200, cc])
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def quat_to_yaw(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class OdomCache(Node):
    def __init__(self, topic):
        super().__init__('spin_seq_probe')
        self.lock = threading.Lock()
        self.yaw = None
        self.t = None
        self.n = 0
        self.create_subscription(Odometry, topic, self.cb, 20)

    def cb(self, msg):
        q = msg.pose.pose.orientation
        with self.lock:
            self.yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
            self.t = time.monotonic()
            self.n += 1

    def get(self):
        with self.lock:
            return self.yaw, self.t, self.n


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--topic', default='/Odometry')
    ap.add_argument('--bursts', default='100,-100,150')
    ap.add_argument('--secs', type=float, default=1.5)
    ap.add_argument('--rest', type=float, default=1.2)
    ap.add_argument('--rate', type=float, default=20.0)
    ap.add_argument('--live', action='store_true')
    args = ap.parse_args()

    bursts = [float(s) for s in args.bursts.split(',')]

    rclpy.init()
    node = OdomCache(args.topic)
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()

    print(f'等待 {args.topic} ...')
    t0 = time.monotonic()
    while node.get()[0] is None:
        if time.monotonic() - t0 > 10.0:
            sys.exit(f'[ERR] 10s 内没收到 {args.topic}（FAST_LIO 没起？）')
        time.sleep(0.1)
    print(f'odom 已连接，首帧 yaw = {math.degrees(node.get()[0]):+.2f}°')

    fd = None if not args.live else open_port(args.port)
    if fd is not None:
        for _ in range(10):
            os.write(fd, ZERO)
        termios.tcdrain(fd)

    period = 1.0 / args.rate
    rows = []
    try:
        for k, z in enumerate(bursts, 1):
            y0, _, n0 = node.get()
            print(f'\n[{k}/{len(bursts)}] z={z:+.0f}  {args.secs:.1f}s', end='', flush=True)
            if fd is None:
                print('  (dry-run)')
                time.sleep(args.secs)
            else:
                f = build_frame(0.0, 0.0, z)
                t_end = time.monotonic() + args.secs
                sent = 0
                while time.monotonic() < t_end:
                    os.write(fd, f)
                    sent += 1
                    time.sleep(period)
                for _ in range(8):
                    os.write(fd, ZERO)
                    time.sleep(period)
                termios.tcdrain(fd)
                print(f'  发出 {sent} 帧')
            time.sleep(args.rest)

            y1, _, n1 = node.get()
            if y0 is None or y1 is None:
                rows.append((z, None, n1 - n0))
                continue
            dyaw = math.degrees(wrap(y1 - y0))
            rows.append((z, dyaw, n1 - n0))
            print(f'     偏航 {dyaw:+.2f}°')
    finally:
        if fd is not None:
            for _ in range(10):
                os.write(fd, ZERO)
            termios.tcdrain(fd)
            os.close(fd)
            print('\n[安全] 已发 10 帧零速')
        rclpy.shutdown()

    print('\n' + '=' * 62)
    print(f'{"z":>6} {"偏航变化":>12} {"odom 帧":>9}  判定')
    print('-' * 62)
    any_moved = False
    for z, d, n in rows:
        if d is None:
            verdict = '无 odom'
        elif abs(d) < 2.0:
            verdict = '没转（z 被吞）'
        else:
            any_moved = True
            verdict = '转了' + ('，方向与 z 同号 ✓' if (d > 0) == (z > 0) else '，**方向与 z 反号**')
        print(f'{z:>+6.0f} {("%+.2f°" % d) if d is not None else "-":>12} {n:>9}  {verdict}')
    print('=' * 62)
    if not any_moved:
        print('结论：z 通道完全无效。固件 yaw hold 占着航道，必须关 CHASSIS_YAW_HOLD。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
