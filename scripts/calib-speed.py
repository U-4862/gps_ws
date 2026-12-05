#!/usr/bin/env python3
"""速度标定：发一组已知摇杆量，用雷达 odom 量真实位移，反算 stick ↔ m/s。

为什么这样标：
  · 位移来自 FAST_LIO/slam_bridge 的 odom，时间来自同一循环的 monotonic 时钟，
    不需要人工对表、不需要卷尺。
  · 用「路径长度积分」而不是「起止位移」，因为底盘偏航在抖，瞬时运动方向会转；
    路径长度对方向不敏感，是被控对象真正走过的距离。
  · 整段标定**串口一直在线**（burst 之间发零速帧维持），不让下位机因 200ms 无帧
    回落遥控器、重新初始化世界系，否则每个 burst 的"世界 +x"都指向不同方向。

用法（先起雷达 + FAST_LIO，再跑本脚本）：
    scripts/calib-speed.py --dry-run                       # 只验证 odom 通不通
    scripts/calib-speed.py --bursts 20,40,60 --secs 3 --live
    scripts/calib-speed.py --stick 30 --secs 4 --live      # 单点
"""
import argparse
import math
import os
import struct
import sys
import termios
import threading
import time


# ---------------------------------------------------------------- 协议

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


# ---------------------------------------------------------------- odom

class Odom:
    def __init__(self, topic):
        import rclpy
        from nav_msgs.msg import Odometry
        self.lock = threading.Lock()
        self.s = None
        self.n = 0
        rclpy.init(args=None)
        self._rclpy = rclpy
        self.node = rclpy.create_node('calib_speed_probe')
        self.node.create_subscription(Odometry, topic, self._cb, 100)

    def _cb(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.s = (time.monotonic(), p.x, p.y, yaw)
            self.n += 1

    def spin(self, t=0.0):
        self._rclpy.spin_once(self.node, timeout_sec=t)

    def now(self):
        with self.lock:
            return self.s

    def wait(self, timeout=15.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self.spin(0.05)
            if self.now():
                return True
        return False

    def close(self):
        self.node.destroy_node()
        self._rclpy.shutdown()


def angdiff(a, b):
    d = a - b
    return math.atan2(math.sin(d), math.cos(d))


# ---------------------------------------------------------------- 单段执行

def run_segment(odom, fd, stick, secs, rate):
    """发 stick 持续 secs，返回该段的路径长度、净位移、起止偏航。"""
    frame = ZERO if abs(stick) < 1e-6 else build_frame(stick, 0.0, 0.0)
    period = 1.0 / rate
    path = 0.0
    prev = odom.now()
    start = prev
    sent = 0
    last = prev
    t0 = time.monotonic()
    nxt = t0
    while True:
        t = time.monotonic()
        if t - t0 >= secs:
            break
        if t >= nxt:
            os.write(fd, frame)
            sent += 1
            nxt += period
        odom.spin(0.004)
        cur = odom.now()
        if cur and prev and cur[0] != prev[0]:
            path += math.hypot(cur[1] - prev[1], cur[2] - prev[2])
        if cur:
            prev = cur
            last = cur
    dt = time.monotonic() - t0
    net = math.hypot(last[1] - start[1], last[2] - start[2]) if start and last else 0.0
    dyaw = angdiff(last[3], start[3]) if start and last else 0.0
    return dict(stick=stick, secs=dt, path=path, net=net, dyaw=dyaw, sent=sent,
                p0=start, p1=last)


# ---------------------------------------------------------------- 主流程

def main():
    ap = argparse.ArgumentParser(description='用雷达 odom 标定底盘速度量纲')
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--topic', default='/Odometry')
    ap.add_argument('--stick', type=float, default=30.0)
    ap.add_argument('--bursts', default='', help='多点扫描，如 20,40,60,100')
    ap.add_argument('--secs', type=float, default=4.0)
    ap.add_argument('--rate', type=float, default=20.0)
    ap.add_argument('--settle', type=float, default=1.0, help='burst 之间发零速的时长')
    ap.add_argument('--live', action='store_true')
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args()

    odom = Odom(args.topic)
    if not odom.wait(15.0):
        print(f'[ERR] 15 秒内没收到 {args.topic}')
        odom.close()
        return 3
    s = odom.now()
    print(f'✓ odom 通了 ({odom.n} 帧) x={s[1]:+.3f} y={s[2]:+.3f} yaw={math.degrees(s[3]):+.1f}°')
    if args.dry_run:
        odom.close()
        return 0
    if not args.live:
        p0 = odom.now()
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0:
            odom.spin(0.02)
        p1 = odom.now()
        print(f'静置 2s 漂移 {math.hypot(p1[1]-p0[1], p1[2]-p0[2])*1000:.1f} mm（未动车，加 --live 才发）')
        odom.close()
        return 0

    sticks = ([float(v) for v in args.bursts.split(',') if v.strip()]
              if args.bursts else [args.stick])
    for v in sticks:
        if abs(v) > 150.0:
            print(f'[ERR] 摇杆量超 ±150: {v}')
            odom.close()
            return 2

    fd = open_port(args.port)
    results = []
    try:
        print(f'串口已开，先发 {args.settle:.1f}s 零速帧把链路养起来')
        run_segment(odom, fd, 0.0, args.settle, args.rate)
        for k, v in enumerate(sticks, 1):
            print(f'--- burst {k}/{len(sticks)}: stick={v:+.0f} {args.secs:.1f}s ---')
            r = run_segment(odom, fd, v, args.secs, args.rate)
            results.append(r)
            print(f'    路径 {r["path"]:.3f} m  净位移 {r["net"]:.3f} m  '
                  f'偏航 {math.degrees(r["dyaw"]):+.1f}°  {r["sent"]} 帧')
            if k < len(sticks):
                run_segment(odom, fd, 0.0, args.settle, args.rate)
    finally:
        try:
            for _ in range(10):
                os.write(fd, ZERO)
            termios.tcdrain(fd)
        except OSError:
            pass
        os.close(fd)
        odom.close()

    if not results:
        return 1

    print()
    print('=' * 74)
    print(f'{"stick":>7} {"时长":>6} {"路径":>8} {"净位移":>8} {"速度":>10} {"k":>10} {"偏航":>9}')
    print('-' * 74)
    pts = []
    for r in results:
        v = r['path'] / r['secs'] if r['secs'] > 0 else 0.0
        k = r['stick'] / v if v > 1e-4 else float('nan')
        print(f'{r["stick"]:>7.0f} {r["secs"]:>6.2f}s {r["path"]:>7.3f}m '
              f'{r["net"]:>7.3f}m {v:>9.4f}m/s {k:>9.1f} {math.degrees(r["dyaw"]):>+8.1f}°')
        if v > 1e-4:
            pts.append((r['stick'], v))
    print('=' * 74)

    if len(pts) >= 2:
        # 最小二乘过原点拟合 v = a * stick（判线性）
        a = sum(s0 * v for s0, v in pts) / sum(s0 * s0 for s0, _ in pts)
        resid = [(v - a * s0) for s0, v in pts]
        print(f'线性拟合(过原点)  v = {a:.5f} · stick   → k = {1/a:.1f} stick/(m/s)')
        print(f'满量程 150 对应   {a*150:.3f} m/s')
        print(f'残差            ' + '  '.join(f'{x*1000:+.0f}mm/s' for x in resid))
        # 逐段斜率（看是否非线性）
        for i in range(len(pts) - 1):
            dv = pts[i+1][1] - pts[i][1]
            ds = pts[i+1][0] - pts[i][0]
            if abs(ds) > 1e-6:
                print(f'  区间 {pts[i][0]:.0f}→{pts[i+1][0]:.0f}: 斜率 {dv/ds*1000:.2f} mm/s per stick')
    elif pts:
        s0, v = pts[0]
        print(f'单点: {s0:.0f} stick → {v:.4f} m/s, k = {s0/v:.1f} stick/(m/s)')
        print(f'按线性外推满量程 150 → {v/s0*150:.3f} m/s')
    else:
        print('车没动，无法标定')

    print()
    print('当前代码里的假设: kStickFullScale=150 / kWorldVelFullScale=3.75 → 40 stick/(m/s)')
    if pts:
        kk = 1 / (sum(s0 * v for s0, v in pts) / sum(s0 * s0 for s0, _ in pts))
        print(f'实测 k = {kk:.1f}  →  代码假设偏了 {kk/40.0:.2f}×')
    return 0


if __name__ == '__main__':
    sys.exit(main())
