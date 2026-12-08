#!/usr/bin/env python3
"""靠墙 + 摆正：两阶段机动，全程闭环。

阶段 A「退到墙边」：不看里程，直接看雷达——把车倒退到正后方净空降到 --target-clear。
  为什么不靠里程？FAST_LIO 这两米往返已有漂移（挪回后 292°~332° 读数跟原位对不上），
  拿漂过的 odom 去贴墙必然顶。雷达量的是真距离。
阶段 B「摆正」：用 z 把 odom 偏航转回目标值。陀螺仪没接的配置下 z 可用，
  但符号与文档相反（实测 z=+100 → 偏航 −81°），所以这里取负号。

坐标系约定（本机实测，见 docs/calibration.md）：
  · 底盘 +x 在世界系的方向 = odom_yaw + 90.7°
  · 雷达方位角 = 世界方向 − odom_yaw（FAST_LIO 世界系由雷达 t0 姿态定义）
  两式相消 → 底盘 +x 恒对应雷达 90.7°，底盘正后方恒对应雷达 270.7°。

为什么不用单帧取最小值：单帧约 2 万点，按方位分布稀疏，同一扇区在不同帧里
可能这一帧只有地面点、下一帧才扫到障碍，单帧结论抖动很大（实测同一扇区在
0.80 m 与 2.82 m 之间跳）。这里改成「按 2° 分箱、跨帧取累计最小值」。
地面点用高度带下限剔除（实测地面在 z=−0.075）；机械臂用高度带上限剔除。
"""
import argparse
import collections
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
from livox_ros_driver2.msg import CustomMsg


STICK_PER_MPS = 150.0 / 1.571   # docs/calibration.md §1，与 SerialChassis.hpp 同口径
DEADBAND_STICK = 10.9
WZ_DEG_PER_STICK = 0.650    # ω(°/s) = 0.650·(|z| − 16.6)
WZ_DEADBAND = 16.6
CHASSIS_BACK_BEARING = 270.7   # 底盘正后方在雷达坐标系里的方位角
BIN_DEG = 2


def build_frame(x, y, z):
    b = bytearray(30)
    b[0] = 0xFF
    struct.pack_into('<fff', b, 1, float(x), float(y), float(z))
    b[28] = sum(b[1:28]) & 0xFF
    b[29] = 0xFE
    return bytes(b)


ZERO = build_frame(0.0, 0.0, 0.0)


def open_port(device):
    if not os.path.exists(device):
        sys.exit(f'[ERR] 串口不存在: {device}')
    fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_SYNC)
    _, _, _, _, _, _, cc = termios.tcgetattr(fd)
    cc = list(cc)
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW,
                      [0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL, 0,
                       termios.B115200, termios.B115200, cc])
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


class State(Node):
    def __init__(self, odom_topic, cloud_topic, band, rmin, rmax):
        super().__init__('maneuver')
        self.lock = threading.Lock()
        self.x = self.y = self.yaw = None
        self.hist = collections.deque(maxlen=15)   # 最近 15 帧，约 1.5 s
        self.frames = 0
        self.band = band
        self.rmin, self.rmax = rmin, rmax
        self.create_subscription(Odometry, odom_topic, self.cb_odom, 20)
        self.create_subscription(CustomMsg, cloud_topic, self.cb_cloud, 5)

    def cb_odom(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                      1 - 2 * (q.y * q.y + q.z * q.z)))
        with self.lock:
            self.x, self.y, self.yaw = p.x, p.y, yaw

    def cb_cloud(self, m):
        lo, hi = self.band
        acc = {}
        for p in m.points:
            if not (lo <= p.z <= hi):
                continue
            r = math.hypot(p.x, p.y)
            if r < self.rmin or r > self.rmax:
                continue
            k = int((math.degrees(math.atan2(p.y, p.x)) % 360.0) // BIN_DEG)
            old = acc.get(k)
            if old is None or r < old:
                acc[k] = r
        with self.lock:
            self.hist.append(acc)
            self.frames += 1

    def odom(self):
        with self.lock:
            return self.x, self.y, self.yaw

    def reset_bins(self):
        with self.lock:
            self.hist.clear()

    def clearance(self, bearing, fan):
        """滚动窗口最小：最近 ~1.5 s 的帧里，该方位 ±fan 内最近障碍的水平距离。

        不能用「开机以来累计最小」——一次路人走过或机械臂扫过留下的 0.96 m
        会永远钉住，车就再也不敢往前（实测只退了 0.10 m 就误判到墙）。
        """
        with self.lock:
            frames = list(self.hist)
        lo = (bearing - fan) % 360.0
        span = 2 * fan
        best = float('inf')
        for acc in frames:
            for k, r in acc.items():
                c = (k * BIN_DEG + BIN_DEG / 2.0) % 360.0
                d = (c - lo) % 360.0
                if d <= span and r < best:
                    best = r
        return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--odom', default='/Odometry')
    ap.add_argument('--cloud', default='/livox/lidar')
    ap.add_argument('--back-until', action='store_true',
                    help='启用阶段 A：后退到墙边')
    ap.add_argument('--target-clear', type=float, default=0.75)
    ap.add_argument('--fan', type=float, default=8.0)
    ap.add_argument('--back-speed', type=float, default=0.15)
    ap.add_argument('--band-lo', type=float, default=0.15)
    ap.add_argument('--band-hi', type=float, default=1.20)
    ap.add_argument('--rmin', type=float, default=0.80,
                    help='自车半径，小于它的点当作车体自反射丢掉')
    ap.add_argument('--align-yaw', type=float, default=None,
                    help='阶段 B：转到该偏航角（度）')
    ap.add_argument('--yaw-tol', type=float, default=1.5)
    ap.add_argument('--max-back', type=float, default=4.0)
    ap.add_argument('--timeout', type=float, default=120.0)
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args()

    if not args.back_until and args.align_yaw is None:
        sys.exit('[ERR] 至少给 --back-until 或 --align-yaw')

    rclpy.init()
    st = State(args.odom, args.cloud, (args.band_lo, args.band_hi), args.rmin, 12.0)

    def _spin():
        try:
            rclpy.spin(st)
        except Exception:
            pass

    threading.Thread(target=_spin, daemon=True).start()

    t0 = time.monotonic()
    while st.odom()[0] is None:
        if time.monotonic() - t0 > 10:
            sys.exit(f'[ERR] 收不到 {args.odom}')
        time.sleep(0.1)
    while st.frames < 30:
        if time.monotonic() - t0 > 20:
            sys.exit(f'[ERR] 收不到 {args.cloud}')
        time.sleep(0.1)

    x0, y0, yaw0 = st.odom()
    d0 = st.clearance(CHASSIS_BACK_BEARING, args.fan)
    print(f'起点 ({x0:+.3f}, {y0:+.3f}) 偏航 {yaw0:+.1f}°')
    print(f'自车半径 {args.rmin:.2f} m   雷达 {CHASSIS_BACK_BEARING:.1f}° ±{args.fan:.0f}° 后方净空 '
          f'{"无回波" if not math.isfinite(d0) else f"{d0:.2f} m"}  '
          f'（30 帧累计）')

    if args.dry_run:
        print('[dry-run] 不发帧')
        return 0

    if os.system(f'fuser -s {args.port} >/dev/null 2>&1') == 0:
        sys.exit(f'[ERR] {args.port} 被占用')

    fd = open_port(args.port)
    t_start = time.monotonic()
    travelled = 0.0
    last = (x0, y0)
    reasons = []

    try:
        for _ in range(6):
            os.write(fd, ZERO)
            time.sleep(0.05)

        # ---------------- 阶段 A：退到墙边 ----------------
        if args.back_until:
            print('\n--- A 后退到墙边 ---')
            while True:
                if time.monotonic() - t_start > args.timeout:
                    reasons.append('超时'); break
                cx, cy, _ = st.odom()
                travelled += math.hypot(cx - last[0], cy - last[1])
                last = (cx, cy)
                if travelled > args.max_back:
                    reasons.append(f'超过最大后退 {args.max_back} m'); break

                d = st.clearance(CHASSIS_BACK_BEARING, args.fan)
                if math.isfinite(d):
                    print(f'  后方净空 {d:.2f} m   已退 {travelled:.2f} m', end='\r')
                    if d <= args.target_clear:
                        reasons.append(f'后方净空 {d:.2f} m ≤ {args.target_clear} m')
                        break

                sx = -(args.back_speed * STICK_PER_MPS + DEADBAND_STICK)
                os.write(fd, build_frame(sx, 0.0, 0.0))
                time.sleep(0.05)

            for _ in range(10):
                os.write(fd, ZERO)
                time.sleep(0.05)
            print(f'\n  A 结束：{reasons[-1]}   后退 {travelled:.2f} m')
            st.reset_bins()

        # ---------------- 阶段 B：摆正 ----------------
        if args.align_yaw is not None:
            print('\n--- B 摆正 ---')
            t_b = time.monotonic()
            while True:
                if time.monotonic() - t_b > 40:
                    reasons.append('摆正超时'); break
                _, _, cyaw = st.odom()
                err = wrap_deg(args.align_yaw - cyaw)
                print(f'  偏航 {cyaw:+6.1f}°   误差 {err:+5.1f}°', end='\r')
                if abs(err) <= args.yaw_tol:
                    reasons.append(f'偏航 {cyaw:+.1f}° 到位')
                    break
                w = max(-22.0, min(22.0, 1.8 * err))
                mag = abs(w) / WZ_DEG_PER_STICK + WZ_DEADBAND
                z = -math.copysign(mag, w)     # 实测符号相反
                os.write(fd, build_frame(0.0, 0.0, z))
                time.sleep(0.05)
            for _ in range(10):
                os.write(fd, ZERO)
                time.sleep(0.05)
            print()
    finally:
        for _ in range(12):
            os.write(fd, ZERO)
            time.sleep(0.05)
        try:
            termios.tcdrain(fd)
        except Exception:
            pass
        os.close(fd)

    cx, cy, cyaw = st.odom()
    print()
    print('结束原因：' + ' / '.join(reasons))
    print(f'最终 ({cx:+.3f}, {cy:+.3f})  偏航 {cyaw:+.1f}°')
    print('[安全] 零速帧已发')
    return 0


if __name__ == '__main__':
    code = main()
    try:
        rclpy.try_shutdown()
    except Exception:
        pass
    sys.exit(code)
