#!/usr/bin/env python3
"""闭环挪车：给一个世界系位移，用 odom 反馈把它走完。

为什么必须闭环（上一版开环挪车的教训）：
  · 底盘是「带回差的仿射系统」：v = 0.010473·stick − 0.1143，不是过原点的比例；
  · 低档位测出来的 secant 增益（0.0047 m/(stick·s)）外推到高档位会差 1.7 倍；
  · 再叠上起步斜坡，最终实测超了 3.3 倍。
  → 所以不再"算时间发指令"，改成"发一点点、量一下、不够再发"。

轴映射（本机实测，见 docs/calibration.md）：
  底盘 +x  →  世界方向 yaw + 90.7°
  底盘 +y  →  世界方向 yaw + 188.4°
  （两个偏移在每次开机后需要重新标一次，scripts/axis-map 那套流程）

安全策略：
  · 速度上限默认 0.22 m/s（撞墙那次是 0.42）；
  · 卡死检测：命令在走但 0.6 s 内位移 < 1 cm 就停；
  · 总里程上限，超了停；
  · 收尾一定发 10 帧零速。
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


# 与 SerialChassis.hpp world_vel_to_stick() 同口径（docs/calibration.md §1，4 s 稳态）
K_STICK_PER_MPS = 150.0 / 1.571   # kStickFullScale / kWorldVelFullScale ≈ 95.48
DEADBAND_STICK = 10.9
OFF_X_DEG = 90.7          # 底盘 +x 在世界系里的方向偏移
OFF_Y_DEG = 188.4         # 底盘 +y 在世界系里的方向偏移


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
    _, _, _, _, _, _, cc = termios.tcgetattr(fd)
    cc = list(cc)
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW,
                      [0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL, 0,
                       termios.B115200, termios.B115200, cc])
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def vel_to_stick(mps):
    """m/s → 摇杆量，仿射 + 死区补偿；只有 v≈0 才归零（死区是软的，低速仍可走）。"""
    if abs(mps) < 1e-6:
        return 0.0
    return math.copysign(abs(mps) * K_STICK_PER_MPS + DEADBAND_STICK, mps)


class Odom(Node):
    def __init__(self, topic):
        super().__init__('mover')
        self.lock = threading.Lock()
        self.x = self.y = self.yaw = None
        self.n = 0
        self.create_subscription(Odometry, topic, self.cb, 20)

    def cb(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.x, self.y, self.yaw = p.x, p.y, yaw
            self.n += 1

    def get(self):
        with self.lock:
            return self.x, self.y, self.yaw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--topic', default='/Odometry')
    ap.add_argument('--dx', type=float, default=0.0, help='世界系 x 位移（米）')
    ap.add_argument('--dy', type=float, default=0.0, help='世界系 y 位移（米）')
    ap.add_argument('--vmax', type=float, default=0.22, help='m/s')
    ap.add_argument('--tol', type=float, default=0.06, help='到位容差 m')
    ap.add_argument('--kp', type=float, default=1.6)
    ap.add_argument('--stick-cap', type=float, default=90.0)
    ap.add_argument('--max-travel', type=float, default=None)
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args()

    if abs(args.dx) < 1e-6 and abs(args.dy) < 1e-6:
        sys.exit('[ERR] 给个 --dx 或 --dy')

    rclpy.init()
    od = Odom(args.topic)

    def _spin():
        try:
            rclpy.spin(od)
        except Exception:
            pass

    threading.Thread(target=_spin, daemon=True).start()
    t0 = time.monotonic()
    while od.get()[0] is None:
        if time.monotonic() - t0 > 10:
            sys.exit(f'[ERR] 收不到 {args.topic}')
        time.sleep(0.1)

    x0, y0, yaw0 = od.get()
    tx, ty = x0 + args.dx, y0 + args.dy
    total = math.hypot(args.dx, args.dy)
    cap = args.max_travel if args.max_travel else total * 1.6 + 0.3

    print(f'起点 ({x0:+.3f}, {y0:+.3f}) yaw {math.degrees(yaw0):+.1f}°')
    print(f'目标 ({tx:+.3f}, {ty:+.3f})  距离 {total:.3f} m  vmax {args.vmax} m/s  '
          f'里程上限 {cap:.2f} m')
    if args.dry_run:
        print('[dry-run] 不发帧')
        return 0

    if os.system(f'fuser -s {args.port} >/dev/null 2>&1') == 0:
        sys.exit(f'[ERR] {args.port} 被别的进程占用')

    fd = open_port(args.port)
    period = 0.05
    travelled = 0.0
    last_x, last_y = x0, y0
    stuck_t, stuck_ref = time.monotonic(), (x0, y0)
    last_print = 0.0
    reason = '到位'

    try:
        for _ in range(6):
            os.write(fd, ZERO)
            time.sleep(period)

        while True:
            cx, cy, cyaw = od.get()
            ex, ey = tx - cx, ty - cy
            dist = math.hypot(ex, ey)
            now = time.monotonic()

            if dist < args.tol:
                reason = '到位'
                break
            travelled += math.hypot(cx - last_x, cy - last_y)
            last_x, last_y = cx, cy
            if travelled > cap:
                reason = f'超里程 {travelled:.2f} m > {cap:.2f} m'
                break

            # 期望世界速度
            vx = max(-args.vmax, min(args.vmax, args.kp * ex))
            vy = max(-args.vmax, min(args.vmax, args.kp * ey))

            # 世界速度 → 底盘 x/y 摇杆量（按当前航向的轴映射）
            ax = math.radians(cyaw) + math.radians(OFF_X_DEG)
            ay = math.radians(cyaw) + math.radians(OFF_Y_DEG)
            # 两个轴实测夹角 97.7°，是斜交基，不能拿投影当系数，要解 2x2
            m11, m21 = math.cos(ax), math.sin(ax)
            m12, m22 = math.cos(ay), math.sin(ay)
            det = m11 * m22 - m12 * m21
            a = (vx * m22 - vy * m12) / det
            b = (m11 * vy - m21 * vx) / det
            sx = vel_to_stick(a)
            sy = vel_to_stick(b)
            sx = max(-args.stick_cap, min(args.stick_cap, sx))
            sy = max(-args.stick_cap, min(args.stick_cap, sy))

            os.write(fd, build_frame(sx, sy, 0.0))

            # 卡死检测
            if math.hypot(cx - stuck_ref[0], cy - stuck_ref[1]) > 0.015:
                stuck_ref = (cx, cy)
                stuck_t = now
            elif now - stuck_t > 0.8 and (abs(sx) + abs(sy)) > 0 and dist > 0.15:
                reason = '卡死（命令在走但 0.8 s 没位移）'
                break

            if now - last_print > 0.4:
                last_print = now
                print(f'  剩 {dist:5.3f} m  误差 ({ex:+.3f},{ey:+.3f})  '
                      f'发 ({sx:+5.1f},{sy:+5.1f})  里程 {travelled:.2f}')
            time.sleep(period)
    finally:
        for _ in range(12):
            os.write(fd, ZERO)
            time.sleep(period)
        termios.tcdrain(fd)
        os.close(fd)

    cx, cy, cyaw = od.get()
    print()
    print(f'结束原因：{reason}')
    print(f'最终 ({cx:+.3f}, {cy:+.3f}) yaw {math.degrees(cyaw):+.1f}°')
    print(f'实际到目标误差 {math.hypot(tx - cx, ty - cy):.3f} m   总里程 {travelled:.3f} m')
    print('[安全] 12 帧零速已发')
    return 0


if __name__ == '__main__':
    code = main()
    try:
        rclpy.try_shutdown()
    except Exception:
        pass
    sys.exit(code)
