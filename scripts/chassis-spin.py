#!/usr/bin/env python3
"""底盘原地旋转 / 摇杆量直发工具（30 字节 radar_msg 协议，零依赖）。

协议（小端）：
    [0]      0xFF
    [1..4]   x                  摇杆量，满量程 ±150
    [5..8]   y
    [9..12]  z                  角速度摇杆量，满量程 ±150
    [13..16] translation_distance (mm)
    [17..20] high_err            (mm)
    [21..24] front_err           (mm)
    [25]     route_flag
    [26]     transmit_block_flag
    [27]     error_flag
    [28]     校验和 = (Σ[1..27]) & 0xFF
    [29]     0xFE

注意 1：CHASSIS_YAW_HOLD=1 且陀螺仪有效时，下位机会静默丢弃 z，
        原地转不会生效。转不动先查这个。
注意 2：下位机 200 ms 收不到帧就回落遥控器，所以必须按固定周期连续发。
注意 3：默认 dry-run 只打印帧，加 --live 才真的写串口。

用法：
    scripts/chassis-spin.py                      # 只打印将发的帧
    scripts/chassis-spin.py --z 30 --secs 3 --live
    scripts/chassis-spin.py --z -30 --secs 3 --live   # 反向
    scripts/chassis-spin.py --x 20 --y 0 --secs 2 --live
"""
import argparse
import os
import struct
import sys
import time

FRAME_LEN = 30


def build_frame(x=0.0, y=0.0, z=0.0, td=0.0, he=0.0, fe=0.0, route=0, block=0, err=0):
    b = bytearray(FRAME_LEN)
    b[0] = 0xFF
    struct.pack_into('<fff', b, 1, float(x), float(y), float(z))
    struct.pack_into('<fff', b, 13, float(td), float(he), float(fe))
    b[25] = route & 0xFF
    b[26] = block & 0xFF
    b[27] = err & 0xFF
    b[28] = sum(b[1:28]) & 0xFF
    b[29] = 0xFE
    return bytes(b)


def open_port(port):
    import termios
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0                                             # iflag
    attrs[1] = 0                                             # oflag
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL   # cflag
    attrs[3] = 0                                             # lflag
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def main():
    ap = argparse.ArgumentParser(description='底盘原地转 / 摇杆直发')
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--x', type=float, default=0.0, help='前后摇杆量 ±150')
    ap.add_argument('--y', type=float, default=0.0, help='左右摇杆量 ±150')
    ap.add_argument('--z', type=float, default=30.0, help='转向摇杆量 ±150（默认 30）')
    ap.add_argument('--secs', type=float, default=3.0, help='持续秒数')
    ap.add_argument('--rate', type=float, default=20.0, help='发送频率 Hz')
    ap.add_argument('--live', action='store_true', help='真的写串口（否则只打印）')
    ap.add_argument('--allow-full', action='store_true',
                    help='允许摇杆量 > 60（默认拦下：实车 150 约 1.2 m/s，2026-12-05 实测过快）')
    a = ap.parse_args()

    spin = build_frame(a.x, a.y, a.z)
    stop = build_frame()

    print(f'目标: x={a.x:+.0f} y={a.y:+.0f} z={a.z:+.0f}  持续 {a.secs}s @ {a.rate}Hz')
    print(f'帧    : {spin.hex(" ")}')
    print(f'零速帧: {stop.hex(" ")}')

    if abs(a.z) > 150 or abs(a.x) > 150 or abs(a.y) > 150:
        print('✗ 摇杆量超出 ±150 满量程', file=sys.stderr)
        return 2

    peak = max(abs(a.x), abs(a.y), abs(a.z))
    if peak > 60 and not a.allow_full:
        print(f'✗ 摇杆量 {peak:.0f} 超过安全上限 60/150；'
              f'实车工作区间 11~60（约 0.1~0.5 m/s）。真要满速加 --allow-full。',
              file=sys.stderr)
        return 2

    if not a.live:
        print('\n(dry-run，没有写串口；加 --live 才真发)')
        return 0

    if not os.path.exists(a.port):
        print(f'✗ {a.port} 不存在', file=sys.stderr)
        return 2

    fd = open_port(a.port)
    period = 1.0 / a.rate
    n = 0
    t_end = time.time() + a.secs
    try:
        while time.time() < t_end:
            os.write(fd, spin)
            n += 1
            time.sleep(period)
    except KeyboardInterrupt:
        print('\n中断')
    finally:
        for _ in range(10):                 # 连发 10 帧零速，确保下位机收到
            os.write(fd, stop)
            time.sleep(0.02)
        import termios
        termios.tcdrain(fd)
        os.close(fd)

    print(f'✓ 发出 {n} 帧，末尾 10 帧零速')
    return 0


if __name__ == '__main__':
    sys.exit(main())
