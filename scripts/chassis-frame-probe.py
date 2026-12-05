#!/usr/bin/env python3
"""标定 Δ：底盘"世界系"和 odom 世界系之间的夹角。

为什么需要这个 Δ
----------------
`Docs/xcom_测试报文.txt` 第 45 行写得很清楚：

    坐标是"世界系"：+x/+y 是场地固定方向，与车头朝向无关（上电时的朝向就是基准）。

也就是说底盘要的 x/y **不是机体系**，是它自己的世界系，锚点 = **底盘上电那一刻的
车头朝向**。而 odom 的世界系锚点是 **FAST_LIO 初始化那一刻**。两个锚点不是同一时刻，
中间车可能被推过转过，于是两者之间差一个任意角

    Δ = 底盘世界系 +x 相对 odom 世界系 +x 的夹角

本脚本就是把 Δ 量出来：

  1. 发一记 **纯 +x** 的短脉冲（默认 30 stick × 0.8 s，位移约 10 cm）；
  2. 从 odom 量这段位移的真实方向 φ，按定义 φ 就是"底盘世界 +x"在 odom 里的朝向；
  3. 反过来再发一记 **纯 −x**，验证两次差 180°（差得多说明有打滑/遮挡/odom 跳变）；
  4. 把结果写进 JSON，并打印直接可用的转换式。

为什么 Δ 必须每次上电重标
-------------------------
Δ 不是机械安装误差，是两次开机时刻的姿态差 —— 这次量到 85°、下次可能 −140°，
写成常数必然错。唯一的正确做法是**每次底盘上电后跑一次本脚本**，把 Δ 存下来，
之后的每条指令都做一次 −Δ 旋转：

    # odom 世界系速度 → 底盘世界系速度
    cx =  vx_o*cos(Δ) + vy_o*sin(Δ)
    cy = -vx_o*sin(Δ) + vy_o*cos(Δ)

另外注意：底盘 **200 ms 收不到帧就回落遥控器并重新锚定世界系**，所以脉冲之间
串口必须一直在线（本脚本用后台线程 20 Hz 不停发零速帧维持）。

用法（先起雷达 + FAST_LIO，再跑）
--------------------------------
    scripts/chassis-frame-probe.py --dry-run              # 只看 odom 通不通，不发串口
    scripts/chassis-frame-probe.py                        # 完整标定（会动约 10 cm×2）
    scripts/chassis-frame-probe.py --check                # 只复核，对比已有 JSON，不覆盖
    scripts/chassis-frame-probe.py --stick 25 --secs 1.0  # 加大脉冲，位移小就把这两个调大

前置安全：车头/车尾各留 0.5 m 净空（`scripts/clearance.py --fan 8` 先看一眼）。
"""
import argparse
import json
import math
import os
import struct
import sys
import threading
import time

DEFAULT_DEV = '/dev/ttyUSB0'
DEFAULT_ODOM = '/Odometry'
DEFAULT_OUT = '/tmp/chassis_frame.json'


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
    import termios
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


class Sender(threading.Thread):
    """20 Hz 不停发帧。

    为什么用后台线程而不是在主循环里插 send：整段标定期间**一帧都不能断**
    （断 200 ms 底盘就重新锚定世界系，Δ 立刻失效），而主循环还要 spin odom、
    还要 sleep 做时序，两者节拍不同，分开最干净。frame 只是换引用，切换是原子的。
    """

    def __init__(self, fd, rate=20.0):
        super().__init__(daemon=True)
        self.fd = fd
        self.period = 1.0 / rate
        self.frame = ZERO
        self.stop_flag = False
        self.sent = 0

    def run(self):
        nxt = time.monotonic()
        while not self.stop_flag:
            t = time.monotonic()
            if t >= nxt:
                try:
                    os.write(self.fd, self.frame)
                    self.sent += 1
                except OSError:
                    self.stop_flag = True
                    break
                nxt = max(nxt + self.period, t - self.period)
            time.sleep(0.001)

    def halt(self):
        self.stop_flag = True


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
        self.node = rclpy.create_node('chassis_frame_probe')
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


def deg(x):
    return math.degrees(x)


# ---------------------------------------------------------------- 单次脉冲

def pulse(odom, sender, stick, secs, settle=0.8, guard=0.40, axis='x'):
    """发一记 stick 脉冲，返回 (dx, dy, dyaw, 期间最大位移)。

    计时口径：先记 p0 → 切到脉冲帧 → secs 秒后切回零帧 → 再等 settle 秒让车停稳，
    然后记 p1。settle 必须留够，否则把"还在滑行"的位移截掉，方向会偏。
    """
    odom.spin(0.02)
    p0 = odom.now()
    if p0 is None:
        raise RuntimeError('odom 无数据')

    sender.frame = (build_frame(stick, 0.0, 0.0) if axis == 'x'
                    else build_frame(0.0, stick, 0.0))
    t0 = time.monotonic()
    far = 0.0
    while time.monotonic() - t0 < secs:
        odom.spin(0.01)
        c = odom.now()
        if c:
            far = max(far, math.hypot(c[1] - p0[1], c[2] - p0[2]))
            if far > guard:
                break
    sender.frame = ZERO
    t1 = time.monotonic()
    while time.monotonic() - t1 < settle:
        odom.spin(0.01)
        c = odom.now()
        if c:
            far = max(far, math.hypot(c[1] - p0[1], c[2] - p0[2]))

    p1 = odom.now()
    return (p1[1] - p0[1], p1[2] - p0[2], angdiff(p1[3], p0[3]), far, p0, p1)


# ---------------------------------------------------------------- 主流程

def main():
    ap = argparse.ArgumentParser(
        description='标定底盘世界系与 odom 世界系之间的夹角 Δ',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='例: %(prog)s --stick 30 --secs 0.8 --out /tmp/chassis_frame.json')
    ap.add_argument('--device', default=DEFAULT_DEV, help='底盘串口（默认 %(default)s）')
    ap.add_argument('--odom-topic', default=DEFAULT_ODOM, help='odom 话题（默认 %(default)s）')
    ap.add_argument('--stick', type=float, default=30.0, help='脉冲摇杆量（默认 %(default)s）')
    ap.add_argument('--secs', type=float, default=0.8, help='脉冲时长（默认 %(default)s）')
    ap.add_argument('--settle', type=float, default=0.8, help='脉冲后停稳等待（默认 %(default)s）')
    ap.add_argument('--guard', type=float, default=0.40, help='单次脉冲位移上限 m（默认 %(default)s）')
    ap.add_argument('--min-disp', type=float, default=0.03,
                    help='位移小于此值判为失败，m（默认 %(default)s）')
    ap.add_argument('--repeats', type=int, default=2,
                    help='正反脉冲对重复次数（默认 %(default)s），多做几次取平均更稳')
    ap.add_argument('--out', default=DEFAULT_OUT, help='结果 JSON（默认 %(default)s）')
    ap.add_argument('--check-y', action='store_true',
                    help='额外发一记 +y 脉冲，验证 Y 轴与 Δ 正交（残差应 ≈90°）')
    ap.add_argument('--check', action='store_true', help='只复核，和已有 JSON 对比，不覆盖')
    ap.add_argument('--dry-run', action='store_true', help='不发串口，只验证 odom')
    args = ap.parse_args()

    odom = Odom(args.odom_topic)
    try:
        if not odom.wait(15.0):
            sys.exit(f'[ERR] 15 s 内没收到 {args.odom_topic}，先起雷达和 FAST_LIO')
        s = odom.now()
        print(f'odom 就绪: x={s[1]:+.4f} y={s[2]:+.4f} yaw={deg(s[3]):+.2f}°')

        if args.dry_run:
            print('[dry-run] 不做动作。确认车头车尾各 ≥0.5 m 净空后去掉 --dry-run。')
            return 0

        fd = open_port(args.device)
        sender = Sender(fd)
        sender.start()
        time.sleep(0.3)          # 先让底盘收到连续帧，别在上电锚定窗口里做动作

        runs = []       # 每项 (dir, phi, disp, dyaw)
        pairs = []      # 每对正反脉冲给出的 Δ
        for k in range(max(1, args.repeats)):
            for sgn in (+1.0, -1.0):
                tag = '+x' if sgn > 0 else '-x'
                print(f'\n[{k+1}/{args.repeats}] 脉冲 {tag} : '
                      f'stick={sgn*args.stick:g} {args.secs:g}s')
                ddx, ddy, dyw, far, _, _ = pulse(odom, sender, sgn * args.stick,
                                                 args.secs, args.settle, args.guard)
                disp = math.hypot(ddx, ddy)
                phi = math.atan2(ddy, ddx)
                print(f'  位移 {disp*1000:6.1f} mm  方向 {deg(phi):+7.2f}°  '
                      f'偏航变化 {deg(dyw):+.2f}°  最大位移 {far*1000:.0f} mm')
                runs.append(dict(direction=tag, disp_m=disp, phi_deg=deg(phi),
                                 dyaw_deg=deg(dyw)))
                time.sleep(0.4)

            p_pos = [r for r in runs[-2:] if r['direction'] == '+x'][0]
            p_neg = [r for r in runs[-2:] if r['direction'] == '-x'][0]
            ux = (math.cos(math.radians(p_pos['phi_deg']))
                  + math.cos(math.radians(p_neg['phi_deg'] + 180.0)))
            uy = (math.sin(math.radians(p_pos['phi_deg']))
                  + math.sin(math.radians(p_neg['phi_deg'] + 180.0)))
            pairs.append(math.atan2(uy, ux))

        # 各对合成再用单位向量相加，比取平均角更抗 ±180° 缠回
        ux = sum(math.cos(p) for p in pairs)
        uy = sum(math.sin(p) for p in pairs)
        delta = math.atan2(uy, ux)
        spread = max(abs(deg(angdiff(p, delta))) for p in pairs)

        disp_p = [r['disp_m'] for r in runs if r['direction'] == '+x']
        disp_n = [r['disp_m'] for r in runs if r['direction'] == '-x']
        phi_p = math.radians([r['phi_deg'] for r in runs
                              if r['direction'] == '+x'][0])
        phi_n = math.radians([r['phi_deg'] for r in runs
                              if r['direction'] == '-x'][0])

        sender.halt()
        sender.join(timeout=2.0)
        os.write(fd, ZERO)
        os.close(fd)

        # ---- Y 轴正交性（可选）
        y_res = None
        if args.check_y:
            # 底盘偶发会整条忽略一次方向突变（实测 34 stick 只走 2~8 mm），重试一次
            for attempt in (1, 2):
                time.sleep(0.6 if attempt > 1 else 0.0)
                print(f'\n[y 轴 {attempt}/2] 脉冲 +y : stick={args.stick:g} {args.secs:g}s')
                ddx, ddy, dyw, far, _, _ = pulse(odom, sender, args.stick, args.secs,
                                                 args.settle, args.guard, axis='y')
                disp = math.hypot(ddx, ddy)
                phi_y = math.atan2(ddy, ddx)
                print(f'  位移 {disp*1000:6.1f} mm  方向 {deg(phi_y):+7.2f}°  '
                      f'偏航变化 {deg(dyw):+.2f}°')
                if disp >= args.min_disp:
                    y_res = deg(angdiff(phi_y, delta + math.pi / 2.0))
                    print(f'  相对 "Δ+90°" 的残差 {y_res:+.2f}°（|残差| >15° 说明轴不正交'
                          f'或手册的 +y 定义与实测不符）')
                    break
                print('  [retry] 位移不足，重来一次')
            if y_res is None:
                print('  [FAIL] y 轴两次都不动，本次 y 检查作废')

        # ---- 判定
        ok = True
        if args.check_y and y_res is None:
            ok = False   # y 轴不是可选装饰：它不动说明底盘这次状态不对
        if min(disp_p + disp_n) < args.min_disp:
            ok = False
            print(f'\n[FAIL] 单次位移不足 {args.min_disp*1000:.0f} mm —— 摇杆量太小或死区'
                  f'偏大，加大 --stick 或 --secs 重测。')

        # 反向那一次应当与正向差 180°；差得多说明有打滑、遮挡或 odom 跳变
        dev = abs(deg(angdiff(phi_n, phi_p + math.pi)))
        if dev > 20.0:
            ok = False
            print(f'[WARN] 正反向夹角偏差 {dev:.1f}°（应 ≈0°），本次结果不可信。')

        if spread > 8.0:
            ok = False
            print(f'[WARN] 各次重复之间散布 {spread:.1f}°，重复性差，建议加 --repeats 或'
                  f'加大 --secs 重测。')

        print(f'\n{"="*58}')
        print(f'Δ = 底盘世界 +x 相对 odom 世界 +x 的夹角')
        print(f'  {deg(delta):+8.2f}°   = {delta:+.5f} rad')
        print(f'  重复 {len(pairs)} 对  散布 {spread:.1f}°  正反向偏差 {dev:.1f}°')
        print(f'  位移 正向 {min(disp_p)*1000:.0f}~{max(disp_p)*1000:.0f} mm'
              f'  反向 {min(disp_n)*1000:.0f}~{max(disp_n)*1000:.0f} mm')
        print(f'{"="*58}')
        print('\nodom 世界系速度 → 底盘世界系速度:')
        print(f'  cx =  vx*{math.cos(delta):+.5f} + vy*{math.sin(delta):+.5f}')
        print(f'  cy = -vx*{math.sin(delta):+.5f} + vy*{math.cos(delta):+.5f}')
        print('\n注意：Δ 只在本次底盘上电期间有效。底盘掉电、或串口断 >200 ms，')
        print('      底盘会重新锚定世界系，Δ 失效，必须重跑本脚本。')

        rec = dict(
            timestamp=time.strftime('%Y-%m-%d %H:%M:%S'),
            device=args.device,
            odom_topic=args.odom_topic,
            delta_rad=delta,
            delta_deg=deg(delta),
            chassis_x_in_odom_deg=deg(delta),
            ok=ok,
            pulse=dict(stick=args.stick, secs=args.secs),
            measurements=runs,
            repeats=len(pairs),
            spread_deg=spread,
            reverse_dev_deg=dev,
            y_residual_deg=y_res,
            note='Δ 只在本次底盘上电期间有效；底盘掉电或串口断 >200 ms 会重新锚定世界系。',
        )

        if args.check and os.path.exists(args.out):
            try:
                old = json.load(open(args.out))
                d = abs(deg(angdiff(delta, old['delta_rad'])))
                print(f'\n[check] 现有 JSON Δ={old["delta_deg"]:+.2f}°，'
                      f'本次 {deg(delta):+.2f}°，差 {d:.2f}°', end='')
                print(' → 未变（同一次上电）' if d < 5.0
                      else ' → 变了，底盘重新锚定过，用本次值')
            except (KeyError, ValueError, OSError) as e:
                print(f'\n[check] 读旧 JSON 失败: {e}')
            print('[check] 不覆盖原文件。')
        else:
            with open(args.out, 'w') as f:
                json.dump(rec, f, ensure_ascii=False, indent=2)
            print(f'\n已写入 {args.out}')

        return 0 if ok else 1
    finally:
        odom.close()


if __name__ == '__main__':
    sys.exit(main())
