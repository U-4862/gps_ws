#!/usr/bin/env python3
"""
Xbox 手柄 → 底盘串口 直控节点

和 teleop_xbox.launch.py 的区别：
  teleop_twist_joy 只发 /cmd_vel，本项目里没有任何节点把它变成串口帧，
  所以那条链路是断的。这个脚本直接发 30 字节 chassis 帧，能真正开车。

映射（与 AGENTS.md 记录的实测轴序一致）：
    /joy axes    0=LX 1=LY 2=LT 3=RX 4=RY 5=RT 6=DPAD_X 7=DPAD_Y
    /joy buttons 0=A 1=B 2=X 3=Y 4=LB 5=RB 6=VIEW 7=MENU 8=L3 9=R3 10=GUIDE

    左摇杆  LX/LY  → 底盘 x/y（摇杆量 ±max_stick）
    右摇杆  RX     → 底盘 z（转向）
    RT 扳机        → 临时提速（×1.8）
    A 键           → 使能/解除（默认未使能，必须按一下 A 才动）
    B 键           → 立即停车并解除使能
    Ctrl-C         → 停车退出

安全设计：
  · 默认 --live 关，只打印不发帧
  · 未使能时永远发 0
  · 手柄失联 >0.5 s 自动停车
  · 退出/异常都会补发停车帧
  · 摇杆量做斜率限制，避免一推到底导致车体冲击

用法：
    python3 examples/xbox_joy_demo/xbox_drive.py                 # 只看不发
    python3 examples/xbox_joy_demo/xbox_drive.py --live          # 真发
    python3 examples/xbox_joy_demo/xbox_drive.py --live --port /dev/ttyUSB0 --max-stick 60
"""

import argparse
import struct
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

# ---------------------------------------------------------------------------
# 协议常量（30 字节定长帧）
# ---------------------------------------------------------------------------
HEAD = 0xFF
TAIL = 0xFE
FRAME_LEN = 30

# 轴/键索引（实机实测，见 AGENTS.md）
AX = {"LX": 0, "LY": 1, "LT": 2, "RX": 3, "RY": 4, "RT": 5, "DPAD_X": 6, "DPAD_Y": 7}
BT = {"A": 0, "B": 1, "X": 2, "Y": 3, "LB": 4, "RB": 5,
      "VIEW": 6, "MENU": 7, "L3": 8, "R3": 9, "GUIDE": 10}

# 实机测试这两个方向都需要取反
SIGN_X = -1.0
SIGN_Y = -1.0


def build_frame(x: float, y: float, z: float) -> bytes:
    """打包 30 字节 chassis 帧：[0]=0xFF, [1..12]=x/y/z, [28]=校验和, [29]=0xFE"""
    f = bytearray(FRAME_LEN)
    f[0] = HEAD
    f[1:5] = struct.pack("<f", x)
    f[5:9] = struct.pack("<f", y)
    f[9:13] = struct.pack("<f", z)
    # [13..27] 三个 mm 字段与三个 flag 全部保持 0
    f[28] = sum(f[1:28]) & 0xFF
    f[29] = TAIL
    return bytes(f)


def apply_deadzone(v: float, dz: float) -> float:
    """死区内归零，死区外线性重映射到 [0,1]，避免跨过死区时跳变"""
    if abs(v) <= dz:
        return 0.0
    return (v - dz * (1.0 if v > 0 else -1.0)) / (1.0 - dz)


def ramp(cur: float, target: float, max_delta: float) -> float:
    """斜率限制：单帧内最多变化 max_delta"""
    d = target - cur
    if d > max_delta:
        return cur + max_delta
    if d < -max_delta:
        return cur - max_delta
    return target


class XboxDrive(Node):
    def __init__(self, args):
        super().__init__("xbox_drive")
        self.args = args

        self.axes = [0.0] * 8
        self.buttons = [0] * 11
        self.last_rx_ns = 0
        self.joy_ok = False

        self.enabled = False
        self.x = self.y = self.z = 0.0          # 当前已下发的摇杆量（斜坡用）
        self.serial = None
        self.frame_count = 0
        self._last_btn_a = 0
        self._last_btn_b = 0

        if args.live:
            try:
                import serial
            except ImportError:
                sys.stderr.write("需要 pyserial：pip install pyserial\n")
                raise SystemExit(1)
            self.serial = serial.Serial(args.port, 115200, timeout=0.02, write_timeout=0.05)
            self.get_logger().info(f"串口已打开 {args.port} @115200")

        self.create_subscription(Joy, "/joy", self.on_joy, 10)
        self.timer = self.create_timer(1.0 / args.hz, self.on_timer)

        mode = "LIVE（会真的动车）" if args.live else "DRY-RUN（只打印）"
        self.get_logger().info(
            f"{mode} | 最大摇杆量 {args.max_stick} | 死区 {args.deadzone} | "
            f"按 A 使能，B 停车"
        )

    # ---- 回调 ----

    def on_joy(self, msg: Joy):
        self.axes = list(msg.axes) + [0.0] * (8 - len(msg.axes))
        self.buttons = list(msg.buttons) + [0] * (11 - len(msg.buttons))
        self.last_rx_ns = time.monotonic_ns()
        self.joy_ok = True

        # A 键：上升沿切换使能
        a = self.buttons[BT["A"]]
        if a and not self._last_btn_a:
            self.enabled = not self.enabled
            self.get_logger().info("使能 ON" if self.enabled else "使能 OFF")
            if not self.enabled:
                self.stop_now()
        self._last_btn_a = a

        # B 键：上升沿强制停车
        b = self.buttons[BT["B"]]
        if b and not self._last_btn_b:
            self.enabled = False
            self.stop_now()
            self.get_logger().warn("B 键 → 停车并解除使能")
        self._last_btn_b = b

    def on_timer(self):
        # 1) 失联保护
        stale = (time.monotonic_ns() - self.last_rx_ns) > 500_000_000
        if stale or not self.joy_ok:
            if self.enabled:
                self.get_logger().warn("手柄失联 >0.5s → 停车")
                self.enabled = False
            self.stop_now()
            return

        if not self.enabled:
            self.stop_now()
            return

        # 2) 摇杆 → 目标摇杆量
        maxs = self.args.max_stick
        lx = apply_deadzone(self.axes[AX["LX"]], self.args.deadzone) * SIGN_X
        ly = apply_deadzone(self.axes[AX["LY"]], self.args.deadzone) * SIGN_Y
        rx = apply_deadzone(self.axes[AX["RX"]], self.args.deadzone) * SIGN_X

        # RT 扳机临时提速。**本机实测：扳机静止值是 +1.0，按到底才是 -1.0**
        # （xpadneo + joy_node 的 Gas/Brake 轴是反的，别照搬常见的 -1→+1 写法）
        rt = (1.0 - self.axes[AX["RT"]]) * 0.5
        boost = 1.0 + 0.8 * max(0.0, min(1.0, rt))

        tx = lx * maxs * boost
        ty = ly * maxs * boost
        tz = rx * maxs * boost

        # 3) 斜率限制（按 Hz 折算每帧允许的增量）
        step = self.args.ramp / self.args.hz
        self.x = ramp(self.x, tx, step)
        self.y = ramp(self.y, ty, step)
        self.z = ramp(self.z, tz, step)

        self.send(self.x, self.y, self.z)

    # ---- 输出 ----

    def send(self, x: float, y: float, z: float):
        frame = build_frame(x, y, z)
        self.frame_count += 1

        if self.serial is not None:
            try:
                self.serial.write(frame)
            except Exception as e:                      # noqa: BLE001
                self.get_logger().error(f"串口写失败：{e}")
                self.enabled = False
                return

        # 每 10 帧刷一次；终端里原地刷，被重定向时每 20 帧打一行
        if self.frame_count % 10 == 1:
            tag = "ON " if self.enabled else "off"
            extra = "" if self.args.live else "  (dry-run)"
            line = f"[{tag}] x={x:+7.2f} y={y:+7.2f} z={z:+7.2f}{extra}"
            if sys.stdout.isatty():
                sys.stdout.write("\r" + line + "   ")
            elif self.frame_count % 20 == 1:
                sys.stdout.write(line + "\n")
            sys.stdout.flush()

    def stop_now(self):
        self.x = self.y = self.z = 0.0
        self.send(0.0, 0.0, 0.0)

    def shutdown(self):
        """退出前补几帧停车，并关串口"""
        if self.serial is None:
            return
        for _ in range(3):
            try:
                self.serial.write(build_frame(0.0, 0.0, 0.0))
            except Exception:                            # noqa: BLE001
                break
        try:
            self.serial.close()
        except Exception:                                # noqa: BLE001
            pass


def main():
    ap = argparse.ArgumentParser(description="Xbox 手柄直控底盘（30 字节串口帧）")
    ap.add_argument("--live", action="store_true", help="真的发串口帧；不加只打印")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--hz", type=float, default=20.0, help="下发频率，默认 20Hz（协议建议 50ms）")
    ap.add_argument("--max-stick", type=float, default=60.0,
                    help="摇杆推到底对应的摇杆量（满量程 ±150），默认 60")
    ap.add_argument("--deadzone", type=float, default=0.12, help="摇杆死区，默认 0.12")
    ap.add_argument("--ramp", type=float, default=300.0,
                    help="摇杆量斜率上限（单位/秒），默认 300")
    args = ap.parse_args()

    rclpy.init()
    node = XboxDrive(args)
    interrupted = False
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):              # noqa: BLE001
        interrupted = True
    finally:
        # 先补停车帧（不经过 ROS），再拆节点；顺序反了会对已失效的 context 发日志
        try:
            node.x = node.y = node.z = 0.0
            node.send(0.0, 0.0, 0.0)
            node.shutdown()
        except Exception:                                # noqa: BLE001
            pass
        print(f"\n退出{'（被打断）' if interrupted else ''}，共发 {node.frame_count} 帧")
        try:
            node.destroy_node()
        except Exception:                                # noqa: BLE001
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
