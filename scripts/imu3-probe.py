#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三源 ψ 复核探针：/livox/imu + 底盘 0xEF IMU 帧 + /Odometry，同进程同时间轴。

为什么需要它：ψ（底盘 +x 在世界系里的朝向）在仓库里有 162 / 172 / 180 三个值，且
只有单源孤证（`axis-probe.py` 只读 `/Odometry`）。判不出「测量噪声」还是「刚性装配
常量」就无法决定 ψ 能不能用于路径旋转变换。本探针把三源放同一条时间轴上，按
`docs/psi-3src-assertion.md` 的 A1–A7 在线判定并落原始 CSV。

硬约束（决定了本文件的结构）：
  * 底盘 IMU 帧（27 B，`0xEF` 头）与速度指令帧（30 B，`0xFF` 头）、回执帧
    （`0xAA` 4/5 B）**共用同一根 tty**；
  * 一条 tty 只能有一个读者 → 本进程必须**同时**发包与解包，且不经过
    `SerialChassis`（那是生产的独占读者，跑着它就别跑这个）。

用法：
    python3 scripts/imu3-probe.py --dry-run              # 只统计三源频率，不发帧
    python3 scripts/imu3-probe.py                        # 完整：静止自检 → x/y×3 → 手动转体
    python3 scripts/imu3-probe.py --repeats 1 --no-turn  # 快跑一遍（不做 A7）
    python3 scripts/imu3-probe.py --out /tmp/psi3 --stick 25

退出码：0 断言全过；1 有断言不过（本次测量无效，**不许改 ψ**）；
        2 环境/参数问题；3 前置不满足（串口被占、三源缺数据）。

⚠ 单位换算（两套，混了就错 9.8 倍或 57 倍）：
   底盘 IMU  acc = **G**（×9.80665 → m/s²），gyr = **deg/s**（×π/180 → rad/s）
   雷达 IMU  acc = m/s²，gyr = rad/s
"""

from __future__ import annotations

import argparse
import csv
import importlib.util
import json
import math
import os
import select
import statistics
import struct
import sys
import termios
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------- 协议常量
IMU_HEAD, IMU_TAIL, IMU_LEN = 0xEF, 0xFE, 27
ACK_HEAD, ACK_TAIL = 0xAA, 0xBB
CMD_HEAD, CMD_TAIL, CMD_LEN = 0xFF, 0xFE, 30

G_TO_MS2 = 9.80665
DEG_TO_RAD = math.pi / 180.0

# ---------------------------------------------------------------- 断言阈值
# 与 docs/psi-3src-assertion.md §2 一一对应，改这里等于改断言。
TH = {
    "static_odom_disp_m": 0.02,
    "static_yaw_drift_deg": 0.5,
    "static_bimu_gyr_dps": 0.5,
    "static_limu_acc_norm_ms2": (9.8 * 0.95, 9.8 * 1.05),
    "static_acc_g": (0.9, 1.1),          # 底盘 acc「恰有一轴 ≈ ±1.0 G」
    "rate_a_hz": 180.0,
    "rate_b_hz": 18.0,
    "rate_c_hz": 9.0,
    "b_ck_fail_ratio": 0.01,
    "orth_deg": 3.0,
    "jog_dyaw_c_deg": 3.0,
    "jog_int_gyr_b_deg": 2.0,
    "psi_spread_deg": 3.0,
    "psi_spread_abort_deg": 10.0,
    "a_vs_c_yaw_deg": 2.0,
    "jog_min_dist_m": 0.15,
    "acc_dir_vs_alpha_deg": 20.0,
    "z_ratio_tol": 0.10,
}


def _load(name: str, fn: str):
    spec = importlib.util.spec_from_file_location(name, os.path.join(HERE, fn))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def wrap180(a: float) -> float:
    return ((a + 180.0) % 360.0) - 180.0


def yaw_from_quat(qx, qy, qz, qw) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy),
                      1.0 - 2.0 * (qy * qy + qz * qz))


def median_of(rows, key, last: bool, n: int = 5):
    """取窗口末端（或起始）n 个样本的中位，压掉单帧噪声。"""
    chunk = rows[-n:] if last else rows[:n]
    return statistics.median(r[key] for r in chunk) if chunk else float("nan")


# ---------------------------------------------------------------- 上行解帧
class UplinkParser:
    """按首字节分帧：0xEF(27) / 0xAA(4|5) / 其它丢 1 字节。

    绝不「遇 0xFE 断帧」——数据区 24 字节原始 float，含 0xEF/0xFE 的概率约 17%
    （固件文档 §4.1），朴素断帧每 6 帧撕碎 1 帧。
    """

    def __init__(self) -> None:
        self.buf = bytearray()
        self.imu_ok = 0
        self.imu_bad = 0
        self.ack = 0
        self.ack_ck_fail = 0
        self.dropped = 0
        self.acks: list[dict] = []      # 回执帧原文（4B 初始化 / 5B 逐包回执）

    def feed(self, chunk: bytes):
        """喂原始字节，返回本次解出的 IMU 帧列表 [(t, ax,ay,az, gx,gy,gz)]。"""
        self.buf += chunk
        out = []
        while True:
            if not self.buf:
                return out
            head = self.buf[0]

            if head == IMU_HEAD:
                if len(self.buf) < IMU_LEN:
                    return out
                frame = bytes(self.buf[:IMU_LEN])
                csum = sum(frame[:25]) & 0xFF
                if frame[26] == IMU_TAIL and frame[25] == csum:
                    ax, ay, az, gx, gy, gz = struct.unpack("<6f", frame[1:25])
                    out.append((time.monotonic(), ax, ay, az, gx, gy, gz))
                    self.imu_ok += 1
                    del self.buf[:IMU_LEN]
                    continue
                # 校验/尾字节不对 → 丢 1 字节重同步
                self.imu_bad += 1
                del self.buf[:1]
                continue

            if head == ACK_HEAD:
                if len(self.buf) < 4:
                    return out
                if self.buf[3] == ACK_TAIL:          # 4 字节上电初始化帧
                    self.ack += 1
                    self.acks.append({"t": time.monotonic(), "kind": "init",
                                      "lo": -1, "hi": -1, "chk": -1, "ok": 1})
                    del self.buf[:4]
                    continue
                if len(self.buf) < 5:
                    return out
                if self.buf[4] == ACK_TAIL:          # 5 字节逐包回执 AA <lo> <hi> <chk> BB
                    lo, hi, chk = self.buf[1], self.buf[2], self.buf[3]
                    ok = 1 if ((lo + hi) & 0xFF) == chk else 0
                    self.ack += 1
                    if not ok:
                        self.ack_ck_fail += 1
                    self.acks.append({"t": time.monotonic(), "kind": "ack",
                                      "lo": lo, "hi": hi, "chk": chk, "ok": ok})
                    del self.buf[:5]
                    continue
                del self.buf[:1]
                continue

            # 0xFF（我们自己发的回声）或噪声
            self.dropped += 1
            del self.buf[:1]


# ---------------------------------------------------------------- 采集主循环
class Probe:
    def __init__(self, args) -> None:
        self.args = args
        self.jog = _load("chassis_jog", "chassis-jog.py")
        self.fd: int | None = None
        self.parser = UplinkParser()

        # 三源样本缓冲（t 用同一时钟：time.monotonic）
        self.A: list[dict] = []      # /livox/imu
        self.B: list[dict] = []      # 底盘 0xEF 帧
        self.C: list[dict] = []      # /Odometry
        self.CMD: list[dict] = []    # 实际写进串口的每一帧（从字节反解，不是"意图"）

        self.node = None
        self._executor = None       # 常驻 executor（后台线程跑）
        self._spin_thread: threading.Thread | None = None

        self.stop_frame = self.jog.build_frame(0.0, 0.0, 0.0)
        self.t_start = 0.0

    # ---------------- ROS
    def _init_ros(self) -> int:
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                                   HistoryPolicy)
            from sensor_msgs.msg import Imu
            from nav_msgs.msg import Odometry
        except Exception as exc:                       # noqa: BLE001
            print(f"✗ 起不来 rclpy：{exc}（先 source /opt/ros/humble/setup.bash）",
                  file=sys.stderr)
            return 2

        import rclpy as _rclpy
        self._rclpy = _rclpy
        _rclpy.init()
        self.node = Node("imu3_probe")
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)

        # 回调里直接落缓冲：采样率 = 发布率。
        # 旧写法是每拍调用一次 spin_once()，每次只执行 1 个回调 → 采样率被拍率
        # 卡死在 ~7 Hz（200 Hz 的 /livox/imu 实测只能拿到 6.7 Hz），
        # A2.1（A≥180 Hz）永远不可能通过，∫wz 还会 30:1 混叠。
        def on_imu(msg: Imu) -> None:
            self.A.append({
                "t": time.monotonic(),
                "wx": msg.angular_velocity.x, "wy": msg.angular_velocity.y,
                "wz": msg.angular_velocity.z,
                "ax": msg.linear_acceleration.x,
                "ay": msg.linear_acceleration.y,
                "az": msg.linear_acceleration.z,
            })

        def on_odom(msg: Odometry) -> None:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            self.C.append({
                "t": time.monotonic(), "x": p.x, "y": p.y,
                "yaw": math.degrees(yaw_from_quat(q.x, q.y, q.z, q.w)),
                "qx": q.x, "qy": q.y, "qz": q.z, "qw": q.w,
            })

        self.node.create_subscription(Imu, self.args.imu_topic, on_imu, qos)
        self.node.create_subscription(Odometry, self.args.odom_topic, on_odom, qos)

        # 常驻 executor + 后台线程：不在主循环里 spin，采样不受拍率限制
        from rclpy.executors import SingleThreadedExecutor
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._spin_thread = threading.Thread(
            target=self._executor.spin, name="imu3-spin", daemon=True)
        self._spin_thread.start()
        return 0

    def _drain_ros(self) -> None:
        """ROS 侧由后台线程收；主循环不再 spin（历史 bug 见 _init_ros 注释）。"""
        return

    # ---------------- 串口
    def _drain_serial(self) -> None:
        if self.fd is None:
            return
        while True:
            r, _, _ = select.select([self.fd], [], [], 0.0)
            if not r:
                return
            try:
                chunk = os.read(self.fd, 4096)
            except BlockingIOError:
                return
            except OSError:
                return
            if not chunk:
                return
            for (t, ax, ay, az, gx, gy, gz) in self.parser.feed(chunk):
                self.B.append({"t": t, "ax": ax, "ay": ay, "az": az,
                               "gx": gx, "gy": gy, "gz": gz})

    # ---------------- 单拍
    def pump(self, frame: bytes | None, secs: float, rate: float) -> None:
        dt = 1.0 / rate
        t_end = time.monotonic() + secs
        while time.monotonic() < t_end:
            if frame is not None and self.fd is not None:
                try:
                    os.write(self.fd, frame)
                    self._note_cmd(frame)      # 只在真发出去时记；失败不记
                except OSError:
                    pass
            self._drain_serial()
            self._drain_ros()
            time.sleep(dt)

    def _note_cmd(self, frame: bytes) -> None:
        """记录真正写进串口的那一帧：从字节反解摇杆量，不记"我以为发了什么"。"""
        try:
            x, y, z = struct.unpack("<3f", frame[1:13])
        except struct.error:
            return
        self.CMD.append({"t": time.monotonic(), "x": x, "y": y, "z": z,
                         "hex": frame.hex(" ").upper()})

    def brake(self, secs: float = 0.8) -> None:
        self.pump(self.stop_frame, secs, 20.0)

    # ---------------- 单轴 jog
    def jog_axis(self, axis: str, idx: int, keep: dict) -> dict:
        stick = self.args.stick
        frame = self.jog.build_frame(
            stick if axis == "x" else 0.0,
            stick if axis == "y" else 0.0,
            0.0)
        print(f"  ▶ 第 {idx} 次 单轴 +{axis} stick={stick:g}", flush=True)

        self.brake(0.5)                                  # 先停稳，取基线
        i0 = (len(self.A), len(self.B), len(self.C))
        t0 = time.monotonic()
        self.pump(frame, self.args.secs, self.args.rate)
        t1 = time.monotonic()
        self.brake(0.8)
        i1 = (len(self.A), len(self.B), len(self.C))

        seg_A = [r for r in self.A[i0[0]:i1[0]] if t0 <= r["t"] <= t1]
        seg_B = [r for r in self.B[i0[1]:i1[1]] if t0 <= r["t"] <= t1]
        seg_C = [r for r in self.C[i0[2]:i1[2]] if t0 <= r["t"] <= t1]

        # 位移：用 jog 窗口两端的窗口外样本（含刹车段）更稳
        pre_C = [r for r in self.C if t0 - 0.5 <= r["t"] < t0]
        post_C = [r for r in self.C if t1 < r["t"] <= t1 + 0.8]
        if not pre_C or not post_C:
            return {"axis": axis, "idx": idx, "ok": False,
                    "note": "odom 窗口内样本不足"}

        x0 = median_of(pre_C, "x", last=True, n=5)
        y0 = median_of(pre_C, "y", last=True, n=5)
        x1 = median_of(post_C, "x", last=True, n=5)
        y1 = median_of(post_C, "y", last=True, n=5)
        dx, dy = x1 - x0, y1 - y0
        dist = math.hypot(dx, dy)
        alpha = math.degrees(math.atan2(dy, dx))

        yaw0 = median_of(pre_C, "yaw", last=True, n=5)
        yaw1 = median_of(post_C, "yaw", last=True, n=5)
        d_yaw_c = wrap180(yaw1 - yaw0)

        # B：∫gyr_z（deg/s → deg）
        int_gyr_b = _trapz([r["t"] for r in seg_B], [r["gz"] for r in seg_B])
        # A：∫wz（rad/s → deg）
        int_yaw_a = _trapz([r["t"] for r in seg_A],
                           [r["wz"] for r in seg_A]) / DEG_TO_RAD

        # A：水平加速度方向（先减掉静止期估的重力）
        acc_dir_a = None
        g_hat = keep.get("g_hat")
        if g_hat and seg_A:
            hx = statistics.fmean(r["ax"] - g_hat[0] for r in seg_A)
            hy = statistics.fmean(r["ay"] - g_hat[1] for r in seg_A)
            if math.hypot(hx, hy) > 0.05:
                acc_dir_a = math.degrees(math.atan2(hy, hx))

        psi = wrap180(alpha - d_yaw_c)
        print(f"     位移 ({dx:+.3f},{dy:+.3f}) 长 {dist:.3f} m  α={alpha:+.1f}°  "
              f"Δyaw_C={d_yaw_c:+.1f}°  ∫gyr_B={int_gyr_b:+.1f}°  "
              f"∫wz_A={int_yaw_a:+.1f}°  ψ={psi:+.1f}°", flush=True)

        return {"axis": axis, "idx": idx, "ok": True, "dx": dx, "dy": dy,
                "dist": dist, "alpha": alpha, "d_yaw_c": d_yaw_c,
                "int_gyr_b": int_gyr_b, "int_yaw_a": int_yaw_a,
                "acc_dir_a": acc_dir_a, "psi": psi}

    # ---------------- 手动转体（验 A7：两个 IMU 的 z 轴符号）
    def manual_turn(self) -> dict | None:
        if self.args.no_turn:
            return None
        print("\n▶ 手动转体：请用手把车绕 z 轴转约 30°（不用串口，5 s 内完成）",
              flush=True)
        i0 = (len(self.A), len(self.B))
        self.pump(self.stop_frame, self.args.turn_secs, 20.0)
        i1 = (len(self.A), len(self.B))
        seg_A, seg_B = self.A[i0[0]:i1[0]], self.B[i0[1]:i1[1]]
        int_a = _trapz([r["t"] for r in seg_A], [r["wz"] for r in seg_A]) / DEG_TO_RAD
        int_b = _trapz([r["t"] for r in seg_B], [r["gz"] for r in seg_B])
        same_sign = (int_a * int_b) >= 0
        ratio = abs(int_b) / abs(int_a) if abs(int_a) > 1e-6 else float("nan")
        print(f"     ∫wz_A={int_a:+.1f}°  ∫gyr_B={int_b:+.1f}°  "
              f"符号{'一致' if same_sign else '相反'}  量级比 {ratio:.3f}", flush=True)
        return {"int_a": int_a, "int_b": int_b,
                "same_sign": same_sign, "ratio": ratio}


def _trapz(ts: list[float], vs: list[float]) -> float:
    if len(ts) < 2:
        return 0.0
    s = 0.0
    for i in range(1, len(ts)):
        dt = ts[i] - ts[i - 1]
        if dt <= 0 or dt > 1.0:            # 断档不积分
            continue
        s += 0.5 * (vs[i] + vs[i - 1]) * dt
    return s


def main() -> int:
    ap = argparse.ArgumentParser(description="三源 ψ 复核探针（雷达IMU + 底盘IMU + FAST_LIO）")
    ap.add_argument("--device", default="/dev/ttyUSB0")
    ap.add_argument("--imu-topic", default="/livox/imu")
    ap.add_argument("--odom-topic", default="/Odometry")
    ap.add_argument("--stick", type=float, default=25.0, help="单轴摇杆量（默认 25≈0.15 m/s）")
    ap.add_argument("--secs", type=float, default=1.5, help="每轴保持秒数")
    ap.add_argument("--rate", type=float, default=20.0, help="发帧频率 Hz")
    ap.add_argument("--repeats", type=int, default=3, help="x/y 各跑几次（默认 3）")
    ap.add_argument("--static-secs", type=float, default=5.0, help="静止自检时长")
    ap.add_argument("--ready-secs", type=float, default=6.0,
                    help="三源就绪等待秒数（等不到就 exit 3，一帧 jog 都不发）")
    ap.add_argument("--turn-secs", type=float, default=5.0, help="手动转体窗口")
    ap.add_argument("--no-turn", action="store_true", help="跳过手动转体（A7 记 SKIP）")
    ap.add_argument("--dry-run", action="store_true", help="不发帧，只统计三源频率")
    ap.add_argument("--out", default=None, help="输出目录（默认 /tmp/psi3-<时间戳>）")
    ap.add_argument("--allow-full", action="store_true", help="允许 stick > 60")
    args = ap.parse_args()

    if args.stick > 60.0 and not args.allow_full:
        print(f"✗ stick={args.stick} 超过安全上限 60，要跑加 --allow-full", file=sys.stderr)
        return 2
    if args.repeats < 1:
        print("✗ --repeats 至少 1", file=sys.stderr)
        return 2

    out = args.out or time.strftime("/tmp/psi3-%Y%m%d-%H%M%S")
    os.makedirs(out, exist_ok=True)

    probe = Probe(args)
    rc = probe._init_ros()
    if rc:
        return rc

    # 串口可用性（dry-run 不开）
    if not args.dry_run:
        if not os.path.exists(args.device):
            print(f"✗ 没有 {args.device}（底盘没接？）", file=sys.stderr)
            _shutdown_ros(probe)
            return 3
        if _port_busy(args.device):
            print(f"✗ {args.device} 被占用：{_port_busy(args.device)}", file=sys.stderr)
            print("  一条 tty 只能一个读者；先停掉 Gps_node / path-follow / axis-probe",
                  file=sys.stderr)
            _shutdown_ros(probe)
            return 3
        probe.fd = probe.jog.open_port(args.device, termios.B115200)
        probe.jog.build_frame(0.0, 0.0, 0.0)   # 预热一次编码

    print(f"三源：A={args.imu_topic}  B={args.device}@115200 (0xEF/27B)  C={args.odom_topic}")
    print(f"输出目录：{out}")

    keep: dict = {}
    results: list[dict] = []
    turn = None
    a1: dict = {}
    probe.t_start = time.monotonic()
    try:

        # ---- 就绪门禁：三源各出过样本才允许发帧（副作用之前退出）
        print(f"\n▶ 就绪门禁：等三源出数（最多 {args.ready_secs:g} s）")
        deadline = time.monotonic() + args.ready_secs
        while time.monotonic() < deadline:
            probe._drain_serial()          # B 靠读串口；不发任何帧
            if probe.A and probe.B and probe.C:
                break
            time.sleep(0.05)
        miss = []
        if not probe.A: miss.append(f"A({args.imu_topic})")
        if not probe.B: miss.append(f"B({args.device} 的 0xEF 帧)")
        if not probe.C: miss.append(f"C({args.odom_topic})")
        if miss:
            print(f"  ✗ 缺数据源：{', '.join(miss)} —— 不跑，一帧 jog 都不发", file=sys.stderr)
            print("     A 缺 → ros2 launch livox_ros_driver2 msg_MID360_launch.py", file=sys.stderr)
            print("     C 缺 → ros2 launch fast_lio mapping.launch.py \\", file=sys.stderr)
            print("             config_path:=$HOME/projects/projects/gps_ws/config config_file:=fastlio_mid360.yaml", file=sys.stderr)
            print("     B 缺 → 485 陀螺仪没回数据 / huart10 一直忙；"
                  "看固件 imu_tx_ok_cnt 与 imu_tx_drop_cnt", file=sys.stderr)
            _shutdown_ros(probe)
            return 3
        print(f"  ✓ A={len(probe.A)} B={len(probe.B)} C={len(probe.C)} 个样本")

        if args.dry_run:
            print(f"\n▶ dry-run：{args.static_secs:g} s 内只统计三源频率（不发帧）")
            probe.pump(None, args.static_secs, 20.0)
            dur = args.static_secs
            print(f"  A={len(probe.A)/dur:6.1f} Hz  B={len(probe.B)/dur:6.1f} Hz  "
                  f" C={len(probe.C)/dur:6.1f} Hz   B坏帧={probe.parser.imu_bad} "
                  f"回执={probe.parser.ack}")
            _shutdown_ros(probe)
            return 0 if min(len(probe.A), len(probe.B), len(probe.C)) > 0 else 3

        # ---- A1 静止自检
        print(f"\n▶ A1 静止自检 {args.static_secs:g} s（车必须静止）")
        probe.brake(0.5)
        i0 = (len(probe.A), len(probe.B), len(probe.C))
        probe.pump(probe.stop_frame, args.static_secs, args.rate)
        i1 = (len(probe.A), len(probe.B), len(probe.C))
        sA, sB, sC = probe.A[i0[0]:i1[0]], probe.B[i0[1]:i1[1]], probe.C[i0[2]:i1[2]]

        if sA:
            keep["g_hat"] = (statistics.fmean(r["ax"] for r in sA),
                             statistics.fmean(r["ay"] for r in sA),
                             statistics.fmean(r["az"] for r in sA))
        disp = (math.hypot(sC[-1]["x"] - sC[0]["x"], sC[-1]["y"] - sC[0]["y"])
                if len(sC) >= 2 else float("inf"))
        drift = (wrap180(sC[-1]["yaw"] - sC[0]["yaw"]) if len(sC) >= 2 else float("inf"))
        gyr_b_max = max((max(abs(r["gx"]), abs(r["gy"]), abs(r["gz"])) for r in sB),
                        default=float("inf"))
        acc_b = [statistics.fmean(r["k"] for r in sB) for k in ("ax", "ay", "az")] if sB else []
        acc_b_peak = max((abs(v) for v in acc_b), default=float("nan"))
        acc_norm_a = (math.sqrt(sum(v * v for v in keep["g_hat"])) if "g_hat" in keep
                      else float("nan"))

        a1 = {
            "odom_disp_m": disp, "yaw_drift_deg": drift,
            "b_gyr_max_dps": gyr_b_max, "b_acc_g": acc_b, "b_acc_peak_g": acc_b_peak,
            "a_acc_norm_ms2": acc_norm_a,
        }
        lo, hi = TH["static_limu_acc_norm_ms2"]
        print(f"     C 位移 {disp*100:.2f} cm / yaw 漂移 {drift:+.2f}°")
        print(f"     B |gyr|max {gyr_b_max:.3f} deg/s  acc(ax,ay,az)="
              f"[{', '.join(f'{v:+.3f}' for v in acc_b)}] G  峰值 |acc|={acc_b_peak:.3f} G")
        print(f"     A |acc| {acc_norm_a:.2f} m/s²（期望 {lo:.1f}~{hi:.1f}）")

        # ---- 主测量：x/y × repeats
        for idx in range(1, args.repeats + 1):
            print(f"\n▶ 第 {idx}/{args.repeats} 轮")
            for axis in ("x", "y"):
                results.append(probe.jog_axis(axis, idx, keep))

        # ---- A7 手动转体
        turn = probe.manual_turn()
    finally:
        # 无论如何都补发停车帧
        if probe.fd is not None:
            try:
                for _ in range(20):
                    os.write(probe.fd, probe.stop_frame)
                    time.sleep(0.02)
            except OSError:
                pass
            os.close(probe.fd)
            probe.fd = None

    # ---------------------------------------------------------------- 落盘
    _write_csv(os.path.join(out, "A_livox_imu.csv"),
               ["t", "wx", "wy", "wz", "ax", "ay", "az"], probe.A)
    _write_csv(os.path.join(out, "B_chassis_imu.csv"),
               ["t", "gx", "gy", "gz", "ax", "ay", "az"], probe.B)
    _write_csv(os.path.join(out, "C_odom.csv"),
               ["t", "x", "y", "yaw", "qx", "qy", "qz", "qw"], probe.C)
    # 下行指令：判定异常时用来回答"是不是我发错了"
    _write_csv(os.path.join(out, "cmd.csv"),
               ["t", "x", "y", "z", "hex"], probe.CMD)
    # 上行回执：用来核"底盘收帧数 = 我发帧数"
    _write_csv(os.path.join(out, "ack.csv"),
               ["t", "kind", "lo", "hi", "chk", "ok"], probe.parser.acks)
    print(f"\n下行 {len(probe.CMD)} 帧 → cmd.csv；"
          f"上行回执 {probe.parser.ack} 帧（校验失败 {probe.parser.ack_ck_fail}）→ ack.csv")

    # ---------------------------------------------------------------- 判定
    print("\n=== 断言判定（docs/psi-3src-assertion.md）===")
    verdicts: list[tuple[str, str, str]] = []      # (ID, PASS/FAIL/SKIP, 说明)
    wall = max(time.monotonic() - probe.t_start, 1e-6)
    rate_a = len(probe.A) / wall
    rate_c = len(probe.C) / wall
    rate_b = len(probe.B) / wall
    b_total = probe.parser.imu_ok + probe.parser.imu_bad
    b_fail = (probe.parser.imu_bad / b_total) if b_total else 0.0

    def chk(cid: str, ok: bool, msg: str) -> None:
        verdicts.append((cid, "PASS" if ok else "FAIL", msg))

    lo, hi = TH["static_limu_acc_norm_ms2"]
    chk("A1.1", a1.get("odom_disp_m", 9e9) < TH["static_odom_disp_m"]
        and abs(a1.get("yaw_drift_deg", 9e9)) < TH["static_yaw_drift_deg"],
        f"位移 {a1.get('odom_disp_m', float('nan'))*100:.2f} cm / "
        f"yaw 漂移 {a1.get('yaw_drift_deg', float('nan')):+.2f}°")
    chk("A1.2", a1.get("b_gyr_max_dps", 9e9) < TH["static_bimu_gyr_dps"]
        and TH["static_acc_g"][0] <= a1.get("b_acc_peak_g", float("nan")) <= TH["static_acc_g"][1],
        f"B |gyr|max {a1.get('b_gyr_max_dps', float('nan')):.3f} deg/s / "
        f"acc 峰值 {a1.get('b_acc_peak_g', float('nan')):.3f} G")
    chk("A1.3", lo <= a1.get("a_acc_norm_ms2", float("nan")) <= hi,
        f"A |acc| {a1.get('a_acc_norm_ms2', float('nan')):.2f} m/s²")

    chk("A2.1", rate_a >= TH["rate_a_hz"] and rate_b >= TH["rate_b_hz"]
        and rate_c >= TH["rate_c_hz"],
        f"A {rate_a:.0f} / B {rate_b:.0f} / C {rate_c:.0f} Hz")
    chk("A2.2", b_fail < TH["b_ck_fail_ratio"],
        f"B 校验失败率 {b_fail*100:.2f}%（{probe.parser.imu_bad}/{b_total}），"
        f"回执帧 {probe.parser.ack}")

    good = [r for r in results if r.get("ok")]
    if good:
        chk("A3.2", all(abs(r["d_yaw_c"]) < TH["jog_dyaw_c_deg"] for r in good),
            "Δyaw_C 最大 " + f"{max(abs(r['d_yaw_c']) for r in good):+.2f}°")
        chk("A3.3", all(abs(r["int_gyr_b"]) < TH["jog_int_gyr_b_deg"] for r in good),
            "∫gyr_B 最大 " + f"{max(abs(r['int_gyr_b']) for r in good):+.1f}°")
        adirs = [r for r in good if r.get("acc_dir_a") is not None]
        if adirs:
            worst = max(abs(wrap180(r["acc_dir_a"] - r["alpha"])) for r in adirs)
            chk("A3.1", worst < TH["acc_dir_vs_alpha_deg"],
                f"A 加速度方向 vs α_C 最大差 {worst:.1f}°（{len(adirs)}/{len(good)} 次可比）")
        else:
            verdicts.append(("A3.1", "SKIP", "水平加速度过小，无法定方向"))

        last = [r for r in good if r["idx"] == max(g["idx"] for g in good)]
        ax = next((r for r in last if r["axis"] == "x"), None)
        ay = next((r for r in last if r["axis"] == "y"), None)
        if ax and ay:
            diff = wrap180(ay["alpha"] - ax["alpha"])
            chk("A4", abs(abs(diff) - 90.0) < TH["orth_deg"],
                f"α_y−α_x = {diff:+.1f}°（理想 ±90°）")
            chk("A4.2", ax["dist"] >= TH["jog_min_dist_m"]
                and ay["dist"] >= TH["jog_min_dist_m"],
                f"位移长度 {ax['dist']:.3f} / {ay['dist']:.3f} m")

        psis = [r["psi"] for r in good]
        if len(psis) >= 3:
            spread = max(psis) - min(psis)
            chk("A5.1", spread <= TH["psi_spread_deg"],
                f"ψ {min(psis):+.1f}~{max(psis):+.1f}°（离散 {spread:.1f}°，"
                f"n={len(psis)}，中位 {statistics.median(psis):+.1f}°）")
        else:
            verdicts.append(("A5.1", "SKIP", f"有效 jog 只有 {len(psis)} 次，需 ≥3"))

        ya = [abs(wrap180(r["int_yaw_a"] - r["d_yaw_c"])) for r in good]
        chk("A6.1", max(ya) < TH["a_vs_c_yaw_deg"],
            "雷达 IMU 积分 vs C 的 yaw 最大差 " + f"{max(ya):.1f}°")
    else:
        for cid in ("A3.1", "A3.2", "A3.3", "A4", "A4.2", "A5.1", "A6.1"):
            verdicts.append((cid, "FAIL", "没有有效的 jog 结果"))

    if turn is None:
        verdicts.append(("A7.1", "SKIP", "--no-turn"))
    else:
        chk("A7.1", turn["same_sign"]
            and abs(turn["ratio"] - 1.0) <= TH["z_ratio_tol"],
            f"∫wz_A {turn['int_a']:+.1f}° / ∫gyr_B {turn['int_b']:+.1f}°，"
            f"比值 {turn['ratio']:.3f}")

    for cid, st, msg in verdicts:
        mark = {"PASS": "✓", "FAIL": "✗", "SKIP": "–"}[st]
        print(f"  {mark} {cid:6s} {st:4s}  {msg}")

    n_fail = sum(1 for _, st, _ in verdicts if st == "FAIL")
    psi_med = (statistics.median([r["psi"] for r in good]) if good else None)
    print(f"\n结论：{'全部通过' if n_fail == 0 else f'{n_fail} 条不通过 → 本次测量无效'}")
    if psi_med is not None:
        print(f"ψ 中位值 = {psi_med:+.1f}°（未通过前**不得**写死、不得用于路径旋转）")

    _write_json(os.path.join(out, "run.json"), {
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "device": args.device, "topics": {"A": args.imu_topic, "C": args.odom_topic},
        "stick": args.stick, "secs": args.secs, "repeats": args.repeats,
        "static": a1, "rates_hz": {"A": rate_a, "B": rate_b, "C": rate_c},
        "b_checksum_fail_ratio": b_fail, "b_ack_frames": probe.parser.ack,
        "cmd_frames": len(probe.CMD), "ack_ck_fail": probe.parser.ack_ck_fail,
        "ack_per_cmd": (probe.parser.ack / len(probe.CMD)) if probe.CMD else None,
        "jogs": results, "manual_turn": turn,
        "verdicts": [{"id": c, "verdict": s, "detail": m} for c, s, m in verdicts],
        "psi_median_deg": psi_med,
        "note": "A=livos IMU B=底盘0xEF帧 C=FAST_LIO；t 全部为 time.monotonic 到达时刻；"
                "cmd.hex 是真正写进串口的字节",
    })
    print(f"\n落盘：{out}/ (A_livox_imu.csv, B_chassis_imu.csv, C_odom.csv, "
          f"cmd.csv, ack.csv, run.json)")
    print("提醒：把该目录复制到 /home/w/projects/projects/tmp_data/gps_runs/ 后再清理 /tmp")

    _shutdown_ros(probe)
    return 0 if n_fail == 0 else 1


def _port_busy(dev: str) -> str:
    """返回占用该 tty 的 pid 列表（空串=空闲）。只用 /proc，不调 fuser。"""
    try:
        real = os.path.realpath(dev)
    except OSError:
        return ""
    hits = []
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            for fd in os.listdir(f"/proc/{pid}/fd"):
                try:
                    if os.path.realpath(f"/proc/{pid}/fd/{fd}") == real:
                        hits.append(pid)
                        break
                except OSError:
                    continue
        except OSError:
            continue
    return ",".join(sorted(set(hits)))


def _shutdown_ros(probe) -> None:
    """任何提前 return 前都要调：先停 spin 线程，再销毁节点，否则进程退出时 abort。"""
    if probe is None or probe.node is None:
        return
    if probe._executor is not None:
        try:
            probe._executor.shutdown(timeout_sec=1.0)
        except TypeError:
            try:
                probe._executor.shutdown()
            except Exception:                          # noqa: BLE001
                pass
        except Exception:                              # noqa: BLE001
            pass
        probe._executor = None
    if probe._spin_thread is not None:
        probe._spin_thread.join(timeout=2.0)
        probe._spin_thread = None
    try:
        probe.node.destroy_node()
    except Exception:                                  # noqa: BLE001
        pass
    try:
        probe._rclpy.shutdown()
    except Exception:                                  # noqa: BLE001
        pass


def _write_csv(path: str, fields: list[str], rows: list[dict]) -> None:
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow(r)


def _write_json(path: str, obj) -> None:
    with open(path, "w", encoding="utf-8") as f:
        json.dump(obj, f, ensure_ascii=False, indent=2)


if __name__ == "__main__":
    sys.exit(main())
