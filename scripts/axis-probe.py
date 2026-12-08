#!/usr/bin/env python3
"""底盘轴 ↔ FAST_LIO 世界系 的实测标定（30 字节 radar_msg + /odom_map）。

为什么要它：导航层算的是**世界系**速度，`chassis_protocol::make_world_velocity_msg()`
要按底盘与世界系之间的夹角 `delta` 旋转一次。`delta` 错了（或默认 0 但激光/IMU
装歪了），车就会朝反方向走：横向误差越走越大 → `Gps_node.cpp` 把摇杆量 ×0.3 →
落到死区以下 → 车停住不动。所以先量出「底盘 +x / +y 在世界系里的方向」。

做法：每个轴单独发一次 25 stick（≈0.15 m/s，实测工作点），用 /odom_map 的前后位置差
算位移方向；再和世界系 +x 的夹角就是这一轴的偏角。

用法：
    python3 scripts/axis-probe.py                     # 标定 x 和 y，车会各走约 0.2 m
    python3 scripts/axis-probe.py --axes x            # 只标 x
    python3 scripts/axis-probe.py --stick 20 --secs 1.0 --dry-run
需要：串口空闲、/odom_map 有发布者、车前留 0.5 m 净空。
"""
import argparse
import importlib.util
import math
import os
import sys
import termios
import time

HERE = os.path.dirname(os.path.abspath(__file__))


def _load_jog():
    spec = importlib.util.spec_from_file_location("chassis_jog", os.path.join(HERE, "chassis-jog.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def main() -> int:
    ap = argparse.ArgumentParser(description="底盘轴 ↔ 世界系方向标定")
    ap.add_argument("--device", default="/dev/ttyUSB0")
    ap.add_argument("--axis-topic", default="/odom_map")
    ap.add_argument("--axes", default="x,y")
    ap.add_argument("--stick", type=float, default=25.0, help="单轴摇杆量（默认 25 ≈ 0.15 m/s）")
    ap.add_argument("--secs", type=float, default=1.5, help="每轴保持秒数")
    ap.add_argument("--rate", type=float, default=20.0)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    jog = _load_jog()
    axes_plan = [(a.strip(), args.stick, args.secs)
                 for a in args.axes.split(",") if a.strip()]

    if args.dry_run:
        for a, s, d in axes_plan:
            frame = jog.build_frame(
                s if a == "x" else 0.0, s if a == "y" else 0.0, s if a == "z" else 0.0)
            print(f"axis={a} stick={s:g} hold={d}s  {frame.hex(' ').upper()}")
        print("(dry-run，没有写串口)")
        return 0

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from nav_msgs.msg import Odometry
    except Exception as exc:                      # noqa: BLE001
        print(f"需要 ROS 2 Python：{exc}", file=sys.stderr)
        return 2

    plan = axes_plan

    rclpy.init()
    node = Node("axis_probe")
    holder = {"pose": None}
    qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST)

    def cb(msg: "Odometry") -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        holder["pose"] = (p.x, p.y)
        holder["yaw"] = yaw

    node.create_subscription(Odometry, args.axis_topic, cb, qos)
    print(f"等 {args.axis_topic} 的第一帧…", flush=True)
    t_end = time.monotonic() + 8.0
    while holder["pose"] is None and time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if holder["pose"] is None:
        print(f"✗ {args.axis_topic} 8 s 内没有数据（上游没起？）", file=sys.stderr)
        node.destroy_node(); rclpy.shutdown()
        return 2

    if not os.path.exists(args.device):
        print(f"✗ {args.device} 不存在", file=sys.stderr)
        node.destroy_node(); rclpy.shutdown()
        return 2

    fd = jog.open_port(args.device, termios.B115200)
    stop = jog.build_frame(0.0, 0.0, 0.0)
    dt = 1.0 / args.rate
    results = {}

    def spin_for(sec: float, frame: bytes) -> None:
        end = time.monotonic() + sec
        while time.monotonic() < end:
            os.write(fd, frame)
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(dt)

    def hold(stop_sec: float) -> None:
        end = time.monotonic() + stop_sec
        while time.monotonic() < end:
            os.write(fd, stop)
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(dt)

    try:
        hold(0.8)
        for axis, stick, secs in plan:
            p0 = holder["pose"]
            yaw0 = holder.get("yaw", 0.0)
            frame = jog.build_frame(
                stick if axis == "x" else 0.0,
                stick if axis == "y" else 0.0,
                stick if axis == "z" else 0.0)
            print(f"▶ 单轴 +{axis} stick={stick:g}  {frame.hex(' ').upper()}", flush=True)
            spin_for(secs, frame)
            hold(0.8)
            p1 = holder["pose"]
            yaw1 = holder.get("yaw", 0.0)
            d_yaw = math.degrees(yaw1 - yaw0)
            dx, dy = p1[0] - p0[0], p1[1] - p0[1]
            dist = math.hypot(dx, dy)
            ang = math.degrees(math.atan2(dy, dx))
            results[axis] = (dx, dy, dist, ang, d_yaw)
            print(f"  位移 Δ=({dx:+.3f}, {dy:+.3f})  长度 {dist:.3f} m  世界系方向 {ang:+.1f}°"
                  f"  机头变化 {d_yaw:+.1f}°", flush=True)
    finally:
        for _ in range(20):
            os.write(fd, stop)
            time.sleep(0.02)
        os.close(fd)
        node.destroy_node()
        rclpy.shutdown()

    print("\n=== 结论 ===")
    for axis, (dx, dy, dist, ang, _) in results.items():
        if dist < 0.02:
            print(f"底盘 +{axis}: 位移 {dist*100:.0f} cm —— 几乎没动（摇杆小于死区？车身卡住？）")
            continue
        print(f"底盘 +{axis} → 世界系 {ang:+.1f}°（走了 {dist:.3f} m）")
    if "x" in results and "y" in results and results["x"][2] > 0.02 and results["y"][2] > 0.02:
        ax = results["x"][3]
        ay = results["y"][3]
        print(f"推断：底盘 +x 与世界 +x 夹角 {ax:+.1f}°，+y 夹角 {ay:+.1f}°"
              f"（两者差 {((ay - ax + 180) % 360) - 180:+.1f}°，理想 90°）")
        # 推导：底盘 (cx,cy) 实际产生的世界方向 = R(α)(cx,cy)，α 就是上面测到的 +x 偏角。
        # world_to_chassis_xy 算的是 R(-δ)，要抵消 α 就必须 δ = α。
        print(f"世界系速度 → 底盘系：make_world_velocity_msg 的 delta 应取 {ax:+.1f}°"
              f" = {math.radians(ax):+.3f} rad，即 GPS_FRAME_DELTA_DEG={ax:+.1f}")
        # delta 要跟随机头（delta = 装配偏角 ψ + 当前 odom yaw θ）。
        # 这次测到的 α 就是 ψ + θ（θ 是这段里的机头角，几乎没变），所以 ψ = α - θ。
        psi = ((ax - results["x"][4] + 180.0) % 360.0) - 180.0
        print(f"机头在此期间转了 {results['x'][4]:+.1f}°，故装配偏角 ψ = α - θ ≈ {psi:+.1f}°，"
              f"建议：GPS_FRAME_DELTA_DEG={psi:+.1f} GPS_FRAME_DELTA_FROM_YAW=1")
    return 0


if __name__ == "__main__":
    sys.exit(main())
