#!/usr/bin/env python3
"""把一条 odometry 原样搬成 /odom_map（只改 header.frame_id）。

为什么需要它：Gps_node（gps_pp_test）订阅的是 `/odom_map`，而上游给的名字
通常不是它——FAST_LIO 发 `/Odometry`，slam_bridge 的 odom_relay 发
`/odom_corrected`（且要求 TF map->body 就绪，没起 slam_toolbox 就一直丢）。
这条链路不做任何坐标变换，只搬字节，适合「只跑 FAST_LIO、不做回环」的路径测试。

用法：
    python3 scripts/odom_to_map.py                      # /Odometry -> /odom_map
    python3 scripts/odom_to_map.py -i /odom_corrected -o /odom_map

注意：帧名会被改成 map，坐标数值不缩放、不平移——路径点必须和上游同一个坐标系。
"""
from __future__ import annotations

import argparse
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy


class OdomToMap(Node):
    def __init__(self, src: str, dst: str, frame: str, depth: int) -> None:
        super().__init__("odom_to_map")
        # BestEffort 订阅能同时兼容 FAST_LIO 的 SensorDataQoS 和普通 Reliable 发布者；
        # 发布端也用 BestEffort，避免给下游加可靠重传的负担。
        qos = QoSProfile(
            depth=depth,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.count = 0
        self.pub = self.create_publisher(Odometry, dst, qos)
        self.sub = self.create_subscription(Odometry, src, self.on_odom, qos)
        self.frame = frame
        self.get_logger().info(f"odom_to_map: {src} -> {dst} (frame_id={frame})")

    def on_odom(self, msg: Odometry) -> None:
        msg.header.frame_id = self.frame
        self.pub.publish(msg)
        self.count += 1
        if self.count % 200 == 0:
            p = msg.pose.pose.position
            self.get_logger().debug(f"relayed {self.count}: x={p.x:.3f} y={p.y:.3f}")


def main() -> int:
    ap = argparse.ArgumentParser(description="/Odometry -> /odom_map 透传")
    ap.add_argument("-i", "--input", default="/Odometry", help="输入 odometry topic")
    ap.add_argument("-o", "--output", default="/odom_map", help="输出 topic")
    ap.add_argument("--frame", default="map", help="改写后的 header.frame_id")
    ap.add_argument("--depth", type=int, default=20, help="队列深度")
    args = ap.parse_args()

    rclpy.init()
    node = OdomToMap(args.input, args.output, args.frame, args.depth)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.get_logger().info(f"relayed {node.count} messages")
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
