#!/usr/bin/env python3
"""让仿真底盘走一圈 1m x 1m 的方形，用来快速验证 /cmd_vel -> /odom 闭环。

    ros2 run gps_sim demo_drive.py
"""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

FORWARD_SPEED = 0.25   # m/s
FORWARD_TIME = 4.0     # 4s * 0.25m/s = 1m
TURN_SPEED = 0.6       # rad/s
TURN_TIME = 2.62       # 2.62s * 0.6rad/s ≈ 90deg
LEGS = 4


class SquareDrive(Node):
    def __init__(self):
        super().__init__('demo_drive')
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.tick)

        self.phase = 0      # 0 = 直行, 1 = 转向
        self.elapsed = 0.0
        self.leg = 0
        self.get_logger().info(
            f'方形轨迹: {LEGS} 条边, 每边 1m (前进 {FORWARD_TIME}s / 转 {TURN_TIME}s)')

    def tick(self):
        cmd = Twist()

        if self.leg >= LEGS:
            self.pub.publish(cmd)
            self.get_logger().info('方形轨迹跑完，停车')
            self.timer.cancel()
            return

        self.elapsed += 0.1
        if self.phase == 0:
            cmd.linear.x = FORWARD_SPEED
            if self.elapsed >= FORWARD_TIME:
                self.phase = 1
                self.elapsed = 0.0
        else:
            cmd.angular.z = TURN_SPEED
            if self.elapsed >= TURN_TIME:
                self.phase = 0
                self.elapsed = 0.0
                self.leg += 1
                self.get_logger().info(f'第 {self.leg}/{LEGS} 段完成')

        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = SquareDrive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
