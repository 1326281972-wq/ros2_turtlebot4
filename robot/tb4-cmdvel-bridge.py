#!/usr/bin/env python3
"""以太网 -> 底盘 速度指令桥（/eth/cmd_vel -> /cmd_vel）。

两个要点：
  1) 用 cyclonedds_gw.xml（eth0+usb0+lo），只让本进程涉及网线；
  2) 启动前等 eth0 carrier=1，线不在就等，避免 participant 创建失败导致反复崩溃。
"""
import os
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

CARRIER = '/sys/class/net/eth0/carrier'


def wait_carrier():
    while True:
        try:
            if open(CARRIER).read().strip() == '1':
                return
        except OSError:
            pass
        time.sleep(2)


class CmdVelBridge(Node):
    def __init__(self):
        super().__init__('gw_cmd_vel')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Twist, '/eth/cmd_vel', self.cb, 10)
        self.get_logger().info('cmd_vel bridge ready')

    def cb(self, msg):
        self.pub.publish(msg)


def main():
    wait_carrier()
    rclpy.init()
    node = CmdVelBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
