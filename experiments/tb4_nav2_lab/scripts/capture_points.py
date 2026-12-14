#!/usr/bin/env python3
"""在RViz用Publish Point依次点选A、B、C，保存路点，不发送导航目标。"""
import argparse  # 读取输出文件选项。
from pathlib import Path  # 处理文件路径。
import rclpy  # 创建ROS节点并接收消息。
import yaml  # 写入可编辑的路点文件。
from geometry_msgs.msg import PointStamped  # RViz点击位置的消息类型。
from rclpy.node import Node  # ROS节点基类。


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)  # 用户指定waypoints.yaml位置。
    args = parser.parse_args()
    rclpy.init()
    node = Node('capture_lab_waypoints')
    points = []  # 按点击顺序保存坐标。

    def receive(message):
        if message.header.frame_id != 'map' or len(points) >= 3:
            node.get_logger().warn('请将RViz Fixed Frame设为map；只记录3点')
            return
        point = dict(name='ABC'[len(points)], x=message.point.x, y=message.point.y, yaw=0.0)
        points.append(point)  # 保存本次点选。
        node.get_logger().info(str(point))  # 输出坐标便于核对。

    sub = node.create_subscription(PointStamped, '/clicked_point', receive, 10)
    node.get_logger().info('请用Publish Point点击A、B、C；不要点击Nav2 Goal')
    try:
        while rclpy.ok() and len(points) < 3:
            rclpy.spin_once(node, timeout_sec=0.2)
        if len(points) == 3:
            path = Path(args.output)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(yaml.safe_dump(dict(confirmed=True, waypoints=points), sort_keys=False))
            node.get_logger().info('已保存；yaw默认0弧度，请检查位置和最终朝向后运行导航')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
