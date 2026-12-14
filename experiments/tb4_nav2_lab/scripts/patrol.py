#!/usr/bin/env python3
"""三点导航、循环巡逻、状态提示及逐目标 CSV 记录；不直接规划避障。"""
import argparse  # 把终端里的 --mode 等选项转换成 Python 变量。
import csv  # 生成能用 Excel 打开的原始记录。
import math  # 把朝向角转换成 ROS 所需的四元数。
import time  # 单调时钟不会因系统对时而跳变，适合计算超时。
from datetime import datetime, timezone  # 为每条记录添加可追溯的时间。
from pathlib import Path  # 处理输入输出文件路径。
import yaml  # 读取路点 YAML。
import rclpy  # ROS 2 的 Python 接口。
from geometry_msgs.msg import PoseStamped, Twist, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.signals import SignalHandlerOptions  # 保留Ctrl+C后的取消通信能力。


class Patrol(BasicNavigator):  # 继承官方导航客户端，增加状态监测和记录。
    def __init__(self):
        super().__init__(node_name='lab_waypoint_patrol')  # ROS 图中的节点名称。
        self.last_scan = 0.0  # 尚未接收雷达，不能开始移动。
        self.covariance = None  # AMCL 尚未给出位置不确定度。
        self.tf = Buffer()  # 缓存坐标变换，查询 map 到底盘的位置关系。
        self.listener = TransformListener(self.tf, self)  # 订阅 /tf 和 /tf_static。
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)  # 获取最近一次 AMCL 输出。
        self.pose_sub = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose_cb, latched)
        self.notice = self.create_publisher(String, '/waypoint_status', 10)  # 给其他程序发送提示。
        self.stop_pub = self.create_publisher(Twist, '/cmd_vel', 10)  # 取消目标后再补发零速度。
        self.active_goal = False  # 避免在没有目标时调用取消。

    def scan_cb(self, _message):
        self.last_scan = time.monotonic()  # 每收到一帧，更新接收时间。

    def pose_cb(self, message):
        self.covariance = message.pose.covariance  # 保存位置及角度的方差。

    def reason_not_ready(self):
        if time.monotonic() - self.last_scan > 1.5:  # 一秒半未收到雷达就停止。
            return '雷达超过1.5秒未更新'
        if self.covariance is None:
            return '尚未收到AMCL定位，请先设置2D Pose Estimate'
        c = self.covariance  # 6×6矩阵展平后，0/7/35分别是x/y/yaw的方差。
        if not all(math.isfinite(c[i]) and c[i] >= 0 for i in (0, 7, 35)):
            return 'AMCL协方差无效'
        if math.sqrt(c[0] + c[7]) > 0.7 or math.sqrt(c[35]) > 0.6:
            return 'AMCL不确定度过大，需要重新确认定位'
        try:
            transform = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())  # 查询最新完整坐标链。
            stamp = transform.header.stamp  # 变换对应的ROS时间。
            age = self.get_clock().now().nanoseconds / 1e9 - (stamp.sec + stamp.nanosec / 1e9)
            if age > 1.5 or age < -2.0:  # 允许AMCL少量未来时间，拒绝明显过期或时钟异常。
                return f'TF时间异常：{age:.2f}秒'
        except TransformException:
            return '缺少map到base_link的TF'
        return ''  # 空字符串表示上述检查通过，不代表绝对不会碰撞。

    def say(self, text):
        self.get_logger().info(text)  # 终端提示满足“播报/提示到达”的要求。
        message = String()  # ROS消息需要先创建，再填充内容。
        message.data = text
        self.notice.publish(message)  # 同时发布到状态话题。

    def stop(self):
        if self.active_goal and self.goal_handle is not None:
            future = self.goal_handle.cancel_goal_async()  # 请求Nav2停止执行当前目标。
            end = time.monotonic() + 3.0  # 最多等待三秒，不无限阻塞。
            while rclpy.ok() and not future.done() and time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.1)  # 等待时继续处理雷达、TF和取消回复。
            if not future.done() or not future.result().goals_canceling:
                self.get_logger().error('未确认目标取消，请现场停车并停止Nav2')
        self.active_goal = False
        for _ in range(5):  # 多发几次零速度；这不是硬件急停的替代品。
            self.stop_pub.publish(Twist())  # Twist所有字段默认是0。
            time.sleep(0.05)

    def run_goal(self, point, timeout, deadline):
        pose = PoseStamped()  # 目标包括坐标系、时间、位置和朝向。
        pose.header.frame_id = 'map'  # x/y来自地图坐标，单位米。
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(point['x'])
        pose.pose.position.y = float(point['y'])
        pose.pose.orientation.z = math.sin(float(point['yaw']) / 2.0)  # 平面朝向转四元数。
        pose.pose.orientation.w = math.cos(float(point['yaw']) / 2.0)
        self.say(f"出发：{point['name']}")
        if not self.goToPose(pose):  # 官方接口发送NavigateToPose动作，检查是否被接受。
            return 'REJECTED', ''
        self.active_goal = True
        start = time.monotonic()
        while rclpy.ok():
            complete = self.isTaskComplete()  # 此接口也会处理ROS回调。
            problem = self.reason_not_ready()  # 每次循环都检查输入是否仍正常。
            if problem:
                self.stop()
                return 'SAFETY_STOP', problem
            if complete:
                self.active_goal = False
                result = self.getResult()  # SUCCEEDED、FAILED、CANCELED等状态。
                if result == TaskResult.SUCCEEDED:
                    self.say(f"已到达：{point['name']}")
                return result.name, ''
            if time.monotonic() >= deadline:
                self.stop()
                return 'PATROL_END', '已到巡逻时长'
            if time.monotonic() - start > timeout:
                self.stop()
                return 'TIMEOUT_STOP', '单目标超时，停止任务并检查现场'
        self.stop()
        return 'INTERRUPTED', 'ROS已退出'


def main():
    parser = argparse.ArgumentParser(description=__doc__)  # 定义可供终端设置的选项。
    parser.add_argument('--waypoints', required=True)  # 实际路点文件，不能用未确认示例。
    parser.add_argument('--mode', choices=['route', 'patrol'], default='route')  # 单轮/多轮验收或持续巡逻。
    parser.add_argument('--rounds', type=int, default=1)  # route模式重复次数。
    parser.add_argument('--duration', type=float, default=600.0)  # patrol模式持续秒数。
    parser.add_argument('--timeout', type=float, default=120.0)  # 每个目标最多允许秒数。
    parser.add_argument('--csv', required=True)  # 原始记录位置；文件已存在时拒绝覆盖。
    args = parser.parse_args()
    config = yaml.safe_load(Path(args.waypoints).read_text())  # safe_load不执行YAML中的程序。
    points = config['waypoints']
    if config.get('confirmed') is not True or len(points) != 3:
        parser.error('请先用capture_points.py记录3个实际路点，确认后再运行')
    if len({p['name'] for p in points}) != 3:
        parser.error('三个路点的name必须不同')
    for p in points:
        if not all(math.isfinite(float(p[k])) for k in ('x', 'y', 'yaw')):
            parser.error('路点坐标必须是有限数字')
    if min(args.rounds, args.duration, args.timeout) <= 0:
        parser.error('次数、时长和超时必须大于0')
    output = Path(args.csv)
    output.parent.mkdir(parents=True, exist_ok=True)  # 先创建记录目录。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C先进入finally，取消后才关闭ROS。
    node = Patrol()
    try:
        with output.open('x', newline='') as file:  # x模式防止覆盖已有实验记录。
            writer = csv.writer(file)
            writer.writerow(['utc', 'mode', 'trial', 'point', 'result', 'elapsed_s', 'reason'])
            end = time.monotonic() + 60.0  # 启动就绪检查最多等待一分钟。
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
                if not node.reason_not_ready() and node.nav_to_pose_client.wait_for_server(timeout_sec=0.1):
                    break
            else:
                raise RuntimeError('Nav2或定位未就绪：' + node.reason_not_ready())
            deadline = time.monotonic() + args.duration if args.mode == 'patrol' else math.inf
            trial = 0
            while rclpy.ok() and time.monotonic() < deadline:
                trial += 1
                for point in points:
                    if time.monotonic() >= deadline:
                        return  # 没有活动目标时，直接正常结束巡逻。
                    problem = node.reason_not_ready()
                    if problem:
                        raise RuntimeError(problem)  # 下一个目标开始前也必须通过检查。
                    start = time.monotonic()
                    result, reason = node.run_goal(point, args.timeout, deadline)
                    writer.writerow([datetime.now(timezone.utc).isoformat(), args.mode, trial, point['name'], result, round(time.monotonic()-start, 2), reason])
                    file.flush()  # 每完成一个目标立即写盘，减少中断时数据丢失。
                    if result != 'SUCCEEDED':
                        node.say(f"目标{point['name']}：{result}；{reason}")
                    if result in ('SAFETY_STOP', 'TIMEOUT_STOP', 'INTERRUPTED', 'PATROL_END'):
                        return  # 这些情况下不继续发送新目标。
                    if args.mode == 'patrol' and result != 'SUCCEEDED':
                        return  # 巡逻失败就退出，保留失败现场，不盲目跳点。
                if args.mode == 'route' and trial >= args.rounds:
                    break  # 完成指定轮数，route模式结束。
    except KeyboardInterrupt:
        node.say('收到Ctrl+C，取消任务')
    except Exception as error:
        node.get_logger().error(str(error))
        raise
    finally:
        node.stop()  # 异常、Ctrl+C和正常结束都清理活动目标。
        node.destroy_node()  # 释放ROS节点资源。
        rclpy.shutdown()  # 关闭ROS上下文。


if __name__ == '__main__':  # 仅在直接运行此文件时启动程序。
    main()
