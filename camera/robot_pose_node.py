#!/usr/bin/env python3
"""robot_pose_node.py - Team A warehouse robot.

Reads the camera pose from aruco_tracker.py (Windows, TCP 5006) and publishes it in ROS 2.
  publishes  /robot_pose  (geometry_msgs/PoseStamped, frame "map", x/y in m, yaw as quaternion)

Run:
  source /opt/ros/humble/setup.bash
  python3 robot_pose_node.py --ros-args -p host:=192.168.64.1
"""
import math
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped


class RobotPose(Node):
    def __init__(self):
        super().__init__('robot_pose')
        self.declare_parameter('host', '192.168.64.1')
        self.declare_parameter('port', 5006)
        self.declare_parameter('stale_after', 0.5)     # s without a pose -> warn
        self.host = self.get_parameter('host').value
        self.port = self.get_parameter('port').value
        self.stale = self.get_parameter('stale_after').value

        self.pub = self.create_publisher(PoseStamped, 'robot_pose', 10)
        self.last_pose_time = 0.0
        self.count = 0
        self.create_timer(2.0, self.status)
        threading.Thread(target=self.reader, daemon=True).start()
        self.get_logger().info(f'Connecting to tracker at {self.host}:{self.port}')

    def reader(self):
        while rclpy.ok():
            try:
                s = socket.create_connection((self.host, self.port), timeout=3)
                s.settimeout(1.0)
                self.get_logger().info('Connected to camera tracker')
                buf = b''
                while rclpy.ok():
                    try:
                        data = s.recv(1024)
                    except socket.timeout:
                        continue
                    if not data:
                        break
                    buf += data
                    while b'\n' in buf:
                        line, buf = buf.split(b'\n', 1)
                        self.handle(line.decode(errors='ignore').split())
                s.close()
            except OSError as e:
                self.get_logger().warn(f'No tracker ({e}). Is aruco_tracker.py running? Retrying...')
            time.sleep(2.0)

    def handle(self, parts):
        if len(parts) != 5 or parts[0] != 'P':
            return
        try:
            x, y, th = float(parts[2]), float(parts[3]), float(parts[4])
        except ValueError:
            return
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.orientation.z = math.sin(th / 2.0)
        msg.pose.orientation.w = math.cos(th / 2.0)
        self.pub.publish(msg)
        self.last_pose_time = time.time()
        self.count += 1

    def status(self):
        rate = self.count / 2.0
        self.count = 0
        if time.time() - self.last_pose_time > self.stale:
            self.get_logger().warn('No robot pose (marker ID 0 not visible?)')
        else:
            self.get_logger().info(f'/robot_pose at {rate:.0f} Hz')


def main():
    rclpy.init()
    node = RobotPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
