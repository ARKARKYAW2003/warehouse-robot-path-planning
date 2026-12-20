#!/usr/bin/env python3
"""robot_bridge_node.py - Team A warehouse robot.

ROS 2 <-> robot, through bt_bridge.py (Windows, TCP 5005) -> COM8 -> HC-05 -> Arduino.
  subscribes  /cmd_vel      (geometry_msgs/Twist)   forward speed + turn rate
  publishes   /odom         (nav_msgs/Odometry)     position from wheel encoders
              /wheel_state  (Float32MultiArray)     [targetL, targetR, speedL, speedR,
                                                      pwmL, pwmR, battery_V, arduino5V_V]
                                                     (last 4 are 0 with the old v2 firmware)
              TF odom -> base_link

Run:
  source /opt/ros/jazzy/setup.bash
  python3 robot_bridge_node.py --ros-args -p host:=192.168.64.1 -p wheel_base:=0.13
"""
import math
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray
from tf2_ros import TransformBroadcaster

M_PER_COUNT = math.pi * 0.065 / 20.0   # 65 mm wheel, 20-slot disc


class RobotBridge(Node):
    def __init__(self):
        super().__init__('robot_bridge')
        self.declare_parameter('host', '192.168.64.1')
        self.declare_parameter('port', 5005)
        self.declare_parameter('wheel_base', 0.13)        # m, wheel centre to wheel centre
        self.declare_parameter('max_wheel_speed', 0.4)    # m/s
        self.declare_parameter('cmd_timeout', 0.5)        # s without /cmd_vel -> stop

        self.host = self.get_parameter('host').value
        self.port = self.get_parameter('port').value
        self.L = self.get_parameter('wheel_base').value
        self.vmax = self.get_parameter('max_wheel_speed').value
        self.timeout = self.get_parameter('cmd_timeout').value

        self.sock = None
        self.sock_lock = threading.Lock()
        self.target = (0.0, 0.0)
        self.cmd_time = 0.0

        self.x = self.y = self.th = 0.0
        self.last_counts = None

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.wheel_pub = self.create_publisher(Float32MultiArray, 'wheel_state', 10)
        self.tf_pub = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.create_timer(0.1, self.send_target)          # resend 10x/s (robot watchdog)

        threading.Thread(target=self.reader, daemon=True).start()
        self.get_logger().info(f'Connecting to {self.host}:{self.port}, wheel_base={self.L} m')

    # ---------- laptop -> robot ----------
    def on_cmd_vel(self, msg: Twist):
        v, w = msg.linear.x, msg.angular.z
        vl = v - w * self.L / 2.0
        vr = v + w * self.L / 2.0
        biggest = max(abs(vl), abs(vr))
        if biggest > self.vmax:                 # scale both, keep the curve shape
            vl, vr = vl * self.vmax / biggest, vr * self.vmax / biggest
        self.target = (vl, vr)
        self.cmd_time = time.time()

    def send_target(self):
        vl, vr = self.target
        if time.time() - self.cmd_time > self.timeout:
            vl = vr = 0.0
        self.send(f'V {vl:.3f} {vr:.3f}\n')

    def send(self, text):
        with self.sock_lock:
            if self.sock is None:
                return
            try:
                self.sock.sendall(text.encode())
            except OSError:
                self.sock = None

    # ---------- robot -> laptop ----------
    def reader(self):
        while rclpy.ok():
            try:
                s = socket.create_connection((self.host, self.port), timeout=3)
                s.settimeout(1.0)
                with self.sock_lock:
                    self.sock = s
                self.last_counts = None
                self.get_logger().info('Connected to robot')
                buf = b''
                while rclpy.ok():
                    try:
                        data = s.recv(512)
                    except socket.timeout:
                        continue
                    if not data:
                        break
                    buf += data
                    while b'\n' in buf:
                        line, buf = buf.split(b'\n', 1)
                        self.handle_line(line.decode(errors='ignore').strip())
            except OSError as e:
                self.get_logger().warn(f'No connection ({e}). Is bt_bridge.py running? Retrying...')
            with self.sock_lock:
                self.sock = None
            time.sleep(2.0)

    def handle_line(self, line):
        parts = line.split()
        if not parts:
            return
        if parts[0] != 'E':
            self.get_logger().info(f'robot: {line}')   # READY / GAINS / DBG messages
            return
        if len(parts) < 5:
            return
        try:
            cl, cr = int(parts[1]), int(parts[2])
            sl, sr = float(parts[3]), float(parts[4])
        except ValueError:
            return

        if self.last_counts is None:
            self.last_counts = (cl, cr)
            return
        dl = (cl - self.last_counts[0]) * M_PER_COUNT
        dr = (cr - self.last_counts[1]) * M_PER_COUNT
        self.last_counts = (cl, cr)

        ds = (dl + dr) / 2.0
        dth = (dr - dl) / self.L
        self.x += ds * math.cos(self.th + dth / 2.0)
        self.y += ds * math.sin(self.th + dth / 2.0)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))

        self.publish_odom((sl + sr) / 2.0, (sr - sl) / self.L)
        tl, tr = float(self.target[0]), float(self.target[1])
        pl = pr = vbat = vcc = 0.0
        if len(parts) >= 11:                   # firmware v3: targets, pwm, battery, 5V rail
            try:
                tl, tr = float(parts[5]), float(parts[6])
                pl, pr = float(parts[7]), float(parts[8])
                vbat, vcc = float(parts[9]), float(parts[10])
            except ValueError:
                pass
        self.wheel_pub.publish(Float32MultiArray(data=[tl, tr, sl, sr, pl, pr, vbat, vcc]))

    def publish_odom(self, v, w):
        stamp = self.get_clock().now().to_msg()
        qz, qw = math.sin(self.th / 2.0), math.cos(self.th / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_pub.sendTransform(t)


def main():
    rclpy.init()
    node = RobotBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send('S\n')          # stop the wheels on exit
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
