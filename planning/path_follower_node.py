#!/usr/bin/env python3
"""path_follower_node.py - Team A warehouse robot: drive the order run with one planner.

  subscribes  /robot_pose  (PoseStamped from robot_pose_node.py / camera)
              /wheel_state (Float32MultiArray from robot_bridge_node.py: wheel speeds, PWM, voltages)
  publishes   /cmd_vel     (Twist -> robot_bridge_node.py -> robot)

Run (from the planning folder):
  source /opt/ros/jazzy/setup.bash
  python3 path_follower_node.py --ros-args -p planner:=astar            # real robot
  python3 path_follower_node.py --ros-args -p planner:=rrt -p pallet:=true
  python3 path_follower_node.py --ros-args -p planner:=dijkstra -p dry_run:=true   # no robot
  python3 path_follower_node.py --ros-args -p planner:=astar -p map:=medium         # new maps:
  python3 path_follower_node.py --ros-args -p planner:=astar -p map:=dense          # medium, dense,
  python3 path_follower_node.py --ros-args -p planner:=rrt -p map:=gap            # deadend, gap, gap30
Results: runs/<time>_<planner>[_pallet|_medium|_dense|...]_track.csv, _legs.csv, _wheels.csv and .png
"""
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Float32MultiArray
from nav_msgs.msg import Odometry

from follower import Mission, wrap


class PathFollower(Node):
    def __init__(self):
        super().__init__('path_follower')
        self.declare_parameter('planner', 'astar')     # astar | dijkstra | rrt
        self.declare_parameter('pallet', False)
        self.declare_parameter('map', 'warehouse')    # warehouse | medium | dense | deadend | gap | gap30
        self.declare_parameter('dry_run', False)       # simulate the robot, send nothing
        self.declare_parameter('v_max', 0.10)
        self.declare_parameter('pose_timeout', 1.0)
        # v4 anti-wiggle: camera gives WHERE the robot is, wheel encoders (/odom) give smooth
        # short-term motion and heading between the slow (8 fps), noisy camera frames
        self.declare_parameter('use_odom', True)
        self.declare_parameter('cam_pos_gain', 0.35)   # 0..1, how much each camera frame corrects x, y
        self.declare_parameter('cam_head_gain', 0.12)  # 0..1, how much each camera frame corrects heading
        self.declare_parameter('lookahead', 0.18)      # m, longer = smoother, cuts corners a bit more
        self.declare_parameter('kp', 1.0)              # heading gain

        planner = self.get_parameter('planner').value
        self.dry = self.get_parameter('dry_run').value
        self.timeout = self.get_parameter('pose_timeout').value
        self.mission = Mission(planner, pallet=self.get_parameter('pallet').value,
                               map_name=self.get_parameter('map').value)
        self.mission.cfg.v_max = self.get_parameter('v_max').value
        self.mission.cfg.lookahead = self.get_parameter('lookahead').value
        self.mission.cfg.kp = self.get_parameter('kp').value
        self.use_odom = self.get_parameter('use_odom').value
        if self.use_odom:
            self.mission.cfg.pose_alpha = 1.0     # fusion already smooths; extra filtering only adds lag
        self.g_pos = self.get_parameter('cam_pos_gain').value
        self.g_head = self.get_parameter('cam_head_gain').value
        self.fused = None          # fused pose (x, y, th)
        self.odom_prev = None      # last /odom pose (x, y, th)
        self.odom_t = 0.0
        self.rejects = 0

        self.pose, self.pose_t = None, 0.0
        if self.dry:
            sx, sy = self.mission.points['Start']
            self.sim = [sx, sy, 0.0]
            self.pose, self.pose_t = tuple(self.sim), time.time()
        else:
            self.create_subscription(PoseStamped, 'robot_pose', self.on_pose, 10)
            self.create_subscription(Float32MultiArray, 'wheel_state', self.on_wheels, 50)
            if self.use_odom:
                self.create_subscription(Odometry, 'odom', self.on_odom, 50)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.t0 = time.time()
        self.last_warn = 0.0
        self.saved = False
        self.create_timer(0.05, self.loop)             # 20 Hz
        self.get_logger().info(
            f"Planner {self.mission.pname}, map={self.mission.map_name}, pallet={self.mission.pallet}, "
            f"{'DRY RUN (no robot)' if self.dry else 'REAL robot'}")

    def on_pose(self, msg):
        q = msg.pose.orientation
        cam = (msg.pose.position.x, msg.pose.position.y, wrap(2.0 * math.atan2(q.z, q.w)))
        self.pose_t = time.time()
        odom_ok = self.use_odom and time.time() - self.odom_t < 0.5
        if self.fused is None or not odom_ok:
            self.fused = cam               # no encoders: use the camera directly (old behaviour)
        else:
            fx, fy, fth = self.fused
            jump = math.hypot(cam[0] - fx, cam[1] - fy)
            if (jump > 0.15 or abs(wrap(cam[2] - fth)) > math.radians(60)) and self.rejects < 4:
                self.rejects += 1          # one bad camera frame: ignore it
            else:
                self.rejects = 0
                self.fused = (fx + self.g_pos * (cam[0] - fx), fy + self.g_pos * (cam[1] - fy),
                              wrap(fth + self.g_head * wrap(cam[2] - fth)))
        self.pose = self.fused

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        o = (msg.pose.pose.position.x, msg.pose.pose.position.y, wrap(2.0 * math.atan2(q.z, q.w)))
        self.odom_t = time.time()
        if self.odom_prev is not None and self.fused is not None:
            dx, dy = o[0] - self.odom_prev[0], o[1] - self.odom_prev[1]
            ds = dx * math.cos(self.odom_prev[2]) + dy * math.sin(self.odom_prev[2])  # signed distance
            dth = wrap(o[2] - self.odom_prev[2])
            fx, fy, fth = self.fused
            self.fused = (fx + ds * math.cos(fth + dth / 2.0), fy + ds * math.sin(fth + dth / 2.0),
                          wrap(fth + dth))
            self.pose = self.fused         # pose_t stays the camera time (timeout still needs the camera)
        self.odom_prev = o

    def on_wheels(self, msg):
        self.mission.log_wheels(time.time() - self.t0, msg.data)

    def send(self, v, w):
        if self.dry:
            dt = 0.05
            self.sim[0] += v * math.cos(self.sim[2]) * dt
            self.sim[1] += v * math.sin(self.sim[2]) * dt
            self.sim[2] = wrap(self.sim[2] + w * dt)
            self.pose, self.pose_t = tuple(self.sim), time.time()
            return
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def loop(self):
        if self.use_odom and self.pose is not None and time.time() - self.odom_t > 1.0 \
                and self.mission.cfg.pose_alpha == 1.0 and not self.dry:
            self.mission.cfg.pose_alpha = 0.5     # no /odom (robot_bridge_node off?): camera-only smoothing
        if self.mission.done:
            self.send(0.0, 0.0)
            self.finish()
            return
        now = time.time()
        if self.pose is None or now - self.pose_t > self.timeout:
            self.send(0.0, 0.0)
            if now - self.last_warn > 2.0:
                self.get_logger().warn('No camera pose - robot stopped (is marker ID 0 visible?)')
                self.last_warn = now
            return

        leg_before = self.mission.leg
        state_before = self.mission.state
        v, w = self.mission.step(self.pose, now - self.t0)
        self.send(v, w)

        if state_before == 'PLAN' and self.mission.state == 'FOLLOW':
            c = self.mission.cur
            self.get_logger().info(f"Leg {c['leg']}: planned {c['planned_m']} m "
                                   f"in {c['plan_ms']} ms")
        if self.mission.leg != leg_before:
            L = self.mission.leg_info[-1]
            errs = L['errs'] or [0]
            self.get_logger().info(
                f"Reached {L['leg'].split('->')[1]} in {L['time_s']} s, "
                f"mean tracking error {100 * sum(errs) / len(errs):.1f} cm")

    def finish(self):
        if self.saved:
            return
        self.saved = True
        name, rows = self.mission.save()
        total = sum(r[7] or 0 for r in rows)
        self.get_logger().info(f"Order run finished in {total:.1f} s. Saved {name}_*.csv / .png")
        raise SystemExit


def main():
    rclpy.init()
    node = PathFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.send(0.0, 0.0)                 # stop the robot
        if not node.saved and node.mission.leg_info:
            node.mission.save(tag='partial_' + time.strftime('%H%M%S'))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
