#!/usr/bin/env python3
"""hold.py - after the sweep, keep the drone hovering where it is (position + altitude hold).

wp.py stops commanding the drone when /sweep/done fires (it ends at its start point (0, 0, 2) m) and the planner /
follower would normally fly the tour. When the follower is not wanted (drone stays put while the hexapod works),
this node latches the position at /sweep/done and holds it with a P controller.

  in : /sweep/done  /model/X4/odometry          out: /X4/gazebo/command/twist  /X4/enable
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class Hold(Node):
    def __init__(self):
        super().__init__('hold')
        d = lambda n, v: self.declare_parameter(n, v).value
        self.alt, self.kp, self.vmax = d('altitude', 2.0), d('kp', 1.0), d('v_max', 0.5)
        self.p, self.yaw, self.target, self.active, self.done = None, 0.0, None, False, False
        self.cmd_pub = self.create_publisher(Twist, '/X4/gazebo/command/twist', 10)
        self.en_pub = self.create_publisher(Bool, '/X4/enable', 10)
        self.create_subscription(Odometry, '/model/X4/odometry', self.on_odom, 10)
        self.create_subscription(Bool, '/sweep/done', self.on_done, LATCH)
        self.create_timer(0.05, self.step)

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.p = (p.x, p.y, p.z)
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.latch()

    def on_done(self, m):
        self.done = self.done or m.data
        self.latch()

    def latch(self):
        if self.done and not self.active and self.p is not None:
            self.target = (self.p[0], self.p[1], self.alt)
            self.active = True
            self.get_logger().info(f'sweep done - holding at ({self.target[0]:.2f}, {self.target[1]:.2f}, {self.alt:.1f})')

    def step(self):
        if not self.active:
            return
        self.en_pub.publish(Bool(data=True))
        ex, ey, ez = (t - c for t, c in zip(self.target, self.p))
        vx, vy, vz = self.kp * ex, self.kp * ey, self.kp * ez
        n = math.sqrt(vx * vx + vy * vy + vz * vz)
        k = min(1.0, self.vmax / n) if n > 0 else 1.0
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        t = Twist()
        t.linear.x, t.linear.y, t.linear.z = (c * vx + s * vy) * k, (-s * vx + c * vy) * k, vz * k   # world -> body
        self.cmd_pub.publish(t)


def main():
    rclpy.init()
    node = Hold()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
