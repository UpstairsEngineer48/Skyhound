#!/usr/bin/env python3
"""controller_node.py - drives the hexapod gait node (cmd_vel_fixed_heading.py) along a path / to a coordinate.

  in : /hexa/path    nav_msgs/Path          follow this polyline (map frame)       e.g. from planner_node
       /hexa/goto    geometry_msgs/PoseStamped  walk straight to this point (map frame; orientation -> final heading
                                                only if `goto_use_yaw:=true`)
       /hexa/cancel  std_msgs/Empty         stop
       /odom         nav_msgs/Odometry      hexapod pose
  out: /cmd_vel          geometry_msgs/Twist   -> the gait node (published at `rate` Hz; it times out after 0.5 s)
       /hexa/goal_reached std_msgs/Bool (latched)  False when a target is accepted, True when reached

IMPORTANT - command frame. The gait node asks "which command frame?" at start-up:
    0 world  -> run this node with  cmd_frame:=gait_world     (and start it before the robot turns)
    1 body   -> run this node with  cmd_frame:=body            (default, most robust)
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, Empty

from .controller_core import ControllerConfig, HexapodController
from .coords import Frame, SE2, quat_to_yaw

LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class ControllerNode(Node):
    def __init__(self):
        super().__init__('hexa_controller')
        d = lambda n, v: self.declare_parameter(n, v).value
        ref = d('gait_ref_yaw', float('nan'))
        cfg = ControllerConfig(
            v_max=d('v_max', 0.12), vx_limit=d('gait_max_vx', 0.15), vy_limit=d('gait_max_vy', 0.10),
            w_max=d('w_max', 0.6), lookahead=d('lookahead', 0.35), goal_tol=d('goal_tol', 0.10),
            slow_radius=d('slow_radius', 0.40), min_speed=d('min_speed', 0.04), kp_pos=d('kp_pos', 0.8),
            kp_yaw=d('kp_yaw', 1.5), yaw_deadband=d('yaw_deadband', 0.03),
            turn_in_place_angle=d('turn_in_place_angle', 0.70), cmd_frame=d('cmd_frame', 'body'),
            gait_ref_yaw=None if math.isnan(ref) else ref)
        self.goto_use_yaw = d('goto_use_yaw', False)
        self.odom_timeout = d('odom_timeout', 0.5)
        self.frame = Frame(SE2(d('odom_x', 0.0), d('odom_y', 0.0), d('odom_yaw', 0.0)))
        self.ctl = HexapodController(cfg)
        self.pose, self.pose_t = None, None
        self.was_active = False

        self.cmd_pub = self.create_publisher(Twist, d('cmd_vel_topic', '/cmd_vel'), 10)
        self.done_pub = self.create_publisher(Bool, '/hexa/goal_reached', LATCH)
        self.create_subscription(Odometry, d('odom_topic', '/odom'), self.on_odom, 10)
        self.create_subscription(Path, '/hexa/path', self.on_path, LATCH)
        self.create_subscription(PoseStamped, '/hexa/goto', self.on_goto, 10)
        self.create_subscription(Empty, '/hexa/cancel', lambda m: self.cancel(), 10)
        self.create_timer(1.0 / d('rate', 20.0), self.step)
        self.get_logger().info(f"cmd_frame='{cfg.cmd_frame}' -> the gait node must be set to "
                               f"{'BODY (menu 1)' if cfg.cmd_frame == 'body' else 'WORLD (menu 0)'}")

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = self.frame.pose_in_map(p.x, p.y, quat_to_yaw(q.x, q.y, q.z, q.w))
        self.pose_t = self.get_clock().now()

    def have_pose(self):
        return self.pose is not None

    def on_path(self, m):
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in m.poses]
        if len(pts) < 1 or not self.have_pose():
            self.get_logger().warn('path ignored (empty or no odometry yet)')
            return
        self.ctl.cfg.final_yaw = None
        self.ctl.set_path(pts, from_pose=self.pose)
        self.done_pub.publish(Bool(data=False))
        self.get_logger().info(f'following path: {len(pts)} points')

    def on_goto(self, m):
        if not self.have_pose():
            self.get_logger().warn('goto ignored: no odometry yet')
            return
        q = m.pose.orientation
        yaw = quat_to_yaw(q.x, q.y, q.z, q.w) if self.goto_use_yaw else None
        self.ctl.go_to(m.pose.position.x, m.pose.position.y, self.pose, yaw)
        self.done_pub.publish(Bool(data=False))
        self.get_logger().info(f'going to ({m.pose.position.x:.2f}, {m.pose.position.y:.2f}) in a straight line')

    def cancel(self):
        self.ctl.cancel()
        self.send(0.0, 0.0, 0.0)

    def send(self, vx, vy, wz):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = vx, vy, wz
        self.cmd_pub.publish(t)

    def step(self):
        if not self.have_pose():
            return
        stale = (self.get_clock().now() - self.pose_t).nanoseconds * 1e-9 > self.odom_timeout
        if stale:                                               # never walk blind
            self.send(0.0, 0.0, 0.0)
            self.get_logger().warn('odometry is stale - stopping', throttle_duration_sec=2.0)
            return
        c = self.ctl.update(*self.pose)
        self.send(c.vx, c.vy, c.wz)
        if self.was_active and c.done:
            self.done_pub.publish(Bool(data=True))
            self.get_logger().info(f'goal reached (distance to goal {c.dist_to_goal:.3f} m)')
        self.was_active = self.ctl.active
        if self.ctl.active:
            self.get_logger().info(f'progress {100 * c.progress:.0f}%  cross-track {c.cross_track:.2f} m  '
                                   f'to goal {c.dist_to_goal:.2f} m', throttle_duration_sec=2.0)


def main():
    rclpy.init()
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.send(0.0, 0.0, 0.0)
        except Exception:
            pass


if __name__ == '__main__':
    main()
