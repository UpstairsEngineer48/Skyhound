"""mission_nodes.py - small glue nodes for the combined drone + hexapod mission.

  wait_sweep_done : exits (code 0) once the drone has finished sweeping and the final map and victim list exist
                    (/sweep/done, /mapping/final, /victims/final).  The launch file starts the hexapod when it exits.
  hexa_autostart  : once the hexapod reports odometry, waits `delay` s (legs standing, controllers up) and asks the
                    planner for a victim tour (mode:=victims) or a single goal (mode:=goal, goal_x, goal_y) until a
                    path appears on /hexa/path.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, Empty

LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
TOPICS = ('/sweep/done', '/mapping/final', '/victims/final')


class WaitSweepDone(Node):
    def __init__(self):
        super().__init__('wait_sweep_done')
        self.got = set()
        for t in TOPICS:
            self.create_subscription(Bool, t, lambda m, t=t: self.on(t, m), LATCH)
        self.get_logger().info('waiting for the drone to finish the sweep and map ...')

    def on(self, topic, msg):
        if msg.data and topic not in self.got:
            self.got.add(topic)
            self.get_logger().info(f'{topic} ({len(self.got)}/{len(TOPICS)})')

    @property
    def done(self):
        return len(self.got) == len(TOPICS)


def wait_main():
    rclpy.init()
    node = WaitSweepDone()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        raise SystemExit(1)
    node.get_logger().info('sweep + map complete -> release the hexapod')
    node.destroy_node()
    rclpy.shutdown()


class HexaAutostart(Node):
    def __init__(self):
        super().__init__('hexa_autostart')
        d = lambda n, v: self.declare_parameter(n, v).value
        self.delay = d('delay', 10.0)
        self.mode = d('mode', 'victims')          # victims | goal
        self.goal = (d('goal_x', 0.0), d('goal_y', 0.0))
        self.retry = d('retry_period', 3.0)
        self.max_tries = int(d('max_tries', 20))
        self.t_odom, self.tries, self.have_path = None, 0, False
        self.create_subscription(Odometry, d('odom_topic', '/odom'), self.on_odom, 10)
        self.create_subscription(Path, '/hexa/path', self.on_path, LATCH)
        self.tour_pub = self.create_publisher(Empty, '/hexa/plan_victims', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/hexa/goal', 10)
        self.last = -1e9
        self.create_timer(0.5, self.tick)

    def on_odom(self, m):
        if self.t_odom is None:
            self.t_odom = self.get_clock().now()
            self.get_logger().info(f'hexapod odometry is up, starting in {self.delay:.0f} s')

    def on_path(self, m):
        if len(m.poses) > 1 and not self.have_path:
            self.have_path = True
            self.get_logger().info(f'plan received ({len(m.poses)} points) - the controller takes over')

    def tick(self):
        if self.t_odom is None or self.have_path:
            return
        now = self.get_clock().now()
        if (now - self.t_odom).nanoseconds * 1e-9 < self.delay:
            return
        if (now.nanoseconds - self.last) * 1e-9 < self.retry:
            return
        if self.tries >= self.max_tries:
            self.get_logger().error('no plan after repeated requests - check the planner node log')
            self.tries = -10 ** 9
            return
        self.last, self.tries = now.nanoseconds, self.tries + 1
        if self.mode == 'goal':
            m = PoseStamped()
            m.header.frame_id = 'map'
            m.pose.position.x, m.pose.position.y, m.pose.orientation.w = self.goal[0], self.goal[1], 1.0
            self.goal_pub.publish(m)
        else:
            self.tour_pub.publish(Empty())


def autostart_main():
    rclpy.init()
    node = HexaAutostart()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
