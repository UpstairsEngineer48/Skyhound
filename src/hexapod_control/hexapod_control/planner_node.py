#!/usr/bin/env python3
"""planner_node.py - shortest obstacle-avoiding path on the hexacopter's map (hexapod or drone).

  in : /map            nav_msgs/OccupancyGrid  (latched; the raw map from the hexacopter mapper)
       <odom_topic>    nav_msgs/Odometry       start position (falls back to start_x/start_y)
       /hexa/goal      geometry_msgs/PoseStamped  (RViz "2D Goal Pose" works)  -> plan to one goal
       /victims        geometry_msgs/PoseArray    (hexacopter victim_detector)
       /hexa/plan_victims  std_msgs/Empty         -> plan a tour through all /victims (+ home)
  out: /hexa/path          nav_msgs/Path (map frame, latched)   bends only; z = cruise altitude for robot:=drone
       /hexa/inflated_map  nav_msgs/OccupancyGrid (latched)     what the planner treats as forbidden
       /hexa/plan/markers  visualization_msgs/MarkerArray       graph nodes + victim order

Set `map_file:=/path/hexacopter_map.yaml` to plan from the saved map instead of the topic.
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Point, PoseArray, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from std_msgs.msg import Empty
from visualization_msgs.msg import Marker, MarkerArray

from .coords import PROFILES, Frame, SE2, quat_to_yaw, yaw_to_quat
from .map_io import grid_from_msg, load_map_yaml
from .visibility_planner import ShortestPathPlanner, resample

LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class PlannerNode(Node):
    def __init__(self):
        super().__init__('hexa_planner')
        d = lambda n, v: self.declare_parameter(n, v).value
        self.profile = PROFILES[d('robot', 'hexapod')]
        self.node_mode = d('node_mode', 'contour')                 # 'contour' | 'hull'
        self.unknown_blocked = d('unknown_blocked', True)
        self.inflate = d('inflate', True)                          # False if the map is already inflated
        self.keep_free_r = d('start_clear_radius', 1.0)            # force a disc around the start free
        self.spacing = d('waypoint_spacing', 0.0)                  # 0 = publish only the bends
        self.home = (d('start_x', 0.0), d('start_y', 0.0))
        self.max_victims = int(d('max_victims', 0))               # 0 = all; N = the N nearest to the start
        self.frame = Frame(SE2(d('odom_x', 0.0), d('odom_y', 0.0), d('odom_yaw', 0.0)))
        map_file = d('map_file', '')
        self.pose = None
        self.planner, self.victims = None, None

        self.path_pub = self.create_publisher(Path, '/hexa/path', LATCH)
        self.infl_pub = self.create_publisher(OccupancyGrid, '/hexa/inflated_map', LATCH)
        self.mark_pub = self.create_publisher(MarkerArray, '/hexa/plan/markers', LATCH)
        self.create_subscription(Odometry, d('odom_topic', '/odom'), self.on_odom, 10)
        self.create_subscription(PoseStamped, '/hexa/goal', self.on_goal, 10)
        self.create_subscription(PoseArray, '/victims', lambda m: setattr(self, 'victims', m), LATCH)
        self.create_subscription(Empty, '/hexa/plan_victims', lambda m: self.plan_victims(), 10)
        if map_file:
            g, spec = load_map_yaml(map_file)
            self.build(g, spec)
        else:
            self.create_subscription(OccupancyGrid, d('map_topic', '/map'), self.on_map, LATCH)

    # ---- inputs ----------------------------------------------------------
    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = self.frame.pose_in_map(p.x, p.y, quat_to_yaw(q.x, q.y, q.z, q.w))

    def on_map(self, m):
        g, spec = grid_from_msg(m)
        self.build(g, spec)

    def build(self, g, spec):
        sx, sy = self.pose[:2] if self.pose else self.home
        keep = [(sx, sy, self.keep_free_r)] if self.keep_free_r > 0 else None
        self.planner = ShortestPathPlanner(g, spec, self.profile, node_mode=self.node_mode,
                                           unknown_blocked=self.unknown_blocked, inflate=self.inflate, keep_free=keep)
        self.get_logger().info(f'{self.profile.name}: map {spec.w}x{spec.h} @ {spec.res} m, inflation '
                               f'{self.profile.inflation if self.inflate else 0.0:.2f} m, {len(self.planner.nodes)} graph nodes')
        self.publish_inflated(spec)
        self.publish_markers([])

    def start(self):
        return self.pose[:2] if self.pose else self.home

    # ---- planning --------------------------------------------------------
    def on_goal(self, m):
        if self.planner is None:
            self.get_logger().warn('no map yet')
            return
        r = self.planner.plan(self.start(), (m.pose.position.x, m.pose.position.y))
        for s in r.snapped:
            self.get_logger().warn(s)
        if not r.ok:
            self.get_logger().error(f'planning failed: {r.message}')
            return
        self.get_logger().info(f'path {r.length:.2f} m, {len(r.path)} points, {r.expanded} nodes expanded')
        self.publish_path(r.path)

    def plan_victims(self):
        if self.planner is None or self.victims is None:
            self.get_logger().warn('need a map and /victims first')
            return
        goals = [(p.position.x, p.position.y) for p in self.victims.poses]
        start = self.start()
        if self.max_victims > 0:
            goals = sorted(goals, key=lambda g: math.hypot(g[0] - start[0], g[1] - start[1]))[:self.max_victims]
        r, order, skipped = self.planner.plan_tour(start, goals, return_home=True)
        if not r.ok:
            self.get_logger().error('no victim reachable')
            return
        for i in skipped:
            self.get_logger().warn(f'victim {goals[i]} unreachable, skipped')
        self.get_logger().info(f'tour: {len(order)} victims, {r.length:.1f} m')
        self.publish_path(r.path)
        self.publish_markers([goals[i] for i in order])

    # ---- outputs ---------------------------------------------------------
    def publish_path(self, xy):
        xy = resample(xy, self.spacing) if self.spacing > 0 else np.asarray(xy)
        stamp = self.get_clock().now().to_msg()
        msg = Path()
        msg.header.frame_id, msg.header.stamp = 'map', stamp
        z = self.profile.cruise_z or 0.0
        for x, y in xy:
            ps = PoseStamped()
            ps.header.frame_id, ps.header.stamp = 'map', stamp
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(x), float(y), float(z)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def publish_inflated(self, spec):
        m = OccupancyGrid()
        m.header.frame_id, m.header.stamp = 'map', self.get_clock().now().to_msg()
        m.info.resolution, m.info.width, m.info.height = spec.res, spec.w, spec.h
        m.info.origin.position.x, m.info.origin.position.y, m.info.origin.orientation.w = spec.ox, spec.oy, 1.0
        m.data = np.where(self.planner.blocked, 100, 0).astype(np.int8).ravel().tolist()
        self.infl_pub.publish(m)

    def publish_markers(self, order):
        stamp = self.get_clock().now().to_msg()
        clear = Marker()
        clear.action = Marker.DELETEALL
        marks = [clear]
        nodes = Marker()
        nodes.header.frame_id, nodes.header.stamp = 'map', stamp
        nodes.ns, nodes.id, nodes.type, nodes.action = 'graph_nodes', 0, Marker.POINTS, Marker.ADD
        nodes.scale.x = nodes.scale.y = 0.08
        nodes.color.r, nodes.color.g, nodes.color.a = 1.0, 0.8, 1.0
        nodes.pose.orientation.w = 1.0
        for x, y in self.planner.nodes:
            nodes.points.append(Point(x=float(x), y=float(y), z=0.05))
        marks.append(nodes)
        for i, (x, y) in enumerate(order):
            mk = Marker()
            mk.header.frame_id, mk.header.stamp = 'map', stamp
            mk.ns, mk.id, mk.type, mk.action = 'visit_order', i, Marker.TEXT_VIEW_FACING, Marker.ADD
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = x, y + 0.5, 0.3
            mk.pose.orientation.w = 1.0
            mk.scale.z = 0.4
            mk.color.r = mk.color.g = mk.color.b = mk.color.a = 1.0
            mk.text = f'#{i + 1}'
            marks.append(mk)
        ma = MarkerArray()
        ma.markers = marks
        self.mark_pub.publish(ma)


def main():
    rclpy.init()
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
