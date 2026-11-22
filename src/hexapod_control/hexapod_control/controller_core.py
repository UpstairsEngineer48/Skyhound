"""controller_core.py - hexapod waypoint / goal controller (ROS-free).

What the gait node (cmd_vel_fixed_heading.py) gives us
  * input  /cmd_vel Twist:  linear.x forward, linear.y left (m/s), angular.z CCW (rad/s)
  * limits max_vx 0.15, max_vy 0.10, max_wz 0.8 (over-limit vx/vy are scaled together, direction kept);
           slew 0.3 m/s^2 and 1.5 rad/s^2; the command times out after 0.5 s -> we must publish >= 10 Hz
  * yaw hold: while angular.z == 0 it holds the heading it had when the last turn ended
  * the gait is omnidirectional, so the body may walk sideways - but forward is the fastest direction
    (0.15 vs 0.10 m/s) and the front is where you would put a sensor, so we face the direction of travel.

Control law (pure pursuit + heading control)
  1. project the pose onto the path (monotonic, so a path that loops back on itself is fine)
  2. carrot = point `lookahead` m further along the path; in the last `lookahead` m aim at the goal
  3. world velocity  v = speed * unit(carrot - p)   speed = v_max, tapering as k*dist near the goal
  4. heading         wz = kp_yaw * wrap(atan2(carrot - p) - yaw), 0 inside a small deadband
  5. speed is scaled by cos(heading error) and is zero when the error > turn_in_place_angle
     (so a big heading error is first turned out on the spot, then it walks)
  6. rotate v into the body frame; keep it inside the gait limits; add the frame the gait node expects.

Gait-node command frame
  'body'       : the gait node was started with "body" (menu option 1). cmd = body-frame velocity.
  'gait_world' : the gait node's default "world" frame: x/y fixed to the heading the robot had when the node
                 got its first IMU message. cmd = world velocity rotated by -yaw_ref (yaw_ref in the MAP frame;
                 default = the first yaw we see, which is right as long as we start before the robot turns).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from .coords import wrap_pi, rot2
from .visibility_planner import resample


@dataclass
class ControllerConfig:
    v_max: float = 0.12            # cruise speed [m/s]   (< gait max_vx 0.15 so the gait never has to rescale)
    vx_limit: float = 0.15         # gait node limits, used to keep the command inside them
    vy_limit: float = 0.10
    w_max: float = 0.6             # [rad/s]              (< gait max_wz 0.8)
    lookahead: float = 0.35        # [m]
    goal_tol: float = 0.10         # [m] reached when closer than this
    slow_radius: float = 0.40      # [m] start tapering the speed this far from the goal
    min_speed: float = 0.04        # [m/s] floor while tapering (very small strides do not move a legged robot)
    kp_pos: float = 0.8            # speed = kp_pos * dist inside slow_radius
    kp_yaw: float = 1.5
    yaw_deadband: float = 0.03     # [rad] below this send wz = 0 so the gait's yaw hold takes over
    turn_in_place_angle: float = 0.70   # [rad] above this heading error do not translate
    face_goal_radius: float = 0.25      # [m] inside this stop steering the heading (it would only dither)
    path_spacing: float = 0.05     # [m] internal resampling of the path
    search_window: int = 120       # path points searched ahead when projecting
    cmd_frame: str = 'body'        # 'body' | 'gait_world'
    gait_ref_yaw: Optional[float] = None   # map yaw of the gait node's 'world' x axis (None = first yaw seen)
    final_yaw: Optional[float] = None      # turn to this map yaw at the goal (None = leave heading as is)
    yaw_tol: float = 0.08


@dataclass
class Command:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    done: bool = False
    cross_track: float = 0.0
    dist_to_goal: float = 0.0
    progress: float = 0.0          # 0..1 along the path


class HexapodController:
    def __init__(self, cfg: Optional[ControllerConfig] = None):
        self.cfg = cfg or ControllerConfig()
        self.pts = None
        self.s = None
        self.k = 0
        self.finished = True
        self._yaw_ref = self.cfg.gait_ref_yaw

    # ---- setting targets -------------------------------------------------
    def set_path(self, xy, from_pose=None):
        """Follow a polyline [(x, y), ...] in the map frame. If from_pose=(x, y, yaw) is given and the path starts
        farther than `goal_tol` from it, the robot's own position is prepended (so the first leg is straight)."""
        xy = np.asarray(xy, float).reshape(-1, 2)
        if len(xy) == 0:
            self.cancel()
            return
        if from_pose is not None and np.hypot(*(xy[0] - np.array(from_pose[:2]))) > self.cfg.goal_tol:
            xy = np.vstack([np.array(from_pose[:2]), xy])
        if len(xy) < 2:
            xy = np.vstack([xy, xy])
        self.pts = resample(xy, self.cfg.path_spacing)
        self.s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(self.pts, axis=0).T))])
        self.k, self.finished = 0, False

    def go_to(self, x, y, from_pose, yaw=None):
        """Straight line to (x, y). No obstacle avoidance - plan first if there are obstacles."""
        self.cfg.final_yaw = yaw
        self.set_path([(from_pose[0], from_pose[1]), (x, y)])

    def cancel(self):
        self.pts, self.finished = None, True

    @property
    def active(self):
        return self.pts is not None and not self.finished

    # ---- the control step ------------------------------------------------
    def update(self, x: float, y: float, yaw: float) -> Command:
        c = self.cfg
        if self._yaw_ref is None:
            self._yaw_ref = yaw
        if not self.active:
            return Command(done=self.pts is not None)
        p = np.array([x, y])
        goal = self.pts[-1]
        hi = min(len(self.pts), self.k + c.search_window)
        dd = np.hypot(*(self.pts[self.k:hi] - p).T)
        self.k += int(np.argmin(dd))
        xt = float(dd.min())
        rem = float(self.s[-1] - self.s[self.k])
        dgoal = float(np.hypot(*(goal - p)))
        prog = float(self.s[self.k] / max(self.s[-1], 1e-9))

        if rem < c.lookahead + c.goal_tol and dgoal < c.goal_tol:
            return self._finish(yaw, xt, dgoal)

        sc = self.s[self.k] + c.lookahead
        carrot = goal if sc >= self.s[-1] else np.array(
            [np.interp(sc, self.s, self.pts[:, 0]), np.interp(sc, self.s, self.pts[:, 1])])
        e = carrot - p
        dist = float(np.hypot(*e))
        if dist < 1e-6:
            e, dist = goal - p, dgoal
        heading_vec = e
        if rem < c.lookahead:                            # final approach: aim straight at the goal
            heading_vec = goal - p

        # speed profile
        speed = c.v_max
        if dgoal < c.slow_radius:
            speed = min(speed, max(c.min_speed, c.kp_pos * dgoal))

        # heading
        wz = 0.0
        if dgoal > c.face_goal_radius and float(np.hypot(*heading_vec)) > 1e-6:
            herr = wrap_pi(math.atan2(heading_vec[1], heading_vec[0]) - yaw)
            wz = float(np.clip(c.kp_yaw * herr, -c.w_max, c.w_max))
            if abs(herr) < c.yaw_deadband:
                wz = 0.0
            if abs(herr) > c.turn_in_place_angle:
                speed = 0.0
            else:
                speed *= max(0.0, math.cos(herr))

        v_world = speed * (e / dist)
        return self._pack(v_world, wz, yaw, False, xt, dgoal, prog)

    def _finish(self, yaw, xt, dgoal) -> Command:
        c = self.cfg
        if c.final_yaw is not None:
            err = wrap_pi(c.final_yaw - yaw)
            if abs(err) > c.yaw_tol:
                wz = float(np.clip(c.kp_yaw * err, -c.w_max, c.w_max))
                return self._pack(np.zeros(2), wz, yaw, False, xt, dgoal, 1.0)
        self.finished = True
        return Command(done=True, cross_track=xt, dist_to_goal=dgoal, progress=1.0)

    def _pack(self, v_world, wz, yaw, done, xt, dgoal, prog) -> Command:
        c = self.cfg
        vb = rot2(-yaw) @ v_world                         # world -> body
        k = max(1.0, abs(vb[0]) / c.vx_limit, abs(vb[1]) / c.vy_limit)
        vb = vb / k                                       # same rule as the gait node: keep the direction
        if c.cmd_frame == 'gait_world':
            vx, vy = rot2(wrap_pi(yaw - self._yaw_ref)) @ vb      # body -> gait world (inverse of what the gait does)
        elif c.cmd_frame == 'body':
            vx, vy = vb
        else:
            raise ValueError("cmd_frame must be 'body' or 'gait_world'")
        return Command(float(vx), float(vy), float(wz), done, xt, dgoal, prog)
