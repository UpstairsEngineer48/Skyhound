"""coords.py - the one coordinate-system definition shared by the hexapod and the hexacopter.

FRAMES (all right-handed, metres, radians)
  map    World frame == Gazebo world frame. +x forward/east, +y left/north, +z up.
         Yaw is measured CCW from +x and wrapped to (-pi, pi]. Everything that is planned lives here.
  odom   Whatever a robot's odometry reports. For the hexacopter it equals map (it spawns at the origin).
         For the hexapod it is Gazebo's /odom; if that is relative to the spawn pose, give the spawn pose
         as `map_T_odom` (x, y, yaw) and every pose is converted with `Frame.pose_in_map`.
  body   Robot frame: +x the way the robot faces, +y to its left. cmd_vel is expressed here
         (or in the "gait world" frame, see controller_core.py).

OCCUPANCY GRID (same as the hexacopter mapper / nav_msgs/OccupancyGrid)
  values: -1 unknown, 0 free, 100 occupied.   array shape [h, w], row = iy (y), column = ix (x).
  origin (ox, oy) is the lower-left CORNER of cell (0, 0); cell (ix, iy) covers
  [ox + ix*res, ox + (ix+1)*res) x [oy + iy*res, oy + (iy+1)*res); its centre is +0.5 cell.
  Saved .pgm files are written top-row-first (image row 0 = largest y); map_io flips them back.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

TWO_PI = 2.0 * math.pi


def wrap_pi(a):
    """Wrap an angle (scalar or ndarray) to (-pi, pi]."""
    return np.arctan2(np.sin(a), np.cos(a)) if isinstance(a, np.ndarray) else math.atan2(math.sin(a), math.cos(a))


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def yaw_to_quat(yaw: float):
    """-> (x, y, z, w)"""
    return 0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw)


# --------------------------------------------------------------------------- SE(2)
@dataclass(frozen=True)
class SE2:
    """Planar rigid transform  parent_T_child: p_parent = R(yaw) p_child + (x, y)."""
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def apply(self, pts):
        """child -> parent for a point (2,) or an array (N, 2)."""
        p = np.asarray(pts, float)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        R = np.array([[c, -s], [s, c]])
        return p @ R.T + np.array([self.x, self.y])

    def inverse(self) -> "SE2":
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return SE2(-(c * self.x + s * self.y), -(-s * self.x + c * self.y), wrap_pi(-self.yaw))

    def compose(self, other: "SE2") -> "SE2":
        """self * other  (apply `other` first)."""
        px, py = self.apply(np.array([other.x, other.y]))
        return SE2(float(px), float(py), wrap_pi(self.yaw + other.yaw))


@dataclass(frozen=True)
class Frame:
    """map_T_odom for one robot. Identity by default (odometry already in the map frame)."""
    map_T_odom: SE2 = SE2()

    def pose_in_map(self, x: float, y: float, yaw: float):
        p = self.map_T_odom.apply(np.array([x, y]))
        return float(p[0]), float(p[1]), wrap_pi(yaw + self.map_T_odom.yaw)


def rot2(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def world_to_body(v_world, yaw: float):
    """Rotate a world-frame vector into the body frame of a robot with heading `yaw`."""
    return rot2(-yaw) @ np.asarray(v_world, float)


def body_to_world(v_body, yaw: float):
    return rot2(yaw) @ np.asarray(v_body, float)


# --------------------------------------------------------------------------- grid
@dataclass(frozen=True)
class GridSpec:
    res: float
    ox: float
    oy: float
    w: int
    h: int

    @classmethod
    def from_info(cls, info):
        """From nav_msgs/MapMetaData."""
        return cls(info.resolution, info.origin.position.x, info.origin.position.y, int(info.width), int(info.height))

    def cell(self, x, y):
        """world -> (ix, iy). Accepts scalars or arrays."""
        return (np.floor((np.asarray(x) - self.ox) / self.res).astype(int),
                np.floor((np.asarray(y) - self.oy) / self.res).astype(int))

    def cell_i(self, x: float, y: float):
        return int(math.floor((x - self.ox) / self.res)), int(math.floor((y - self.oy) / self.res))

    def world(self, ix, iy):
        """cell -> world position of the cell CENTRE."""
        return self.ox + (np.asarray(ix) + 0.5) * self.res, self.oy + (np.asarray(iy) + 0.5) * self.res

    def inside(self, ix, iy):
        ix, iy = np.asarray(ix), np.asarray(iy)
        return (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)

    @property
    def extent(self):
        """(x_min, y_min, x_max, y_max)"""
        return self.ox, self.oy, self.ox + self.w * self.res, self.oy + self.h * self.res


# --------------------------------------------------------------------------- robots
@dataclass(frozen=True)
class RobotProfile:
    """What the planner needs to know about a robot.  Obstacles are grown by radius + margin."""
    name: str
    radius: float                 # circumscribed footprint radius [m]
    margin: float                 # extra safety clearance [m]
    cruise_z: Optional[float]     # flight altitude for the drone, None for a ground robot

    @property
    def inflation(self) -> float:
        return self.radius + self.margin


# Hexapod: hip mount radius 0.09 m + L2 + L3 = 0.23 m  ->  feet can reach ~0.32 m from the centre.
HEXAPOD = RobotProfile('hexapod', radius=0.33, margin=0.07, cruise_z=None)
# Drone: the mission already inflates by 0.35 m (hexacopter_control mapper `inflate_radius`) and flies at 2 m.
DRONE = RobotProfile('drone', radius=0.35, margin=0.0, cruise_z=2.0)
PROFILES = {p.name: p for p in (HEXAPOD, DRONE)}


def xy_to_xyz(path_xy, z: float):
    """Lift a planar path to 3-D for the drone (constant altitude)."""
    p = np.asarray(path_xy, float)
    return np.column_stack([p, np.full(len(p), float(z))])
