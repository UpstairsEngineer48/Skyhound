"""visibility_planner.py - shortest obstacle-avoiding path on the hexacopter's occupancy map (ROS-free).

Why not grid A*?  A* on an 8-connected grid can only move in 45-degree steps, so its "shortest" path is
longer than the true shortest path (up to ~8 %) and needs smoothing afterwards.  The true shortest path
among polygonal obstacles is a polyline whose bends are only at obstacle corners.  So:

  1. inflate the map by the robot footprint (radius + margin)            -> `blocked` mask
  2. take the corners of every obstacle                                    -> graph nodes
        node_mode='hull'    : vertices of each obstacle's CONVEX HULL     (few nodes, slightly longer near concave shapes)
        node_mode='contour' : convex corners of the polygon-approximated outline (exact for concave shapes too)
     every node is pushed ~1.5 cells outward so it lies in free space
  3. two nodes are connected if the straight segment between them is free on the inflated grid
     (checked on the grid itself, so the result is collision-free even when a hull covers free space)
  4. A* (Euclidean heuristic, admissible) on that graph from start to goal. Edges are checked lazily
     (only for expanded nodes) and cached, so building the planner is cheap and queries are fast.

All coordinates are metres in the `map` frame (see coords.py).
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .coords import GridSpec, RobotProfile, HEXAPOD

SQ2 = math.sqrt(2.0)


# --------------------------------------------------------------------------- grid helpers
def inflate_mask(occupied: np.ndarray, radius_m: float, res: float) -> np.ndarray:
    """Dilate a bool mask by a disc of radius_m."""
    r = max(0, int(math.ceil(radius_m / res)))
    if r == 0:
        return occupied.copy()
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
    return cv2.dilate(occupied.astype(np.uint8), k) > 0


def build_blocked(grid: np.ndarray, spec: GridSpec, inflation_m: float, unknown_blocked: bool = True,
                  keep_free: Optional[Sequence[Tuple[float, float, float]]] = None) -> np.ndarray:
    """grid (-1/0/100) -> bool 'robot centre may NOT be here' mask.
    keep_free: [(x, y, radius)] discs forced free AFTER inflation (take-off pad that was never mapped well)."""
    occ = grid >= 50
    if unknown_blocked:
        occ = occ | (grid < 0)
    blocked = inflate_mask(occ, inflation_m, spec.res)
    if keep_free:
        yy, xx = np.ogrid[:spec.h, :spec.w]
        cx, cy = spec.world(xx, yy)
        for x, y, r in keep_free:
            blocked[(cx - x) ** 2 + (cy - y) ** 2 <= r * r] = False
    return blocked


def snap_free(blocked: np.ndarray, spec: GridSpec, xy, max_r_m: float):
    """Nearest free cell centre to xy within max_r_m, or None."""
    ix, iy = spec.cell_i(*xy)
    r = int(math.ceil(max_r_m / spec.res))
    x0, x1, y0, y1 = max(0, ix - r), min(spec.w, ix + r + 1), max(0, iy - r), min(spec.h, iy + r + 1)
    if x0 >= x1 or y0 >= y1:
        return None
    ys, xs = np.nonzero(~blocked[y0:y1, x0:x1])
    if xs.size == 0:
        return None
    d2 = (xs + x0 - ix) ** 2 + (ys + y0 - iy) ** 2
    k = int(np.argmin(d2))
    if math.sqrt(d2[k]) * spec.res > max_r_m + spec.res:
        return None
    cx, cy = spec.world(xs[k] + x0, ys[k] + y0)
    return float(cx), float(cy)


def resample(xy, spacing: float) -> np.ndarray:
    """Resample a polyline every `spacing` m, KEEPING every original vertex (so corners are not cut)."""
    xy = np.asarray(xy, float)
    if len(xy) < 2:
        return xy.copy()
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))])
    if s[-1] < 1e-9:
        return xy[:1].copy()
    q = np.unique(np.concatenate([np.arange(0.0, s[-1], spacing), s]))
    return np.stack([np.interp(q, s, xy[:, 0]), np.interp(q, s, xy[:, 1])], axis=1)


def path_length(xy) -> float:
    xy = np.asarray(xy, float)
    return float(np.hypot(*np.diff(xy, axis=0).T).sum()) if len(xy) > 1 else 0.0


# --------------------------------------------------------------------------- reference grid A* (tests / comparison)
def grid_astar_length(blocked: np.ndarray, spec: GridSpec, a, b) -> Optional[float]:
    """Length [m] of the optimal 8-connected grid path (no corner cutting). Only used to compare against."""
    h, w = blocked.shape
    s, t = spec.cell_i(*a), spec.cell_i(*b)
    if blocked[s[1], s[0]] or blocked[t[1], t[0]]:
        return None
    flat = blocked.ravel().tolist()
    gx, gy = t
    g = {s[1] * w + s[0]: 0.0}
    pq, done = [(0.0, s[1] * w + s[0])], set()
    nb = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (1, 1, SQ2)]
    goal = gy * w + gx
    while pq:
        _, i = heapq.heappop(pq)
        if i in done:
            continue
        if i == goal:
            return g[i] * spec.res
        done.add(i)
        x, y = i % w, i // w
        for dx, dy, c in nb:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < w and 0 <= ny < h):
                continue
            j = ny * w + nx
            if flat[j] or j in done or (dx and dy and (flat[y * w + nx] or flat[ny * w + x])):
                continue
            ng = g[i] + c
            if ng < g.get(j, 1e18):
                g[j] = ng
                ddx, ddy = abs(nx - gx), abs(ny - gy)
                heapq.heappush(pq, (ng + ddx + ddy + (SQ2 - 2) * min(ddx, ddy), j))
    return None


# --------------------------------------------------------------------------- planner
@dataclass
class PlanResult:
    ok: bool
    path: np.ndarray                      # (N, 2) map-frame waypoints, start .. goal (bends only)
    length: float = 0.0
    start: Optional[Tuple[float, float]] = None   # start actually used (snapped into free space)
    goal: Optional[Tuple[float, float]] = None
    message: str = ''
    expanded: int = 0                     # graph nodes expanded by A*
    snapped: List[str] = field(default_factory=list)


class ShortestPathPlanner:
    def __init__(self, grid: np.ndarray, spec: GridSpec, profile: RobotProfile = HEXAPOD, *,
                 node_mode: str = 'contour', unknown_blocked: bool = True, inflate: bool = True,
                 keep_free: Optional[Sequence[Tuple[float, float, float]]] = None,
                 snap_radius: float = 1.0, push_cells: float = 1.5, approx_eps_cells: float = 1.0):
        """grid     : int8 [h, w], -1 unknown / 0 free / 100 occupied (RAW map, not inflated)
        inflate  : set False if `grid` is already inflated (e.g. the drone's /map_inflated)."""
        if node_mode not in ('hull', 'contour'):
            raise ValueError("node_mode must be 'hull' or 'contour'")
        self.spec, self.profile, self.node_mode = spec, profile, node_mode
        self.snap_radius = snap_radius
        self.blocked = build_blocked(grid, spec, profile.inflation if inflate else 0.0, unknown_blocked, keep_free)
        self._step = 0.5 * spec.res
        self.nodes = self._extract_nodes(push_cells, approx_eps_cells)
        self._vis_cache = {}               # node index -> bool array of visible nodes

    # ---- node generation -------------------------------------------------
    def _is_free_xy(self, p) -> bool:
        ix, iy = self.spec.cell_i(p[0], p[1])
        return 0 <= ix < self.spec.w and 0 <= iy < self.spec.h and not self.blocked[iy, ix]

    def _extract_nodes(self, push_cells, eps_cells) -> np.ndarray:
        """Corner nodes of every obstacle polygon, offset outward by a MITRE (constant perpendicular clearance
        delta from both adjacent edges).  A chord between two nodes of a convex obstacle only stays outside it if
        delta exceeds the polygon-approximation error, so delta is raised per polygon (x1, x1.33, x2, x3) until
        every consecutive node pair on that polygon is mutually visible -> each obstacle is fully wrapped."""
        spec = self.spec
        mask = self.blocked.astype(np.uint8)
        if self.node_mode == 'hull':
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            polys = [cv2.approxPolyDP(cv2.convexHull(c), eps_cells, True)[:, 0, :] for c in cnts]
        else:
            pad = np.pad(mask, 1, constant_values=1)           # outside the map counts as blocked
            cnts, _ = cv2.findContours(pad, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
            polys = [cv2.approxPolyDP(c, eps_cells, True)[:, 0, :] - 1 for c in cnts]
        out = []
        for P in polys:
            if len(P) < 3:
                continue
            chain = None
            for k in (1.0, 1.33, 2.0, 3.0):
                chain = self._offset_polygon(P.astype(float), push_cells * k)
                ok = True
                for i, a_ in enumerate(chain):                 # consecutive entries are consecutive vertices
                    b_ = chain[(i + 1) % len(chain)]
                    if a_ is not None and b_ is not None and not self.segment_free(a_, b_):
                        ok = False
                        break
                if ok:
                    break
            out += [c for c in chain if c is not None]
        if not out:
            return np.zeros((0, 2))
        nodes = np.array(out)
        key = np.round(nodes / (0.5 * spec.res)).astype(np.int64)  # de-duplicate
        _, idx = np.unique(key, axis=0, return_index=True)
        return nodes[np.sort(idx)]

    def _offset_polygon(self, P, delta):
        """Per vertex: world-frame node offset outward by `delta` cells (mitred), or None if it is not a convex
        corner / not in free space."""
        spec, n, res = self.spec, len(P), []
        for i in range(n):
            v, a, b = P[i], P[i - 1], P[(i + 1) % n]
            u1, u2 = v - a, v - b
            u1 = u1 / (np.hypot(*u1) or 1.0)
            u2 = u2 / (np.hypot(*u2) or 1.0)
            sv = u1 + u2
            ns = float(np.hypot(*sv))
            if ns < 1e-6:                                       # straight edge: no corner
                res.append(None)
                continue
            sin_half = math.sqrt(max(1e-6, 1.0 - (ns / 2.0) ** 2))
            m = min(delta / sin_half, 4.0 * delta)
            c = v + sv / ns * m
            wx, wy = spec.world(c[0], c[1])
            p = (float(wx), float(wy))
            res.append(p if self._is_free_xy(p) else None)
        return res

    # ---- visibility --------------------------------------------------------
    def segment_free(self, a, b) -> bool:
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = int(math.ceil(float(np.hypot(*(b - a))) / self._step)) + 1
        t = np.linspace(0.0, 1.0, n + 1)[:, None]
        pts = a + t * (b - a)
        ix, iy = self.spec.cell(pts[:, 0], pts[:, 1])
        if not self.spec.inside(ix, iy).all():
            return False
        return not self.blocked[iy, ix].any()

    def _visible_from(self, p, targets: np.ndarray) -> np.ndarray:
        """bool[len(targets)]: is the segment p -> target free?  (vectorised)"""
        if len(targets) == 0:
            return np.zeros(0, bool)
        d = targets - p
        dist = np.hypot(d[:, 0], d[:, 1])
        S = int(math.ceil(dist.max() / self._step)) + 2
        t = np.linspace(0.0, 1.0, S)[None, :, None]                    # (1, S, 1)
        pts = p + t * d[:, None, :]                                      # (T, S, 2)
        ix, iy = self.spec.cell(pts[..., 0], pts[..., 1])
        inside = self.spec.inside(ix, iy)
        occ = self.blocked[np.clip(iy, 0, self.spec.h - 1), np.clip(ix, 0, self.spec.w - 1)]
        return inside.all(axis=1) & ~occ.any(axis=1)

    def _node_vis(self, i: int) -> np.ndarray:
        v = self._vis_cache.get(i)
        if v is None:
            v = self._visible_from(self.nodes[i], self.nodes)
            v[i] = False
            self._vis_cache[i] = v
        return v

    # ---- queries -------------------------------------------------------------
    def _prepare_endpoint(self, p, label, snapped):
        p = (float(p[0]), float(p[1]))
        if self._is_free_xy(p):
            return p
        q = snap_free(self.blocked, self.spec, p, self.snap_radius)
        if q is not None:
            snapped.append(f'{label} ({p[0]:.2f},{p[1]:.2f}) was inside an inflated obstacle -> moved to ({q[0]:.2f},{q[1]:.2f})')
        return q

    def plan(self, start, goal) -> PlanResult:
        snapped: List[str] = []
        s = self._prepare_endpoint(start, 'start', snapped)
        g = self._prepare_endpoint(goal, 'goal', snapped)
        if s is None or g is None:
            return PlanResult(False, np.zeros((0, 2)), message='start or goal is blocked and no free cell is nearby', snapped=snapped)
        sa, ga = np.array(s), np.array(g)
        if self.segment_free(sa, ga):
            return PlanResult(True, np.array([sa, ga]), float(np.hypot(*(ga - sa))), s, g, 'direct line of sight', 0, snapped)

        N = len(self.nodes)
        S, G = N, N + 1                                   # temporary node ids
        pos = lambda i: self.nodes[i] if i < N else (sa if i == S else ga)
        vis_goal = self._visible_from(ga, self.nodes)     # nodes that can see the goal
        dist_goal = np.hypot(*(self.nodes - ga).T) if N else np.zeros(0)
        h = lambda i: float(np.hypot(*(pos(i) - ga)))
        best, parent, pq, closed, expanded = {S: 0.0}, {S: -1}, [(h(S), S)], set(), 0
        while pq:
            _, u = heapq.heappop(pq)
            if u in closed:
                continue
            closed.add(u)
            expanded += 1
            if u == G:
                break
            pu = pos(u)
            if u == S:
                nbr = np.nonzero(self._visible_from(sa, self.nodes))[0].tolist()
                cand = [(j, float(np.hypot(*(self.nodes[j] - sa)))) for j in nbr]
            else:
                nbr = np.nonzero(self._node_vis(u))[0].tolist()
                cand = [(j, float(np.hypot(*(self.nodes[j] - pu)))) for j in nbr]
                if vis_goal[u]:
                    cand.append((G, float(dist_goal[u])))
            for j, c in cand:
                if j in closed:
                    continue
                ng = best[u] + c
                if ng < best.get(j, 1e18):
                    best[j], parent[j] = ng, u
                    heapq.heappush(pq, (ng + h(j), j))
        if G not in parent:
            return PlanResult(False, np.zeros((0, 2)), start=s, goal=g, message='no path (goal unreachable)', expanded=expanded, snapped=snapped)
        out, i = [], G
        while i != -1:
            out.append(pos(i))
            i = parent[i]
        path = np.array(out[::-1])
        return PlanResult(True, path, path_length(path), s, g, 'ok', expanded, snapped)

    def plan_through(self, start, goals: Sequence[Tuple[float, float]], return_home: bool = False):
        """Visit `goals` in the given order. -> (PlanResult with the joined path, per-leg results)."""
        legs, cur = [], start
        seq = list(goals) + ([start] if return_home else [])
        for g in seq:
            r = self.plan(cur, g)
            legs.append(r)
            if r.ok:
                cur = r.goal
        ok = all(r.ok for r in legs)
        pts = [legs[0].path] + [r.path[1:] for r in legs[1:] if r.ok] if legs and legs[0].ok else [r.path for r in legs if r.ok]
        path = np.vstack(pts) if pts else np.zeros((0, 2))
        return PlanResult(ok, path, path_length(path), message='ok' if ok else 'some legs failed'), legs

    def plan_tour(self, start, goals: Sequence[Tuple[float, float]], return_home: bool = True):
        """Nearest-neighbour tour using TRUE path lengths (not straight-line). Unreachable goals are skipped.
        -> (PlanResult, visit_order [goal indices], skipped [goal indices])"""
        todo, cur, order, skipped, legs = list(range(len(goals))), tuple(start), [], [], []
        while todo:
            cands = [(self.plan(cur, goals[i]), i) for i in todo]
            ok = [(r, i) for r, i in cands if r.ok]
            skipped += [i for r, i in cands if not r.ok]
            if not ok:
                break
            r, i = min(ok, key=lambda t: t[0].length)
            legs.append(r)
            order.append(i)
            todo = [j for j in todo if j != i and j not in skipped]
            cur = r.goal
        if return_home and legs:
            r = self.plan(cur, start)
            if r.ok:
                legs.append(r)
        if not legs:
            return PlanResult(False, np.zeros((0, 2)), message='nothing reachable'), [], skipped
        path = np.vstack([legs[0].path] + [r.path[1:] for r in legs[1:]])
        return PlanResult(True, path, path_length(path), message=f'{len(order)} goals'), order, skipped
