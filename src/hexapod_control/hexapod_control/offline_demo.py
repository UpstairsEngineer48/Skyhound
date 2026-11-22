"""offline_demo.py - plan + simulate the hexapod without ROS/Gazebo and draw the result.

    python3 -m hexapod_control.offline_demo --map ~/hexacopter_map.yaml --victims ~/victims.json --out demo.png
    python3 -m hexapod_control.offline_demo --sdf hexacopter.sdf --out demo.png          # map rasterised from the world

Prints path lengths (visibility graph vs 8-connected grid A*), time to walk the tour on the gait model,
cross-track error and the minimum clearance between the robot centre and the real (un-inflated) obstacles.
"""
from __future__ import annotations

import argparse
import json
import os
import tempfile

import cv2
import numpy as np

from .controller_core import ControllerConfig, HexapodController
from .coords import HEXAPOD, DRONE, PROFILES
from .gait_model import GaitModel
from .map_io import load_map_yaml
from .sdf_to_map import main as sdf_main
from .visibility_planner import ShortestPathPlanner, grid_astar_length, path_length


def simulate(path, start_pose, cfg, t_max=1500.0, seed=0):
    ctl = HexapodController(cfg)
    sim = GaitModel(*start_pose, frame='body' if cfg.cmd_frame == 'body' else 'world', seed=seed)
    ctl.set_path(path, from_pose=sim.pose)
    trace, xt, t, nxt = [], 0.0, 0.0, 0.0
    done = False
    while t < t_max and not done:
        if t >= nxt:
            c = ctl.update(*sim.pose)
            sim.command(c.vx, c.vy, c.wz)
            xt, nxt, done = max(xt, c.cross_track), nxt + 0.05, c.done
        sim.step()
        t += sim.dt
        trace.append(sim.pose[:2])
    return np.array(trace), t, xt, done


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--map')
    ap.add_argument('--sdf')
    ap.add_argument('--victims')
    ap.add_argument('--out', default='hexapod_control_demo.png')
    ap.add_argument('--robot', default='hexapod', choices=list(PROFILES))
    ap.add_argument('--start', nargs=2, type=float, default=[0.0, 0.0])
    ap.add_argument('--yaw', type=float, default=0.0)
    ap.add_argument('--mode', default='contour', choices=['contour', 'hull'])
    ap.add_argument('--no-plot', action='store_true')
    a = ap.parse_args(argv)

    victims = []
    if a.sdf:
        tmp = os.path.join(tempfile.mkdtemp(), 'map')
        sdf_main([a.sdf, tmp])
        a.map, a.victims = tmp + '.yaml', tmp + '_victims.json'
    g, spec = load_map_yaml(a.map)
    if a.victims:
        victims = [(v['x'], v['y'], v.get('colour', '?')) for v in json.load(open(a.victims))]
    P = ShortestPathPlanner(g, spec, PROFILES[a.robot], node_mode=a.mode, keep_free=[(*a.start, 1.0)])
    goals = [(x, y) for x, y, _ in victims]
    r, order, skipped = P.plan_tour(a.start, goals, return_home=True)
    print(f'{len(P.nodes)} graph nodes, inflation {P.profile.inflation:.2f} m')
    print(f'tour: {len(order)}/{len(goals)} victims, {r.length:.1f} m  (skipped: {skipped})')
    vis_len = grid_len = 0.0
    for x, y in goals:
        q = P.plan(a.start, (x, y))
        ga = grid_astar_length(P.blocked, spec, q.start, q.goal) if q.ok else None
        if q.ok and ga:
            vis_len, grid_len = vis_len + q.length, grid_len + ga
    print(f'start->each victim: visibility graph {vis_len:.1f} m vs grid A* {grid_len:.1f} m '
          f'({100 * (1 - vis_len / grid_len):.1f} % shorter)')

    cfg = ControllerConfig()
    trace, t, xt, done = simulate(r.path, (*a.start, a.yaw), cfg)
    ix, iy = spec.cell(trace[:, 0], trace[:, 1])
    dist = cv2.distanceTransform((g < 50).astype(np.uint8), cv2.DIST_L2, 5) * spec.res
    print(f'walked the tour in {t:.0f} s ({"done" if done else "NOT finished"}), max cross-track {xt:.3f} m, '
          f'min clearance to real obstacles {dist[iy, ix].min():.2f} m (robot radius {P.profile.radius:.2f} m)')
    if a.no_plot:
        return
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    x0, y0, x1, y1 = spec.extent
    fig, ax = plt.subplots(figsize=(13, 8))
    img = np.where(P.blocked, 0.80, 1.0)
    img[g >= 50] = 0.25
    ax.imshow(img, cmap='gray', vmin=0, vmax=1, origin='lower', extent=(x0, x1, y0, y1))
    ax.plot(*P.nodes.T, '.', ms=3, c='orange', label=f'graph nodes ({len(P.nodes)})')
    ax.plot(*r.path.T, '-', c='tab:blue', lw=2, label=f'planned tour {r.length:.1f} m')
    ax.plot(*trace.T, '-', c='tab:red', lw=1, label=f'simulated hexapod ({t:.0f} s)')
    colours = {'red': 'r', 'green': 'g', 'blue': 'b'}
    for i, (x, y, c) in enumerate(victims):
        ax.plot(x, y, 's', c=colours.get(c, 'k'), ms=7)
    for k, i in enumerate(order):
        ax.annotate(str(k + 1), goals[i], textcoords='offset points', xytext=(4, 4), fontsize=8)
    ax.plot(*a.start, 'k*', ms=14, label='start')
    ax.set_aspect('equal')
    ax.set_xlabel('x [m] (map)')
    ax.set_ylabel('y [m] (map)')
    ax.legend(loc='upper left', bbox_to_anchor=(1.01, 1.0))
    ax.set_title('Shortest path (visibility graph on the inflated map) and simulated walk')
    fig.tight_layout()
    fig.savefig(a.out, dpi=110)
    print('saved', a.out)


if __name__ == '__main__':
    main()
