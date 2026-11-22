"""sdf_to_map.py - rasterise the obstacles / victims of a Gazebo .sdf world into the saved-map format.

Lets you test the planner without flying the sweep: it produces a ground-truth hexacopter_map.{pgm,yaml}
(+ victims.json) from hexacopter.sdf.   usage:
    python3 -m hexapod_control.sdf_to_map hexacopter.sdf out_prefix [x_min y_min x_max y_max res]
"""
from __future__ import annotations

import json
import math
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from .coords import GridSpec
from .map_io import save_map


def _floats(t):
    return [float(v) for v in t.text.split()]


def parse_world(sdf_path):
    """-> obstacles [(kind, x, y, yaw, dims)], victims [(colour, x, y)]  (obstacles = models named obstacle_*)."""
    root = ET.parse(sdf_path).getroot()
    obstacles, victims = [], []
    for m in root.iter('model'):
        name, pose = m.get('name', ''), m.find('pose')
        if pose is None:
            continue
        x, y, _, _, _, yaw = _floats(pose)
        if name.startswith('victim_'):
            victims.append((name.split('_')[1], x, y))
        elif name.startswith('obstacle_'):
            col = m.find('.//collision/geometry')
            if col.find('box') is not None:
                sx, sy, _ = _floats(col.find('box/size'))
                obstacles.append(('box', x, y, yaw, (sx, sy)))
            elif col.find('cylinder') is not None:
                obstacles.append(('cyl', x, y, yaw, (float(col.find('cylinder/radius').text),)))
    return obstacles, victims


def rasterise(obstacles, spec: GridSpec):
    g = np.zeros((spec.h, spec.w), np.uint8)
    S = 16                                                    # sub-pixel precision for fillPoly
    to_px = lambda p: np.round(np.array([(p[0] - spec.ox) / spec.res, (p[1] - spec.oy) / spec.res]) * S).astype(np.int32)
    for kind, x, y, yaw, d in obstacles:
        if kind == 'box':
            c, s = math.cos(yaw), math.sin(yaw)
            pts = [(x + c * dx - s * dy, y + s * dx + c * dy)
                   for dx, dy in ((-d[0] / 2, -d[1] / 2), (d[0] / 2, -d[1] / 2), (d[0] / 2, d[1] / 2), (-d[0] / 2, d[1] / 2))]
            cv2.fillPoly(g, [np.array([to_px(p) for p in pts])], 1, shift=4)
        else:
            cv2.circle(g, tuple(int(v) for v in to_px((x, y))), int(round(d[0] / spec.res * S)), 1, -1, shift=4)
    return np.where(g > 0, 100, 0).astype(np.int8)


def main(argv=None):
    a = sys.argv[1:] if argv is None else argv
    sdf, prefix = a[0], a[1]
    x0, y0, x1, y1, res = (float(v) for v in a[2:7]) if len(a) >= 7 else (-1.0, -7.0, 17.0, 7.0, 0.05)
    spec = GridSpec(res, x0, y0, int(round((x1 - x0) / res)), int(round((y1 - y0) / res)))
    obs, vic = parse_world(sdf)
    save_map(rasterise(obs, spec), spec, prefix)
    json.dump([{'colour': c, 'x': x, 'y': y} for c, x, y in vic], open(prefix + '_victims.json', 'w'), indent=1)
    print(f'{len(obs)} obstacles, {len(vic)} victims -> {prefix}.pgm/.yaml/_victims.json')


if __name__ == '__main__':
    main()
