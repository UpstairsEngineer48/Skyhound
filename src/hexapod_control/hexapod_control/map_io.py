"""map_io.py - load/save the occupancy map written by the hexacopter mapper (ROS-free)."""
from __future__ import annotations

import os
import re

import cv2
import numpy as np

from .coords import GridSpec


def _parse_yaml(path):
    """Tiny parser for the flat map_server yaml that hexa_common.save_map writes (no PyYAML needed)."""
    d = {}
    for line in open(path):
        line = line.split('#')[0].strip()
        if ':' not in line:
            continue
        k, v = [s.strip() for s in line.split(':', 1)]
        if v.startswith('['):
            d[k] = [float(t) for t in re.findall(r'-?\d+\.?\d*(?:e-?\d+)?', v)]
        else:
            try:
                d[k] = float(v)
            except ValueError:
                d[k] = v
    return d


def load_map_yaml(yaml_path):
    """-> (grid int8 [h, w] with -1/0/100, GridSpec). Works with the files hexa_common.save_map writes."""
    yaml_path = os.path.expanduser(yaml_path)
    m = _parse_yaml(yaml_path)
    img = cv2.imread(os.path.join(os.path.dirname(yaml_path), str(m['image'])), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f"cannot read map image referenced by {yaml_path}")
    img = img[::-1]                                   # pgm is top-row-first, grid row 0 is the lowest y
    p = (255 - img.astype(float)) / 255.0 if not m.get('negate', 0) else img.astype(float) / 255.0
    occ_t, free_t = m.get('occupied_thresh', 0.65), m.get('free_thresh', 0.25)
    g = np.full(img.shape, -1, np.int8)
    g[p > occ_t] = 100
    g[p < free_t] = 0
    ox, oy = m['origin'][0], m['origin'][1]
    return g, GridSpec(float(m['resolution']), float(ox), float(oy), img.shape[1], img.shape[0])


def grid_from_msg(msg):
    """nav_msgs/OccupancyGrid -> (grid int8 [h, w], GridSpec)."""
    spec = GridSpec.from_info(msg.info)
    return np.array(msg.data, np.int8).reshape(spec.h, spec.w), spec


def save_map(g, spec, prefix):
    """Same format as hexacopter_control.hexa_common.save_map."""
    img = np.full(g.shape, 205, np.uint8)
    img[g == 0], img[g >= 50] = 254, 0
    cv2.imwrite(prefix + '.pgm', img[::-1])
    name = os.path.basename(prefix)
    with open(prefix + '.yaml', 'w') as f:
        f.write(f'image: {name}.pgm\nmode: trinary\nresolution: {spec.res}\n'
                f'origin: [{spec.ox}, {spec.oy}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
