import math
import numpy as np
import pytest

from hexapod_control.coords import SE2, Frame, GridSpec, HEXAPOD, wrap_pi, quat_to_yaw, yaw_to_quat
from hexapod_control.visibility_planner import ShortestPathPlanner, grid_astar_length, path_length
from hexapod_control.controller_core import ControllerConfig, HexapodController
from hexapod_control.gait_model import GaitModel
from hexapod_control.map_io import save_map, load_map_yaml

SPEC = GridSpec(0.05, -1.0, -7.0, 360, 280)


def world(boxes=(), cyls=()):
    g = np.zeros((SPEC.h, SPEC.w), np.int8)
    for x0, y0, x1, y1 in boxes:
        ix0, iy0 = SPEC.cell_i(x0, y0)
        ix1, iy1 = SPEC.cell_i(x1, y1)
        g[iy0:iy1, ix0:ix1] = 100
    return g


# ---------------- coordinates
def test_se2_roundtrip():
    T = SE2(1.0, -2.0, 0.7)
    p = np.array([[0.3, 0.4], [-1.0, 2.0]])
    assert np.allclose(T.inverse().apply(T.apply(p)), p)
    assert np.allclose(T.compose(T.inverse()).apply([1, 1]), [1, 1])


def test_quat_yaw():
    for a in (-3.0, -0.5, 0.0, 1.2, 3.0):
        assert abs(wrap_pi(quat_to_yaw(*yaw_to_quat(a)) - a)) < 1e-9


def test_grid_cell_centre_roundtrip():
    ix, iy = 17, 203
    x, y = SPEC.world(ix, iy)
    assert SPEC.cell_i(float(x), float(y)) == (ix, iy)


def test_frame_offset():
    f = Frame(SE2(2.0, 1.0, math.pi / 2))
    x, y, yaw = f.pose_in_map(1.0, 0.0, 0.0)
    assert (round(x, 6), round(y, 6), round(yaw, 6)) == (2.0, 2.0, round(math.pi / 2, 6))


def test_map_roundtrip(tmp_path):
    g = world([(3, -1, 4, 1)])
    save_map(g, SPEC, str(tmp_path / 'm'))
    g2, s2 = load_map_yaml(str(tmp_path / 'm.yaml'))
    assert s2 == SPEC and (g2 == g).all()


# ---------------- planner
def test_direct_line_when_free():
    P = ShortestPathPlanner(world(), SPEC, HEXAPOD)
    r = P.plan((0, 0), (10, 3))
    assert r.ok and len(r.path) == 2 and abs(r.length - math.hypot(10, 3)) < 1e-6


@pytest.mark.parametrize('mode', ['contour', 'hull'])
def test_wall_detour_is_collision_free_and_beats_grid_astar(mode):
    g = world([(5, -3, 5.4, 3)])                       # wall 6 m long across the way
    P = ShortestPathPlanner(g, SPEC, HEXAPOD, node_mode=mode)
    r = P.plan((0, 0), (10, 0))
    assert r.ok and len(r.path) >= 3
    for a, b in zip(r.path[:-1], r.path[1:]):
        assert P.segment_free(a, b)
    off = HEXAPOD.inflation
    ga = grid_astar_length(P.blocked, SPEC, r.start, r.goal)
    assert r.length <= ga + 1e-6
    assert r.length < ga * 0.995 or abs(r.length - ga) < 0.2
    # symmetric obstacle -> bend should sit near the wall end, within a few cells of the inflated corner
    k = int(np.argmax(np.abs(r.path[:, 1])))
    assert abs(abs(r.path[k, 1]) - (3 + off)) < 0.25


def test_path_never_enters_inflated_obstacles_many_queries():
    rng = np.random.default_rng(1)
    boxes = [(rng.uniform(1, 14), rng.uniform(-5, 4), 0, 0) for _ in range(15)]
    boxes = [(x, y, x + rng.uniform(.3, 1.2), y + rng.uniform(.3, 1.2)) for x, y, _, _ in boxes]
    P = ShortestPathPlanner(world(boxes), SPEC, HEXAPOD, keep_free=[(0, 0, 1.0)])
    n = 0
    for _ in range(25):
        a, b = rng.uniform([0, -5], [15, 5], 2), rng.uniform([0, -5], [15, 5], 2)
        r = P.plan(a, b)
        if not r.ok:
            continue
        n += 1
        d = np.hypot(*np.diff(r.path, axis=0).T)
        assert all(P.segment_free(p, q) for p, q in zip(r.path[:-1], r.path[1:]))
        ga = grid_astar_length(P.blocked, SPEC, r.start, r.goal)
        if ga:
            assert r.length <= ga * 1.001 + 0.05
    assert n > 10


def test_unreachable_goal():
    g = world([(8, -7, 8.3, 7)])                        # wall spanning the whole map height
    r = ShortestPathPlanner(g, SPEC, HEXAPOD).plan((0, 0), (12, 0))
    assert not r.ok


def test_goal_inside_obstacle_is_snapped():
    g = world([(5, -1, 6, 1)])
    r = ShortestPathPlanner(g, SPEC, HEXAPOD).plan((0, 0), (5.5, 0))
    assert r.ok and r.snapped


def test_gap_too_narrow_for_robot():
    g = world([(5, -7, 5.4, -0.3), (5, 0.3, 5.4, 7)])   # 0.6 m gap < 2*0.40 inflation
    assert not ShortestPathPlanner(g, SPEC, HEXAPOD).plan((0, 0), (10, 0)).ok
    g = world([(5, -7, 5.4, -0.6), (5, 0.6, 5.4, 7)])   # 1.2 m gap: fits
    assert ShortestPathPlanner(g, SPEC, HEXAPOD).plan((0, 0), (10, 0)).ok


def test_tour_orders_by_true_distance():
    P = ShortestPathPlanner(world([(5, -3, 5.4, 3)]), SPEC, HEXAPOD)
    r, order, skipped = P.plan_tour((0, 0), [(10, 0), (3, 0)], return_home=True)
    assert order == [1, 0] and not skipped and r.ok


# ---------------- controller
def run(path, pose, cfg, t_max=300.0, seed=0):
    ctl = HexapodController(cfg)
    sim = GaitModel(*pose, frame='body' if cfg.cmd_frame == 'body' else 'world', seed=seed)
    ctl.set_path(path, from_pose=sim.pose)
    t, xt, c = 0.0, 0.0, None
    while t < t_max:
        if round(t / 0.01) % 5 == 0:
            c = ctl.update(*sim.pose)
            sim.command(c.vx, c.vy, c.wz)
            xt = max(xt, c.cross_track)
            if c.done:
                break
        sim.step()
        t += 0.01
    return sim, c, t, xt


@pytest.mark.parametrize('frame,yaw0', [('body', 0.0), ('body', 2.5), ('gait_world', 0.0), ('gait_world', -2.0)])
def test_controller_follows_L_path(frame, yaw0):
    path = [(0, 0), (3, 0), (3, 2)]
    sim, c, t, xt = run(path, (0, 0, yaw0), ControllerConfig(cmd_frame=frame))
    assert c.done
    assert math.hypot(sim.x - 3, sim.y - 2) < 0.15
    assert xt < 0.15


def test_controller_goto_behind_robot_turns_first():
    ctl = HexapodController(ControllerConfig())
    ctl.go_to(-2.0, 0.0, (0.0, 0.0, 0.0))
    c = ctl.update(0.0, 0.0, 0.0)
    assert c.vx == 0.0 and abs(c.wz) > 0.3             # turns on the spot first


def test_commands_inside_gait_limits():
    ctl = HexapodController(ControllerConfig())
    ctl.set_path([(0, 0), (5, 5)])
    for yaw in np.linspace(-3, 3, 13):
        c = ctl.update(0.0, 0.0, yaw)
        assert abs(c.vx) <= 0.15 + 1e-9 and abs(c.vy) <= 0.10 + 1e-9 and abs(c.wz) <= 0.6 + 1e-9


def test_zero_when_idle_and_after_done():
    ctl = HexapodController()
    c = ctl.update(0, 0, 0)
    assert (c.vx, c.vy, c.wz) == (0, 0, 0)
    ctl.set_path([(0, 0), (0.05, 0)])
    assert ctl.update(0.05, 0, 0).done


def test_final_yaw():
    cfg = ControllerConfig()
    ctl = HexapodController(cfg)
    ctl.go_to(1.0, 0.0, (0, 0, 0), yaw=math.pi / 2)
    sim = GaitModel(0, 0, 0)
    t, c = 0.0, None
    while t < 120:
        if round(t / 0.01) % 5 == 0:
            c = ctl.update(*sim.pose)
            sim.command(c.vx, c.vy, c.wz)
            if c.done:
                break
        sim.step()
        t += 0.01
    assert c.done and abs(wrap_pi(sim.yaw - math.pi / 2)) < 0.15
