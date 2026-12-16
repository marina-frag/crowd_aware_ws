"""Offline launch helper: derive simulator geometry and configs from the real URDF.
No ROS publishers or planner implementation live here.
"""
from pathlib import Path
import copy
import math
import random
import re
import struct
import xml.etree.ElementTree as ET
import numpy as np
import xacro
import yaml
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))
from configuration import load_configuration, load_scenario_defaults


class RosParamDumper(yaml.SafeDumper):
    # rcl_yaml_param_parser rejects aliases even though they are valid YAML.
    def ignore_aliases(self, data):
        return True


def dump_yaml(data):
    return yaml.dump(data, Dumper=RosParamDumper)


SCENARIO_NAME = re.compile(r'^[a-z][a-z0-9_]*$')


def _finite_numbers(value, length, label):
    if not isinstance(value, list) or len(value) != length:
        raise ValueError(f'{label} must be a list of {length} numbers')
    try:
        result = [float(item) for item in value]
    except (TypeError, ValueError) as error:
        raise ValueError(f'{label} must contain only numbers') from error
    if not all(math.isfinite(item) for item in result):
        raise ValueError(f'{label} must contain only finite numbers')
    return result


def _asset_path(root, value, label):
    if not isinstance(value, str) or not value:
        raise ValueError(f'scenario.{label} must be a non-empty filename')
    relative = Path(value)
    if relative.is_absolute() or len(relative.parts) != 1 or relative.name != value:
        raise ValueError(f'scenario.{label} must be a filename within {root.name}/')
    path = (root/value).resolve()
    if path.parent != root.resolve() or not path.is_file():
        raise ValueError(f'scenario.{label} does not exist: {path}')
    return path


def _load_scenario(package_root, scenario, scenario_config=None, experiment=None):
    package_root = Path(package_root).resolve()
    if scenario_config:
        config_path = Path(scenario_config).resolve()
        requested_name = None
    elif isinstance(scenario, (str, Path)) and (Path(str(scenario)).suffix == '.yaml' or
                                                len(Path(str(scenario)).parts) > 1):
        config_path = Path(scenario).resolve()
        requested_name = None
    else:
        requested_name = str(scenario)
        if not SCENARIO_NAME.fullmatch(requested_name):
            raise ValueError(f'Invalid scenario name {requested_name!r}')
        config_path = package_root/'config/scenarios'/f'{requested_name}.yaml'
    if not config_path.is_file():
        available = sorted(path.stem for path in (package_root/'config/scenarios').glob('*.yaml'))
        raise ValueError(f'Unknown scenario {scenario!r}; available scenarios: {available}')
    document = yaml.safe_load(config_path.read_text())
    if not isinstance(document, dict) or not isinstance(document.get('scenario'), dict):
        raise ValueError(f'{config_path}: missing scenario mapping')
    config = load_scenario_defaults(package_root, document['scenario'], experiment)
    name = config.get('name')
    if not isinstance(name, str) or not SCENARIO_NAME.fullmatch(name):
        raise ValueError(f'{config_path}: scenario.name is invalid')
    if requested_name and name != requested_name:
        raise ValueError(f'{config_path}: scenario.name must be {requested_name!r}')
    config['_config_path'] = config_path
    config['_world_path'] = _asset_path(package_root/'worlds', config.get('world'), 'world')
    config['_agents_path'] = _asset_path(package_root/'scenarios', config.get('agents'), 'agents')

    robot = config.get('robot')
    if not isinstance(robot, dict):
        raise ValueError(f'{config_path}: scenario.robot must be a mapping')
    robot['initial_pose'] = _finite_numbers(
        robot.get('initial_pose'), 3, f'{config_path}: scenario.robot.initial_pose')
    path = robot.get('path_xy')
    if not isinstance(path, list) or len(path) < 2:
        raise ValueError(f'{config_path}: scenario.robot.path_xy needs at least two points')
    robot['path_xy'] = [
        _finite_numbers(point, 2, f'{config_path}: scenario.robot.path_xy[{index}]')
        for index, point in enumerate(path)]
    if robot['path_xy'][0] != robot['initial_pose'][:2]:
        raise ValueError(f'{config_path}: path_xy must start at robot.initial_pose x,y')

    intended = config.get('intended_user')
    if not isinstance(intended, dict) or not isinstance(intended.get('enabled'), bool):
        raise ValueError(f'{config_path}: scenario.intended_user.enabled must be boolean')
    if not isinstance(intended.get('agent_name'), str):
        raise ValueError(f'{config_path}: scenario.intended_user.agent_name must be a string')
    if intended['enabled'] != bool(intended['agent_name']):
        raise ValueError(
            f'{config_path}: enabled intended_user requires exactly one non-empty agent_name')

    evaluation = config.get('evaluation')
    if not isinstance(evaluation, dict):
        raise ValueError(f'{config_path}: scenario.evaluation must be a mapping')
    for key in ('timeout', 'goal_tolerance', 'personal_space'):
        try:
            evaluation[key] = float(evaluation[key])
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f'{config_path}: evaluation.{key} must be a number') from error
        if not math.isfinite(evaluation[key]) or evaluation[key] <= 0.0:
            raise ValueError(f'{config_path}: evaluation.{key} must be positive and finite')
    return config


def _load_agents(path, intended_user):
    document = yaml.safe_load(Path(path).read_text())
    try:
        parameters = document['hunav_loader']['ros__parameters']
        names = parameters['agents']
    except (KeyError, TypeError) as error:
        raise ValueError(f'{path}: expected hunav_loader.ros__parameters.agents') from error
    if not isinstance(names, list) or not all(isinstance(name, str) and name for name in names):
        raise ValueError(f'{path}: agents must be a list of non-empty names')
    if len(names) != len(set(names)):
        raise ValueError(f'{path}: agent names must be unique')
    ids = []
    for name in names:
        agent = parameters.get(name)
        if not isinstance(agent, dict):
            raise ValueError(f'{path}: missing definition for agent {name!r}')
        identifier = agent.get('id')
        if isinstance(identifier, bool) or not isinstance(identifier, int):
            raise ValueError(f'{path}: {name}.id must be an integer')
        ids.append(identifier)
        goals = agent.get('goals')
        if not isinstance(goals, list) or not goals or len(goals) != len(set(goals)):
            raise ValueError(f'{path}: {name}.goals must be a non-empty list of unique names')
        init_pose = agent.get('init_pose')
        if not isinstance(init_pose, dict):
            raise ValueError(f'{path}: {name}.init_pose must be a mapping')
        _finite_numbers([init_pose.get(key) for key in ('x', 'y', 'z', 'h')], 4,
                        f'{path}: {name}.init_pose')
        for goal_name in goals:
            if not isinstance(goal_name, str) or not isinstance(agent.get(goal_name), dict):
                raise ValueError(f'{path}: {name} references missing goal {goal_name!r}')
            _finite_numbers([agent[goal_name].get(key) for key in ('x', 'y', 'h')], 3,
                            f'{path}: {name}.{goal_name}')
        try:
            configuration = int(agent['behavior']['configuration'])
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f'{path}: {name}.behavior.configuration is missing') from error
        if configuration not in (0, 1, 2, 3):
            raise ValueError(f'{path}: {name}.behavior.configuration must be 0, 1, 2, or 3')
    if len(ids) != len(set(ids)):
        raise ValueError(f'{path}: agent IDs must be unique')
    intended_name = intended_user['agent_name']
    if intended_user['enabled'] and intended_name not in names:
        raise ValueError(f'{path}: intended user {intended_name!r} is not in agents')
    return document


# ------------------------------------------------ reference path and agent layout
def smooth_points(points, step=0.05):
    """Catmull-Rom spline through the waypoints (passes through every one), resampled
    every step metres of arc length."""
    p = np.asarray(points, dtype=float)
    if len(p) < 2:
        raise ValueError('a points path needs at least two waypoints')
    p = np.vstack([p[0], p, p[-1]])
    out = []
    for i in range(1, len(p) - 2):
        a, b, c, d = p[i - 1], p[i], p[i + 1], p[i + 2]
        for t in np.linspace(0.0, 1.0, 40, endpoint=False):
            out.append(0.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t
                              + (3 * b - a - 3 * c + d) * t ** 3))
    out.append(p[-2])
    out = np.asarray(out)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(out, axis=0).T))])
    q = np.append(np.arange(0.0, s[-1], step), s[-1])
    return [[float(np.interp(v, s, out[:, 0])), float(np.interp(v, s, out[:, 1]))] for v in q]


def path_start_pose(path):
    """Initial robot pose (x, y, yaw) of a path: its first point, heading along it."""
    (x0, y0), (x1, y1) = path[0], next(q for q in path[1:] if q != path[0])
    return [float(x0), float(y0), float(math.atan2(y1 - y0, x1 - x0))]


def build_path(shape, start):
    """Reference path points [[x, y], ...] (every 0.05 m in x) of a path shape:
    line, lane_change (smooth S, zero heading at both ends) or slalom (sine with a
    smooth ramp from zero heading). Coordinates relative to start (x, y, yaw).
    points: world-frame waypoints joined by a smooth spline (start is ignored; the
    robot starts at the first waypoint, heading along the path)."""
    if shape['type'] == 'points':
        return smooth_points(shape['points'])
    kind, length = shape['type'], float(shape['length_m'])
    xs = np.linspace(0.0, length, int(round(length / 0.05)) + 1)
    if kind == 'line':
        ys = np.zeros_like(xs)
    elif kind == 'lane_change':
        a = float(shape['offset_m'])
        ys = a * (xs / length - np.sin(2 * np.pi * xs / length) / (2 * np.pi))
    elif kind == 'slalom':
        a, lam, ramp = float(shape['amplitude_m']), float(shape['wavelength_m']), float(shape['ramp_m'])
        w = np.clip(xs / ramp, 0.0, 1.0)
        ys = a * np.sin(2 * np.pi * xs / lam) * w * w * (3 - 2 * w)
    else:
        raise ValueError(f'Unknown path shape type {kind!r}')
    x0, y0, th = start
    c, s = math.cos(th), math.sin(th)
    return [[float(x0 + c * x - s * y), float(y0 + s * x + c * y)] for x, y in zip(xs, ys)]


class PathFrame:
    """Arc-length parametrisation of a polyline (extrapolated along the end tangents)."""

    def __init__(self, points):
        self.p = np.asarray(points, dtype=float)
        seg = np.diff(self.p, axis=0)
        self.seg_len = np.hypot(seg[:, 0], seg[:, 1])
        self.s = np.concatenate([[0.0], np.cumsum(self.seg_len)])
        self.length = float(self.s[-1])

    def pose(self, s):
        i = int(np.clip(np.searchsorted(self.s, s, side='right') - 1, 0, len(self.seg_len) - 1))
        d = (self.p[i + 1] - self.p[i]) / self.seg_len[i]
        q = self.p[i] + d * (s - self.s[i])
        return q, d, np.array([-d[1], d[0]])  # point, tangent, left normal

    def distance(self, q):
        a, b = self.p[:-1], self.p[1:]
        ab = b - a
        t = np.clip(((q - a) * ab).sum(1) / (ab * ab).sum(1), 0.0, 1.0)
        return float(np.min(np.hypot(*(a + ab * t[:, None] - q).T)))


def pdist(frame, q):
    """(distance, arc length) of q projected on a PathFrame polyline."""
    a, b = frame.p[:-1], frame.p[1:]
    ab = b - a
    t = np.clip(((q - a) * ab).sum(1) / (ab * ab).sum(1), 0.0, 1.0)
    d = np.hypot(*(a + ab * t[:, None] - q).T)
    i = int(np.argmin(d))
    return float(d[i]), float(frame.s[i] + t[i] * frame.seg_len[i])


def _stations(start, end, spacing):
    return [start + k * spacing for k in range(int(math.floor((end - start) / spacing + 1e-9)) + 1)]


def _route(points):
    """HuNav goals along points with the heading of travel; collinear interior points dropped."""
    keep = [points[0]]
    for prev, cur, nxt in zip(points, points[1:], points[2:]):
        u, v = cur - prev, nxt - cur
        if abs(u[0] * v[1] - u[1] * v[0]) > 1e-6 * np.linalg.norm(u) * np.linalg.norm(v):
            keep.append(cur)
    keep.append(points[-1])
    return keep


def _goals(agent, init, route):
    """Set init pose and goals (heading towards each goal) of a HuNav agent."""
    heading = lambda a, b: round(math.atan2(b[1] - a[1], b[0] - a[0]), 5)
    agent['init_pose'] = {**agent['init_pose'], 'x': round(float(init[0]), 4), 'y': round(float(init[1]), 4),
                          'h': heading(init, route[0])}
    for key in agent['goals']:
        agent.pop(key, None)
    agent['goals'] = [f'g{k}' for k in range(len(route))]
    prev = init
    for k, q in enumerate(route):
        agent[f'g{k}'] = {'x': round(float(q[0]), 4), 'y': round(float(q[1]), 4), 'h': heading(prev, q)}
        prev = q


def layout_agents(document, layout, density, path, path_shape='line', seed=None):
    """Place the agents relative to the reference path for a density level.
    static: stationary agents every spacing_m along the path, alternating sides at lateral_m
            (normal to the path); a station closer than min_center_distance_m to an
            already placed agent (inside of a tight bend) goes to the other side, or is
            skipped if both sides are taken.
    crowd : walkers crossing the path at stations every crossing_spacing_m, all in the
            direction normal to the start-end chord (parallel crossings), plus walkers
            moving along the path at a lateral offset.
    Agent i reuses the HuNav parameters of template i (cycled); medium on the
    line reproduces the hand-written layout.
    lateral_m may be a number or a mapping per path shape.
    seed_variation (any seed except baseline_seed):
      static: each obstacle moves along_m / lateral_m (uniform +-) along / normal to the path;
      crowd : each walker starts at a random point of its route (start_fraction of the first
              leg) and gets random HuNav forces (configuration 3) and a speed scale."""
    result = copy.deepcopy(document)
    params = result['hunav_loader']['ros__parameters']
    level = layout['density'][density]
    frame = PathFrame(path)
    originals = {name: copy.deepcopy(params[name]) for name in params['agents']}
    for name in params['agents']:
        del params[name]
    next_id = max(a['id'] for a in originals.values()) + 1
    used, placed = set(), []
    variation = layout.get('seed_variation') or {}
    vary = seed is not None and variation and seed != variation.get('baseline_seed', 1)
    rng = random.Random(f'agent-layout-v1:{seed}')
    lateral = layout.get('lateral_m')
    starts = []

    def pick_start(a, b, nominal, along=None):
        """Random start on the segment a-b, or on the polyline `along` (start_fraction of its
        length), at least min_center_distance_m
        from the other walkers' starts and 1.5 m from the path start (the robot); if no
        draw of 100 satisfies both, the draw farthest from the other starts."""
        gap = layout.get('min_center_distance_m', 0.9)
        sep = lambda c: min([np.hypot(*(c - o)) for o in starts] or [np.inf])
        choice = nominal
        if vary:
            best = None
            for _ in range(100):
                t = rng.uniform(0.0, variation['start_fraction'])
                c = a + t * (b - a) if along is None else PathFrame(along).pose(t * PathFrame(along).length)[0]
                if np.hypot(*(c - frame.p[0])) < 1.5:
                    continue
                if best is None or sep(c) > sep(best):
                    best = c
                if sep(c) >= gap:
                    break
            choice = best if best is not None else nominal
        starts.append(choice)
        return choice
    if isinstance(lateral, dict):
        lateral = lateral[path_shape]

    def new_agent(templates, index):
        nonlocal next_id
        name = templates[index] if index < len(templates) else None
        template = originals[templates[index % len(templates)]]
        agent = copy.deepcopy(template)
        if name is None or name in used:
            name = f'walker{next_id}'
            agent['id'] = next_id
            agent['skin'] = (template['skin'] + index) % 6
            next_id += 1
        used.add(name)
        params[name] = agent
        placed.append(name)
        return agent

    if layout['kind'] == 'static':
        sign = 1.0 if layout.get('first_side', 'left') == 'left' else -1.0
        points = []
        for s_k in _stations(layout['start_s'], layout['end_s'], level['spacing_m']):
            ds = rng.uniform(-variation['along_m'], variation['along_m']) if vary else 0.0
            dl = rng.uniform(-variation['lateral_m'], variation['lateral_m']) if vary else 0.0
            s_k = min(max(s_k + ds, 0.0), frame.length)
            q, _, n = frame.pose(s_k)
            offset = lateral + dl
            free = lambda c: all(np.hypot(*(c - o)) >= layout.get('min_center_distance_m', 0.9) for o in points)
            point = q + sign * offset * n
            if not free(point):  # inside of a tight bend: try the other side, else skip
                if free(q - sign * offset * n):
                    sign = -sign
                    point = q + sign * offset * n
                else:
                    sign = -sign
                    continue
            k = len(points)
            points.append(point)
            clearance = frame.distance(point)
            if clearance < offset - 0.05:
                raise ValueError(f'static obstacle at s={s_k:.2f} is {clearance:.2f} m from the path '
                                 f'(< lateral offset {offset:.2f}); the path bends too tightly')
            agent = new_agent(layout['templates'], k)
            _goals(agent, point, [point])
            # stationary agents face along / against the path as in the hand-written layout
            heading = math.atan2(*(frame.pose(s_k)[1][::-1])) + (0.0 if sign > 0 else math.pi)
            agent['init_pose']['h'] = agent['g0']['h'] = round(math.remainder(heading, 2 * math.pi), 5)
            sign = -sign
    elif layout['kind'] == 'crowd':
        cross = layout['crossing']
        chord = frame.p[-1] - frame.p[0]
        n = np.array([-chord[1], chord[0]]) / np.hypot(*chord)
        for k, s_k in enumerate(_stations(cross['start_s'], cross['end_s'], level['crossing_spacing_m'])):
            q = frame.pose(s_k)[0]
            side = -1.0 if k % 2 == 0 else 1.0
            a, b = q + side * cross['half_width_m'] * n, q - side * cross['half_width_m'] * n
            start = pick_start(a, b, a)
            _goals(new_agent(cross['templates'], k), start, [b, a])
        par = layout['parallel']
        for j in range(level['parallel']):
            stations = np.linspace(par['start_s'], par['end_s'], max(2, int(math.ceil((par['end_s'] - par['start_s']) / 0.5)) + 1))
            line = [frame.pose(sv)[0] + par['lateral_m'][j] * frame.pose(sv)[2] for sv in stations]
            if par['backward'][j]:
                line = line[::-1]
            forward = _route(line)
            back = _route(line[::-1])
            start = pick_start(None, None, forward[0], along=line)
            if start is forward[0]:
                route = forward[1:] + back[1:]
            else:  # continue forward from the random start, then back and forth as before
                fr_line = PathFrame(line)
                _, s0 = pdist(fr_line, start)
                rest = [q for q, sq in zip(line, fr_line.s) if sq > s0 + 1e-6]
                route = _route([start] + rest)[1:] + back[1:]
            _goals(new_agent(par['templates'], j), start, route)
    else:
        raise ValueError(f'Unknown agent_layout.kind {layout["kind"]!r}')
    if vary and layout['kind'] == 'crowd':
        for name in placed:
            behavior = params[name]['behavior']
            behavior['configuration'] = 3  # random HuNav forces, drawn from the seed below
            scale = rng.uniform(*variation['speed_scale'])
            behavior['vel'] = round(behavior['vel'] * scale, 3)
            params[name]['max_vel'] = round(max(params[name]['max_vel'], behavior['vel']), 3)
    params['agents'] = placed
    return result


def vary_agents(document, variation, seed, robot_start):
    """Seed variation of hand-written agents (scenarios without agent_layout); seed
    variation['baseline_seed'] (default 1) is left unchanged.
    moving agents (max_vel > static_below_mps): random start on the first leg of their route
      (init -> first goal, uniform in [0, start_fraction]) at least 1.5 m from the robot start,
      random HuNav forces (configuration 3) and speed x U(speed_scale);
    slow / standing agents: shifted by U(+-shift_xy_m), a whole group (group_id >= 0) together."""
    result = copy.deepcopy(document)
    if seed == variation.get('baseline_seed', 1):
        return result
    params = result['hunav_loader']['ros__parameters']
    rng = random.Random(f'agent-variation-v1:{seed}')
    group_shift = {}
    for name in params['agents']:
        agent = params[name]
        behavior = agent['behavior']
        init = np.array([agent['init_pose']['x'], agent['init_pose']['y']], dtype=float)
        if float(agent['max_vel']) > variation.get('static_below_mps', 0.1):
            goal = np.array([agent[agent['goals'][0]]['x'], agent[agent['goals'][0]]['y']], dtype=float)
            for _ in range(100):
                start = init + rng.uniform(0.0, variation['start_fraction']) * (goal - init)
                if np.hypot(*(start - np.asarray(robot_start[:2]))) >= 1.5:
                    break
            else:
                start = init
            agent['init_pose']['x'], agent['init_pose']['y'] = round(float(start[0]), 4), round(float(start[1]), 4)
            behavior['configuration'] = 3
            scale = rng.uniform(*variation['speed_scale'])
            behavior['vel'] = round(float(behavior['vel']) * scale, 3)
            agent['max_vel'] = round(max(float(agent['max_vel']), behavior['vel']), 3)
        else:
            key = agent['group_id'] if int(agent['group_id']) >= 0 else name
            if key not in group_shift:
                group_shift[key] = (rng.uniform(-variation['shift_x_m'], variation['shift_x_m']),
                                    rng.uniform(-variation['shift_y_m'], variation['shift_y_m']))
            dx, dy = group_shift[key]
            for point in [agent['init_pose']] + [agent[g] for g in agent['goals']]:
                point['x'] = round(float(point['x']) + dx, 4)
                point['y'] = round(float(point['y']) + dy, 4)
    return result


def _materialize_random_agents(document, seed, cfg):
    """Replace HuNav's random_device modes with reproducible custom parameters."""
    result = copy.deepcopy(document)
    parameters = result['hunav_loader']['ros__parameters']
    rng = random.Random(seed)
    for name in parameters['agents']:
        behavior = parameters[name]['behavior']
        configuration = int(behavior['configuration'])
        if configuration not in (2, 3):
            continue
        behavior_type = int(behavior['type'])
        if configuration == 2:
            behavior['goal_force_factor'] = max(cfg['simulation']['random_agents']['min_force'], rng.gauss(*cfg['simulation']['random_agents']['normal_goal_force']))
            behavior['obstacle_force_factor'] = max(cfg['simulation']['random_agents']['min_force'], rng.gauss(*cfg['simulation']['random_agents']['normal_obstacle_force']))
            behavior['social_force_factor'] = max(cfg['simulation']['random_agents']['min_social_force'], rng.gauss(*cfg['simulation']['random_agents']['normal_social_force']))
            duration = rng.gauss(*cfg['simulation']['random_agents']['normal_duration'])
            velocity = max(cfg['simulation']['random_agents']['min_velocity'], rng.gauss(*cfg['simulation']['random_agents']['normal_velocity']))
            detection_distance = max(cfg['simulation']['random_agents']['min_detection_distance'], rng.gauss(*cfg['simulation']['random_agents']['normal_detection_distance']))
            if behavior_type in (3, 4, 5, 6):
                behavior['duration'] = duration
            if behavior_type in (4, 5):
                behavior['vel'] = velocity
            if behavior_type == 5:
                behavior['dist'] = rng.gauss(*cfg['simulation']['random_agents']['normal_type5_distance'])
            elif behavior_type in (3, 4):
                behavior['dist'] = detection_distance
            elif behavior_type == 6:
                behavior['dist'] = rng.gauss(*cfg['simulation']['random_agents']['normal_type6_distance'])
            if behavior_type == 4:
                behavior['other_force_factor'] = rng.gauss(*cfg['simulation']['random_agents']['normal_other_force'])
        else:
            behavior['goal_force_factor'] = rng.uniform(*cfg['simulation']['random_agents']['uniform_goal_force'])
            behavior['obstacle_force_factor'] = rng.uniform(*cfg['simulation']['random_agents']['uniform_obstacle_force'])
            behavior['social_force_factor'] = rng.uniform(*cfg['simulation']['random_agents']['uniform_social_force'])
            duration = rng.uniform(*cfg['simulation']['random_agents']['uniform_duration'])
            velocity = rng.uniform(*cfg['simulation']['random_agents']['uniform_velocity'])
            detection_distance = rng.uniform(*cfg['simulation']['random_agents']['uniform_detection_distance'])
            if behavior_type in (3, 4, 5, 6):
                behavior['duration'] = duration
            if behavior_type in (4, 5):
                behavior['vel'] = velocity
            if behavior_type == 5:
                behavior['dist'] = rng.uniform(*cfg['simulation']['random_agents']['uniform_type5_distance'])
            elif behavior_type in (3, 4):
                behavior['dist'] = detection_distance
            elif behavior_type == 6:
                behavior['dist'] = rng.uniform(*cfg['simulation']['random_agents']['uniform_type6_distance'])
            if behavior_type == 4:
                behavior['other_force_factor'] = rng.uniform(*cfg['simulation']['random_agents']['uniform_other_force'])
        behavior['configuration'] = 1
    return result

def _materialize_goal_variation(document, seed, scenario):
    """Perturb axis-aligned crossing goals; never change initial poses/behaviors."""
    result = copy.deepcopy(document)
    settings = scenario.get('goal_variation')
    if settings is None:
        return result
    if not isinstance(settings, dict):
        raise ValueError('scenario.goal_variation must be a mapping')
    baseline = settings.get('baseline_seed')
    if isinstance(baseline, bool) or not isinstance(baseline, int) or baseline < 0:
        raise ValueError('goal_variation.baseline_seed must be a nonnegative integer')
    offset = settings.get('max_offset_m')
    if isinstance(offset, bool) or not isinstance(offset, (int, float)) or not math.isfinite(offset) or offset <= 0:
        raise ValueError('goal_variation.max_offset_m must be positive and finite')
    if seed == baseline:
        return result
    # Separate from behavior RNG; identical for all controller/semantics variants.
    rng = random.Random(f'crossing-goals-v1:{seed}')
    parameters = result['hunav_loader']['ros__parameters']
    intended = scenario.get('intended_user', {})
    for name in sorted(parameters['agents']):
        if intended.get('enabled') and name == intended.get('agent_name'):
            continue
        agent = parameters[name]
        goals = [agent[key] for key in agent['goals']]
        if len(goals) < 2:
            raise ValueError(f'goal_variation: {name} needs at least two goals')
        # transverse direction = perpendicular to the farthest goal pair (the walking
        # direction); for an axis-aligned crossing this is the other axis, as before
        pts = [(float(g['x']), float(g['y'])) for g in goals]
        a, b = max(((p, q) for p in pts for q in pts), key=lambda pq: math.dist(*pq))
        if math.dist(a, b) <= 1e-9:
            raise ValueError(f'goal_variation: {name} needs distinct goals')
        tx, ty = -(b[1] - a[1]), b[0] - a[0]
        norm = math.hypot(tx, ty)
        tx, ty = tx / norm, ty / norm
        if tx + ty < 0 or (abs(tx + ty) < 1e-12 and tx < 0):
            tx, ty = -tx, -ty
        for goal in goals:
            d = rng.uniform(-offset, offset)
            goal['x'] = float(goal['x']) + d * tx
            goal['y'] = float(goal['y']) + d * ty
    return result



def _validate_obvious_static_obstacles(world, points, source):
    """Reject points inside explicit, unrotated static SDF boxes; skip model:// includes."""
    for model in world.findall('model'):
        if (model.findtext('static') or '').strip().lower() not in ('1', 'true'):
            continue
        model_pose = [float(value) for value in (model.findtext('pose') or '0 0 0 0 0 0').split()]
        if any(abs(value) > 1e-9 for value in model_pose[3:]):
            continue
        for link in model.findall('link'):
            link_pose = [float(value) for value in (link.findtext('pose') or '0 0 0 0 0 0').split()]
            for collision in link.findall('collision'):
                box = collision.find('geometry/box/size')
                if box is None or not box.text:
                    continue
                collision_pose = [float(value) for value in
                                  (collision.findtext('pose') or '0 0 0 0 0 0').split()]
                if any(abs(value) > 1e-9 for value in link_pose[3:] + collision_pose[3:]):
                    continue
                center = [model_pose[0] + link_pose[0] + collision_pose[0],
                          model_pose[1] + link_pose[1] + collision_pose[1]]
                size = [float(value) for value in box.text.split()]
                for label, point in points:
                    if (abs(point[0] - center[0]) < size[0]/2 and
                            abs(point[1] - center[1]) < size[1]/2):
                        raise ValueError(
                            f'{source}: robot {label} {point} lies inside static model '
                            f'{model.get("name")!r}')


def transform(origin):
    if origin is None:
        return np.eye(4)
    xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
    r, p, y = [float(v) for v in origin.get('rpy', '0 0 0').split()]
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    t = np.eye(4)
    t[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                 [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    t[:3, 3] = xyz
    return t


def pose(t):
    p = math.atan2(-t[2, 0], math.hypot(t[0, 0], t[1, 0]))
    r, y = math.atan2(t[2, 1], t[2, 2]), math.atan2(t[1, 0], t[0, 0])
    return ' '.join(f'{v:.10g}' for v in [*t[:3, 3], r, p, y])


def add(parent, tag, text=None, **attrs):
    e = ET.SubElement(parent, tag, attrs)
    if text is not None:
        e.text = str(text)
    return e


def mesh_file(uri, description):
    prefix = 'package://iwalk_description/'
    if not uri.startswith(prefix):
        raise ValueError(f'Unexpected mesh URI: {uri}')
    return description / uri[len(prefix):]


def geometry_points(g, description):
    if g.tag == 'mesh':
        data = mesh_file(g.get('filename'), description).read_bytes()
        n = struct.unpack_from('<I', data, 80)[0]
        if len(data) != 84 + 50*n:
            raise ValueError('Expected binary STL; refusing to guess footprint')
        pts = [struct.unpack_from('<fff', data, 84+50*i+12+12*j) for i in range(n) for j in range(3)]
        return np.array(pts) * np.array([float(v) for v in g.get('scale', '1 1 1').split()])
    if g.tag == 'box':
        half = np.array([float(v) for v in g.get('size').split()])/2
    elif g.tag == 'cylinder':
        half = np.array([float(g.get('radius')), float(g.get('radius')), float(g.get('length'))/2])
    else:
        raise ValueError(f'Unsupported geometry: {g.tag}')
    return np.array([[x,y,z] for x in [-half[0],half[0]] for y in [-half[1],half[1]] for z in [-half[2],half[2]]])


def sdf_geometry(parent, g, description):
    out = add(add(parent, 'geometry'), g.tag)
    if g.tag == 'mesh':
        add(out, 'uri', mesh_file(g.get('filename'), description).as_uri())
        add(out, 'scale', g.get('scale', '1 1 1'))
    else:
        for k,v in g.attrib.items():
            add(out, k, v)


def ros_params(name, parameters):
    return {name: {'ros__parameters': parameters}}


def obstacle_layer(scan_topic=None, *, cfg):
    scan_topic = cfg['experiment']['topics']['scan'] if scan_topic is None else scan_topic
    return {
        'plugin': cfg['costmap_obstacles']['plugin'], 'enabled': cfg['costmap_obstacles']['enabled'],
        'observation_sources': cfg['costmap_obstacles']['observation_sources'],
        'scan': {'topic': scan_topic, 'data_type': cfg['costmap_obstacles']['scan']['data_type'], 'clearing': cfg['costmap_obstacles']['scan']['clearing'],
                 'marking': cfg['costmap_obstacles']['scan']['marking'], 'max_obstacle_height': cfg['costmap_obstacles']['scan']['max_obstacle_height'],
                 'raytrace_max_range': cfg['costmap_obstacles']['scan']['raytrace_max_range'], 'obstacle_max_range': cfg['costmap_obstacles']['scan']['obstacle_max_range'],
                 'inf_is_valid': cfg['costmap_obstacles']['scan']['inf_is_valid']}}


def costmap_parameters(footprint, semantic=False, track_unknown=False, *, cfg):
    plugins = ['obstacle_layer']
    if semantic:
        plugins += ['human_static_layer', 'human_visibility_layer']
    plugins += ['inflation_layer']
    result = {
        'use_sim_time': cfg['runtime']['use_sim_time'], 'global_frame': cfg['experiment']['frames']['global'], 'robot_base_frame': cfg['experiment']['frames']['base'],
        # Humble's Costmap2DROS declares width/height as integer parameters.
        'rolling_window': cfg['costmap']['rolling_window'], 'width': cfg['costmap']['width'], 'height': cfg['costmap']['height'], 'resolution': cfg['costmap']['resolution'],
        'update_frequency': cfg['costmap']['update_frequency'], 'publish_frequency': cfg['costmap']['publish_frequency'],
        'always_send_full_costmap': cfg['costmap']['always_send_full_costmap'], 'track_unknown_space': track_unknown,
        'transform_tolerance': cfg['costmap']['transform_tolerance'], 'footprint': str(footprint),
        'footprint_padding': cfg['experiment']['geometry']['footprint_padding'], 'plugins': plugins,
        'obstacle_layer': obstacle_layer(cfg=cfg),
        'inflation_layer': {'plugin': cfg['costmap']['inflation_layer']['plugin'],
                            'inflation_radius': cfg['costmap']['inflation_layer']['inflation_radius'], 'cost_scaling_factor': cfg['costmap']['inflation_layer']['cost_scaling_factor']}}
    if semantic:
        result.update({
            'tracked_agents_topic': cfg['experiment']['topics']['tracked_agents_controller'],
            'agents_states_topic': cfg['experiment']['topics']['agents_info'],
            'human_static_layer': {'plugin': cfg['costmap']['human_static_layer']['plugin'],
                                   'agent_radius': cfg['experiment']['human_model']['radius'], 'amplitude': cfg['costmap']['human_static_layer']['amplitude']},
            'human_visibility_layer': {'plugin': cfg['costmap']['human_visibility_layer']['plugin'],
                                       'agent_radius': cfg['experiment']['human_model']['radius'], 'amplitude': cfg['costmap']['human_visibility_layer']['amplitude']}})
    return result


def common_controller(limits, goal_tolerance, *, cfg):
    return {
        'use_sim_time': cfg['runtime']['use_sim_time'], 'controller_frequency': cfg['controller_common']['controller_frequency'],
        'min_x_velocity_threshold': cfg['controller_common']['min_x_velocity_threshold'], 'min_y_velocity_threshold': cfg['controller_common']['min_y_velocity_threshold'],
        'min_theta_velocity_threshold': cfg['controller_common']['min_theta_velocity_threshold'], 'failure_tolerance': cfg['controller_common']['failure_tolerance'],
        'progress_checker_plugin': cfg['controller_common']['progress_checker_plugin'],
        'goal_checker_plugins': cfg['controller_common']['goal_checker_plugins'],
        'controller_plugins': cfg['controller_common']['controller_plugins'],
        'progress_checker': {'plugin': cfg['controller_common']['progress_checker']['plugin'],
                             'required_movement_radius': cfg['controller_common']['progress_checker']['required_movement_radius'],
                             'movement_time_allowance': cfg['controller_common']['progress_checker']['movement_time_allowance']},
        'general_goal_checker': {'plugin': cfg['controller_common']['general_goal_checker']['plugin'],
                                 'stateful': cfg['controller_common']['general_goal_checker']['stateful'], 'xy_goal_tolerance': goal_tolerance,
                                 'yaw_goal_tolerance': cfg['experiment']['evaluation_defaults']['yaw_goal_tolerance']},
        'odom_topic': cfg['experiment']['topics']['odom']}






def robot_frames(robot, root):
    """Resolve the description without changing its links or joints."""
    names = {link.get('name') for link in robot.findall('link')}
    children = {joint.find('child').get('link') for joint in robot.findall('joint')}
    if names - children != {root}:
        raise ValueError(f'Expected a single URDF root {root!r}')
    frames = {root: np.eye(4)}
    pending = list(robot.findall('joint'))
    while pending:
        ready = [j for j in pending if j.find('parent').get('link') in frames]
        if not ready:
            raise ValueError('URDF contains a cycle or disconnected joint')
        for joint in ready:
            child = joint.find('child').get('link')
            if child in frames or child not in names:
                raise ValueError(f'Invalid or duplicate joint child {child!r}')
            frames[child] = frames[joint.find('parent').get('link')] @ transform(joint.find('origin'))
            pending.remove(joint)
    if set(frames) != names:
        raise ValueError('URDF contains disconnected links')
    return frames


def append_description_geometry(link, robot, frames, description, laser_frame):
    """Copy physical visual/collision shapes into the rigid simulator chassis."""
    bounds = []
    for urdf_link in robot.findall('link'):
        name = urdf_link.get('name')
        for index, element in enumerate([*urdf_link.findall('visual'), *urdf_link.findall('collision')]):
            tf = frames[name] @ transform(element.find('origin'))
            geometry = list(element.find('geometry'))[0]
            if name != laser_frame:
                points = geometry_points(geometry, description)
                bounds.extend((points @ tf[:3, :3].T + tf[:3, 3]).tolist())
            copied = add(link, element.tag, name=f'{name}_{element.tag}_{index}')
            add(copied, 'pose', pose(tf))
            sdf_geometry(copied, geometry, description)
            if element.tag == 'visual':
                material = add(copied, 'material')
                add(material, 'ambient', '0.4 0.4 0.45 1')
                add(material, 'diffuse', '0.4 0.4 0.45 1')
    return np.asarray(bounds)


def prepare(description, wrapper, target, experiment_config=None, headless=None,
            scenario=None, scenario_config=None, seed=None, controller=None,
            require_intended_user_support=False, variant=None, density=None, path_shape=None,
            wait_for_recorder=False, jump=None, correspondence=None, split_method=None, beta=None, eps=None):
    description, wrapper, target = Path(description), Path(wrapper), Path(target)
    config_path = (Path(experiment_config) if experiment_config else
                   Path(__file__).resolve().parents[1]/'config/experiment.yaml')
    cfg = load_configuration(config_path)
    runtime = cfg['runtime']
    from configuration import load_evaluation, resolve_variant
    evaluation_cfg = load_evaluation(config_path.parent)
    variant = resolve_variant(controller or runtime['controller'], variant, evaluation_cfg)
    scenario = runtime['scenario'] if scenario is None else scenario
    seed = runtime['seed'] if seed is None else seed
    controller = runtime['controller'] if controller is None else controller
    if controller not in ('fixed_dwal', 'dynamic_dwal'):
        raise ValueError('Only fixed_dwal and dynamic_dwal are supported')
    headless = runtime['headless'] if headless is None else headless
    try:
        seed = int(seed)
    except (TypeError, ValueError) as error:
        raise ValueError('seed must be an integer') from error
    if seed < 0:
        raise ValueError('seed must be non-negative')
    package_root = config_path.resolve().parent.parent
    scenario_data = _load_scenario(package_root, scenario, scenario_config, cfg['experiment'])
    agents_document = _load_agents(
        scenario_data['_agents_path'], scenario_data['intended_user'])
    density = runtime.get('density', 'medium') if density is None else density
    path_shape = runtime.get('path_shape', 'line') if path_shape is None else path_shape
    if density not in runtime.get('densities', ['medium']):
        raise ValueError(f'density must be one of {runtime.get("densities")}, got {density!r}')
    if path_shape not in runtime.get('path_shapes', ['line']):
        raise ValueError(f'path_shape must be one of {runtime.get("path_shapes")}, got {path_shape!r}')
    shapes = scenario_data['robot'].get('path_shapes')
    if shapes:
        if path_shape not in shapes:
            raise ValueError(f'Scenario {scenario_data["name"]!r} has no path shape {path_shape!r}')
        scenario_data['robot']['path_xy'] = build_path(shapes[path_shape], scenario_data['robot']['initial_pose'])
        if shapes[path_shape]['type'] == 'points':  # the robot starts where this path starts
            scenario_data['robot']['initial_pose'] = path_start_pose(scenario_data['robot']['path_xy'])
    elif path_shape != 'line':
        raise ValueError(f'Scenario {scenario_data["name"]!r} has no path_shapes, only path_shape=line')
    layout = scenario_data.get('agent_layout')
    if layout:
        agents_document = layout_agents(agents_document, layout, density, scenario_data['robot']['path_xy'],
                                        path_shape, seed)
    elif density != 'medium':
        raise ValueError(f'Scenario {scenario_data["name"]!r} has a fixed density (only density=medium)')
    if not layout and scenario_data.get('seed_variation'):
        agents_document = vary_agents(agents_document, scenario_data['seed_variation'], seed,
                                      scenario_data['robot']['initial_pose'])
    if require_intended_user_support and scenario_data['intended_user']['enabled']:
        raise ValueError(
            f'Scenario {scenario_data["name"]!r} requires intended-user tracking/front-following; '
            'this project currently provides local-planner evaluation only')
    runtime_agents = _materialize_random_agents(agents_document, seed, cfg)
    evaluation = scenario_data['evaluation']
    exp = cfg['experiment']
    navigation_envelope = exp['dwal']
    target.mkdir(parents=True, exist_ok=True)
    robot = ET.fromstring(xacro.process_file(str(description/'urdf/iwalk.urdf.xacro')).toxml())
    frames = robot_frames(robot, exp['frames']['base'])
    laser_tf = frames[exp['frames']['laser']]
    laser_x, laser_y, laser_z, laser_roll, laser_pitch, laser_yaw = map(float, pose(laser_tf).split())
    if abs(laser_roll) > 1e-9 or abs(laser_pitch) > 1e-9:
        raise ValueError('The 2D navigation stack requires a horizontal LiDAR')
    height = float(frames[exp['frames']['robot_description_base']][2, 3])
    ET.ElementTree(robot).write(target/'robot.urdf', encoding='unicode')
    tree = ET.parse(scenario_data['_world_path'])
    world = tree.getroot().find('world')
    if world is None:
        raise ValueError(f'{scenario_data["_world_path"]}: missing SDF world element')


    runtime_agents = _materialize_goal_variation(runtime_agents, seed, scenario_data)
    goal_variation = scenario_data.get('goal_variation')
    if goal_variation and seed != goal_variation['baseline_seed']:
        # Reuse the existing limited static-box point check; no path-clearance claim.
        agent_parameters = runtime_agents['hunav_loader']['ros__parameters']
        goal_points = [(f"agent {name} goal {key}",
                        [agent_parameters[name][key]['x'], agent_parameters[name][key]['y']])
                        for name in agent_parameters['agents']
                        for key in agent_parameters[name]['goals']]
        _validate_obvious_static_obstacles(world, goal_points, scenario_data['_world_path'])


    points = [('start', scenario_data['robot']['initial_pose'][:2])]
    points.extend((f'path point {index}', point)
                  for index, point in enumerate(scenario_data['robot']['path_xy']))
    _validate_obvious_static_obstacles(world, points, scenario_data['_world_path'])
    if world.find("model[@name=%r]" % cfg['simulation']['robot_name']) is not None:
        raise ValueError(f'{scenario_data["_world_path"]}: model name iwalk is reserved')
    model = add(world, 'model', name=cfg['simulation']['robot_name'])
    initial_x, initial_y, initial_yaw = scenario_data['robot']['initial_pose']
    add(model, 'pose', f'{initial_x} {initial_y} 0 0 0 {initial_yaw}')
    link = add(model, 'link', name='chassis')
    add(link, 'gravity', 'false')
    inertial = add(link, 'inertial'); add(inertial, 'mass', cfg['simulation']['inertial']['mass'])
    inertia = add(inertial, 'inertia')
    for k,v in {k: v for k, v in cfg['simulation']['inertial'].items() if k != 'mass'}.items(): add(inertia,k,v)
    pts = append_description_geometry(link, robot, frames, description, exp['frames']['laser'])
    contact_sensor = add(link, 'sensor', name='evaluation_contacts', type='contact')
    add(contact_sensor, 'always_on', 'true')
    add(contact_sensor, 'update_rate', evaluation_cfg['contact_rate_hz'])
    contacts = add(contact_sensor, 'contact')
    for collision_shape in link.findall('collision'):
        add(contacts, 'collision', collision_shape.get('name'))
    bumper = add(contact_sensor, 'plugin', name='evaluation_contact_ros', filename='libgazebo_ros_bumper.so')
    contact_ros = add(bumper, 'ros')
    add(contact_ros, 'remapping', 'bumper_states:=' + evaluation_cfg['topics']['contacts'])
    add(bumper, 'frame_name', exp['frames']['base'])
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    xmin,ymin = np.floor(lo[:2]*1000)/1000
    xmax,ymax = np.ceil(hi[:2]*1000)/1000
    # Preserve the common conservative navigation envelope used by the fixed baseline.
    xmin = min(xmin, -float(navigation_envelope['rear_extent']))
    xmax = max(xmax, float(navigation_envelope['front_extent']))
    footprint = [[float(xmax),float(ymax)],[float(xmax),float(ymin)], [float(xmin),float(ymin)],[float(xmin),float(ymax)]]
    # The conservative footprint is planner data, never a physical collision box.
    sensor = add(link, 'sensor', name='lidar', type='ray' if headless else 'gpu_ray')
    add(sensor, 'pose', pose(laser_tf)); add(sensor,'always_on','true'); add(sensor,'update_rate',cfg['simulation']['lidar']['rate'])
    ray=add(sensor,'ray'); scan=add(ray,'scan'); h=add(scan,'horizontal')
    for k,v in {k: cfg['simulation']['lidar'][k] for k in ('samples', 'resolution', 'min_angle', 'max_angle')}.items(): add(h,k,v)
    ran=add(ray,'range')
    for k,v in {'min':cfg['simulation']['lidar']['range_min'], 'max':cfg['simulation']['lidar']['range_max'], 'resolution':cfg['simulation']['lidar']['range_resolution']}.items(): add(ran,k,v)
    sp=add(sensor,'plugin',name='lidar_ros',filename='libgazebo_ros_ray_sensor.so')
    ros=add(sp,'ros'); add(ros,'remapping','~/out:=' + exp['topics']['scan_raw'])
    add(sp,'output_type','sensor_msgs/LaserScan'); add(sp,'frame_name',exp['frames']['laser'])
    plugin=add(model,'plugin',name='ideal_planar_base',filename='libgazebo_ros_planar_move.so')
    for k,v in {'update_rate':cfg['simulation']['planar_base']['update_rate'],'publish_rate':cfg['simulation']['planar_base']['publish_rate'],'odometry_frame':exp['frames']['global'],'robot_base_frame':exp['frames']['base'], 'publish_odom':cfg['simulation']['planar_base']['publish_odom'],'publish_odom_tf':cfg['simulation']['planar_base']['publish_odom_tf']}.items(): add(plugin,k,v)
    tree.write(target/'scenario.world', encoding='unicode')
    limits, timeouts = exp['limits'], exp['timeouts']
    dwal_config, dynamic_config = exp['dwal'], dict(exp['dynamic_dwal'])
    # runtime overrides (JUMP / CORRESPONDENCE): experiments sweep them without editing the yaml
    if jump not in (None, ''):
        jump = float(jump)
        if not (math.isfinite(jump) and jump > 0):
            raise ValueError('jump must be positive and finite')
        dynamic_config['length_jump_threshold'] = jump
    if correspondence not in (None, ''):
        if correspondence not in ('upstream', 'tracking'):
            raise ValueError("correspondence must be 'upstream' or 'tracking'")
        dynamic_config['correspondence'] = correspondence
    if split_method not in (None, ''):
        if split_method not in ('jump', 'change_point', 'dbscan'):
            raise ValueError("split_method must be 'jump', 'change_point' or 'dbscan'")
        dynamic_config['split_method'] = split_method
    if beta not in (None, ''):
        beta = float(beta)
        if not (math.isfinite(beta) and beta > 0):
            raise ValueError('beta must be positive and finite')
        dynamic_config['change_point_penalty'] = beta
    if eps not in (None, ''):
        eps = float(eps)
        if not (math.isfinite(eps) and eps > 0):
            raise ValueError('eps must be positive and finite')
        dynamic_config['dbscan_eps'] = eps
    # dynamic_no_split has no cuts by definition
    active_split = str(dynamic_config.get('split_method', 'jump')) if variant != 'dynamic_no_split' else 'jump'
    # The configured conservative envelope also expands the URDF-derived bounds.
    if abs(float(dwal_config['front_extent']) - xmax) > 0.03 or abs(float(dwal_config['rear_extent']) + xmin) > 0.03:
        raise ValueError(f'experiment.yaml iWalk extents disagree: configured front={dwal_config["front_extent"]}, rear={dwal_config["rear_extent"]}; derived front={xmax}, rear={-xmin}')
    levels = [float(v) for v in dwal_config['fixed_levels']]
    controller_name = controller
    variable_dwal = controller == 'dynamic_dwal'
    if variable_dwal:
        # One reference level / search ceiling; each Path reports its actual extent.
        levels = [float(dynamic_config['max_search_radius'])]
    if not levels or any(not math.isfinite(r) or r<=0 for r in levels):
        raise ValueError('DWAL levels must be positive and finite')
    common={'common/levels':levels,'common/odom_frame':'odom','use_sim_time':True}
    generator={**common,
        'dwal_generator/variable_length':variable_dwal,
        'dwal_generator/odometryTopic':cfg['experiment']['topics']['odom'], 'dwal_generator/occ_topic':cfg['experiment']['topics']['costmap'],
        'dwal_generator/base_frame':cfg['experiment']['frames']['base'],
        'dwal_generator/footprint':[v for point in footprint for v in point],
        'dwal_generator/footprint_padding':cfg['experiment']['geometry']['footprint_padding'],
        'dwal_generator/input_timeout':timeouts['odom'],
        'dwal_generator/acc_lim_x':limits['acceleration'],
        'dwal_generator/acc_lim_th':limits['angular_acceleration'],
        'dwal_generator/max_trans_vel':limits['max_linear'],
        'dwal_generator/min_trans_vel':cfg['generator']['dwal_generator/min_trans_vel'], 'dwal_generator/max_vel_theta':limits['max_angular'],
        'dwal_generator/sim_period':cfg['generator']['dwal_generator/sim_period'],
        'dwal_generator/DS':cfg['generator']['dwal_generator/DS'],
        'dwal_generator/Kmax':cfg['experiment']['dwal']['max_curvature'], 'dwal_generator/alpha':cfg['generator']['dwal_generator/alpha'], 'dwal_generator/Hz':cfg['generator']['dwal_generator/Hz']}
    clustering={**common,
        'dwal_clustering/length_jump_threshold': (float(dynamic_config['length_jump_threshold'])
            if variant != 'dynamic_no_split' else float.fromhex('0x1.fffffffffffffp+1023')),
        'dwal_clustering/split_method': active_split,
        'dwal_clustering/change_point_penalty': float(dynamic_config.get('change_point_penalty', 0.2)),
        'dwal_clustering/change_point_min_paths': int(dynamic_config.get('change_point_min_paths', 3)),
        'dwal_clustering/dbscan_eps': float(dynamic_config.get('dbscan_eps', 0.15)),
        'dwal_clustering/dbscan_min_points': int(dynamic_config.get('dbscan_min_points', 3)),
        'dwal_clustering/correspondence': str(dynamic_config['correspondence']),
        'dwal_clustering/correspondence_gate': float(dynamic_config['correspondence_gate']),
        'dwal_clustering/track_keep_frames': int(dynamic_config['track_keep_frames']),
        'dwal_clustering/variable_length':variable_dwal,
        'dwal_clustering/postfix':cfg['clustering']['dwal_clustering/postfix']['when_true'] if variable_dwal else cfg['clustering']['dwal_clustering/postfix']['when_false'],
        'dwal_clustering/spin':cfg['clustering']['dwal_clustering/spin']['when_true'] if variable_dwal else cfg['clustering']['dwal_clustering/spin']['when_false'],
        'dwal_clustering/min_cluster_span':float(dwal_config['min_cluster_span']),
        'dwal_clustering/cluster_separation':int(dwal_config['cluster_separation']),
        'dwal_clustering/subsample_step':cfg['clustering']['dwal_clustering/subsample_step']}
    (target/'dwal.yaml').write_text(dump_yaml({
        '/dwal_planner/dwal_generator':{'ros__parameters':generator},
        '/dwal_planner/dwal_clustering':{'ros__parameters':clustering}}))
    costmap=costmap_parameters(footprint, False, cfg=cfg)
    (target/'costmap.yaml').write_text(dump_yaml({'/costmap/costmap':{'ros__parameters':costmap}}))
    reference = common_controller(limits, evaluation['goal_tolerance'], cfg=cfg)
    # never-give-up reference (see controllers/reference.yaml)
    reference['progress_checker']['movement_time_allowance'] = float(cfg['reference']['movement_time_allowance'])
    reference['failure_tolerance'] = float(cfg['reference']['failure_tolerance'])
    reference['FollowPath'] = {
        'plugin': cfg['reference']['plugin'],
        'desired_linear_vel': limits['max_linear'], 'lookahead_dist': cfg['reference']['lookahead_dist'],
        'min_lookahead_dist': cfg['reference']['min_lookahead_dist'], 'max_lookahead_dist': cfg['reference']['max_lookahead_dist'],
        'lookahead_time': cfg['reference']['lookahead_time'], 'rotate_to_heading_angular_vel': cfg['reference']['rotate_to_heading_angular_vel'],
        'transform_tolerance': cfg['reference']['transform_tolerance'], 'use_velocity_scaled_lookahead_dist': cfg['reference']['use_velocity_scaled_lookahead_dist'],
        'min_approach_linear_velocity': cfg['reference']['min_approach_linear_velocity'], 'approach_velocity_scaling_dist': cfg['reference']['approach_velocity_scaling_dist'],
        'use_collision_detection': cfg['reference']['use_collision_detection'], 'max_allowed_time_to_collision_up_to_carrot': cfg['reference']['max_allowed_time_to_collision_up_to_carrot'],
        'use_rotate_to_heading': cfg['reference']['use_rotate_to_heading'], 'allow_reversing': cfg['reference']['allow_reversing'],
        'max_angular_accel': limits['angular_acceleration'], 'rotate_to_heading_min_angle': cfg['reference']['rotate_to_heading_min_angle']}
    reference_params = {}
    reference_params.update(ros_params('/reference/controller_server', reference))
    reference_params.update(ros_params('/reference/local_costmap/local_costmap', costmap_parameters(footprint, False, cfg=cfg)))
    (target/'reference.yaml').write_text(dump_yaml(reference_params))

    smoother = {'use_sim_time': cfg['runtime']['use_sim_time'], 'smoothing_frequency': cfg['smoother']['smoothing_frequency'],
                'scale_velocities': cfg['smoother']['scale_velocities'], 'feedback': cfg['smoother']['feedback'],
                'max_velocity': [limits['max_linear'], 0.0, limits['max_angular']],
                'min_velocity': [0.0, 0.0, -limits['max_angular']],
                'max_accel': [limits['acceleration'], 0.0, limits['angular_acceleration']],
                'max_decel': [-limits['deceleration'], 0.0, -limits['angular_deceleration']],
                'odom_topic': cfg['experiment']['topics']['odom'], 'odom_duration': cfg['smoother']['odom_duration'],
                'deadband_velocity': cfg['smoother']['deadband_velocity'], 'velocity_timeout': cfg['smoother']['velocity_timeout']}
    collision = {'use_sim_time': cfg['runtime']['use_sim_time'], 'base_frame_id': cfg['experiment']['frames']['base'], 'odom_frame_id': cfg['experiment']['frames']['global'],
                 'cmd_vel_in_topic': cfg['experiment']['topics']['smoothed_cmd'], 'cmd_vel_out_topic': cfg['experiment']['topics']['collision_checked_cmd'],
                 'transform_tolerance': cfg['collision']['transform_tolerance'], 'source_timeout': cfg['collision']['source_timeout'],
                 'base_shift_correction': cfg['collision']['base_shift_correction'], 'stop_pub_timeout': cfg['collision']['stop_pub_timeout'],
                 'polygons': cfg['collision']['polygons'],
                 'FootprintApproach': {'type': cfg['collision']['FootprintApproach']['type'], 'action_type': cfg['collision']['FootprintApproach']['action_type'],
                                       'footprint_topic': cfg['experiment']['topics']['published_footprint'],
                                       # Same braking model as DWAL: v*t_bc >= v*T + v^2/(2a) for every v <= v_max.
                                       'time_before_collision': float(dynamic_config['reaction_time']) + float(limits['max_linear']) / (2.0 * float(limits['deceleration'])),
                                       'simulation_time_step': cfg['collision']['FootprintApproach']['simulation_time_step'], 'max_points': cfg['collision']['FootprintApproach']['max_points'],
                                       'visualize': cfg['collision']['FootprintApproach']['visualize'], 'enabled': cfg['collision']['FootprintApproach']['enabled']},
                 'observation_sources': cfg['collision']['observation_sources'],
                 'scan': {'type': cfg['collision']['scan']['type'], 'topic': cfg['experiment']['topics']['scan'], 'enabled': cfg['collision']['scan']['enabled']}}
    pipeline = {}
    pipeline.update(ros_params('/velocity_smoother', smoother))
    pipeline.update(ros_params('/collision_monitor', collision))
    pipeline.update(ros_params('/final_cmd_watchdog', {
        'use_sim_time': cfg['runtime']['use_sim_time'], 'input_timeout': timeouts['final_input'], 'output_rate': cfg['final_cmd_watchdog']['output_rate']}))
    (target/'command_pipeline.yaml').write_text(dump_yaml(pipeline))

    shared_common = {'use_sim_time': cfg['runtime']['use_sim_time'], 'odom_topic': cfg['experiment']['topics']['odom'],
                     'near_cluster_topic': cfg['experiment']['topics']['clusters_near'],
                     'far_cluster_topic': cfg['experiment']['topics']['clusters_far'],
                     'user_cmd_topic': cfg['experiment']['topics']['reference_cmd'], 'output_cmd_topic': cfg['experiment']['topics']['selected_cmd'],
                     'use_stamped_twist_input': cfg['shared_common']['use_stamped_twist_input'], 'use_stamped_twist_output': cfg['shared_common']['use_stamped_twist_output'],
                     'tracked_agents_topic': cfg['experiment']['topics']['tracked_agents_controller'],
                     'odom_timeout': timeouts['odom'], 'cluster_timeout': timeouts['clusters'],
                     'reference_timeout': timeouts['reference'],
                     'tracks_timeout': timeouts['tracks'],
                     'allow_no_cluster_passthrough': cfg['shared_common']['allow_no_cluster_passthrough'],
                     'personal_space': evaluation['personal_space'], 'social_weight': cfg['shared_common']['social_weight'],
                     'c_max': cfg['shared_common']['c_max'], 'alpha': cfg['shared_common']['alpha'], 's_min': cfg['shared_common']['s_min'],
                     'Kphi': cfg['shared_common']['Kphi'], 'Kmax': cfg['experiment']['dwal']['max_curvature'], 'v_low': cfg['shared_common']['v_low'], 'v_high': cfg['shared_common']['v_high'],
                     'intent.alpha': cfg['shared_common']['intent.alpha'], 'intent.beta': cfg['shared_common']['intent.beta'],
                     'intent.eta': cfg['shared_common']['intent.eta'], 'intent.sigma_min': cfg['shared_common']['intent.sigma_min'],
                     'intent.min_confidence': cfg['shared_common']['intent.min_confidence']}

    # User-turn filter (input4 § φίλτρο στροφής): validated here as well as in the controller.
    user_turn_filter_enabled = cfg['shared_common']['user_turn_filter_enabled']['when_true' if variable_dwal else 'when_false']
    if not isinstance(user_turn_filter_enabled, bool):
        raise ValueError('user_turn_filter_enabled must be true or false')
    if user_turn_filter_enabled and not variable_dwal:
        raise ValueError('user_turn_filter_enabled is only defined for dynamic DWAL')
    psi_max_deg = float(cfg['shared_common']['user_psi_max_deg'])
    if not (math.isfinite(psi_max_deg) and 0.0 < psi_max_deg < 90.0):
        raise ValueError('user_psi_max_deg must be in (0, 90)')
    user_psi_max = math.radians(psi_max_deg)
    if user_turn_filter_enabled and not cfg['shared_common']['user_pose_topic']:
        raise ValueError('user_turn_filter_enabled requires shared_common.user_pose_topic')
    shared_common.update({
        'variable_length': variable_dwal,
        'inplace_via_collision_monitor': cfg['shared_common']['inplace_via_collision_monitor'],
        'user_turn_filter_enabled': user_turn_filter_enabled,
        'user_psi_max': user_psi_max,
        'allow_inplace_rotation': cfg['shared_common']['allow_inplace_rotation']['when_true' if variable_dwal else 'when_false'],
        'user_pose_topic': cfg['shared_common']['user_pose_topic'],
        'user_pose_timeout': cfg['shared_common']['user_pose_timeout'],
        'intent_reference_radius': levels[-1] if variable_dwal else cfg['shared_common']['intent_reference_radius']['when_false'],
        'a_brake': limits['deceleration'],
        'reaction_time': dynamic_config['reaction_time'],
        'stop_margin': dynamic_config['longitudinal_margin'],
        'max_linear': limits['max_linear'], 'max_angular': limits['max_angular'],
        'prediction_horizon': dynamic_config['prediction_horizon'],
        'human_radius': exp['human_model']['radius'],
        'human_uncertainty': dynamic_config['human_base_uncertainty'],
        'human_uncertainty_growth': dynamic_config['human_uncertainty_growth'],
        'footprint': [v for point in footprint for v in point]})
    if variable_dwal:
        shared_common['near_cluster_topic'] = exp['topics']['clusters_far']
    for semantic in (False, True):
        shared = dict(shared_common)
        shared['semantic_mode'] = semantic
        (target/f'shared_control_{"on" if semantic else "off"}.yaml').write_text(
            dump_yaml(ros_params('/shared_controller', shared)))

    path_xy = [value for point in scenario_data['robot']['path_xy'] for value in point]
    task = {'global_frame': exp['frames']['global'], 'use_sim_time': cfg['runtime']['use_sim_time'], 'path_xy': path_xy,
            'timeout': evaluation['timeout'],
            'odom_topic': cfg['experiment']['topics']['odom'], 'path_topic': cfg['experiment']['topics']['path'],
            'actual_path_topic': cfg['experiment']['topics']['actual_path'],
            'wait_for_recorder': bool(wait_for_recorder),
            # every run starts its reference at the same simulator time, so the HuNav humans
            # (which move from t=0 on) are at the same place when the robot starts, in every
            # method of a pair; evaluation.py checks the actual start against this target
            'start_sim_time': float(evaluation_cfg['autonomous_start_sim_s'])}
    (target/'task.yaml').write_text(dump_yaml(ros_params('/local_task', task)))

    (target/'agents.yaml').write_text(dump_yaml(runtime_agents))
    self_filter_padding = cfg['scan_filter']['padding']
    scan_filter = {
        'use_sim_time': cfg['runtime']['use_sim_time'],
        'filter1': {
            'name': cfg['scan_filter']['filter1']['name'],
            'type': cfg['scan_filter']['filter1']['type'],
            'params': {
                'box_frame': cfg['experiment']['frames']['base'],
                'min_x': float(xmin - self_filter_padding),
                'max_x': float(xmax + self_filter_padding),
                'min_y': float(ymin - self_filter_padding),
                'max_y': float(ymax + self_filter_padding),
                'min_z': cfg['scan_filter']['filter1']['params']['min_z'], 'max_z': cfg['scan_filter']['filter1']['params']['max_z'], 'invert': cfg['scan_filter']['filter1']['params']['invert']}}}
    (target/'scan_filter.yaml').write_text(dump_yaml(ros_params('/scan_self_filter', scan_filter)))
    (target/'geometry.yaml').write_text(dump_yaml({
        'footprint':footprint, 'front_extent':float(xmax), 'rear_extent':float(-xmin),
        'laser_xyz':[laser_x,laser_y,laser_z], 'base_link_height':height,
        'description':'URDF-derived conservative visual/collision envelope; shared by all conditions.'}))
    (target/'scenario_manifest.yaml').write_text(dump_yaml({
        'scenario': scenario_data['name'],
        'scenario_config': str(scenario_data['_config_path']),
        'world': scenario_data['world'],
        'agents': scenario_data['agents'],
        'seed': seed,
        'robot': scenario_data['robot'],
        'intended_user': scenario_data['intended_user'],
        'evaluation': evaluation,
        'runtime_world': str(target/'scenario.world'),
        'runtime_agents': str(target/'agents.yaml'),
        'goal_variation': scenario_data.get('goal_variation'),
        'density': density, 'path_shape': path_shape}))
    (target/'evaluation.json').write_text(__import__('json').dumps({
        **evaluation_cfg, 'variant': variant,
        'duration_s': float(evaluation_cfg['duration_s']),
        'robot_model_name': cfg['simulation']['robot_name'],
        'controller': controller_name, 'seed': seed,
        'topics': {**evaluation_cfg['topics'], **exp['topics']},
        'reference_timeout_s': float(timeouts['reference']),
        'odom_timeout_s': float(timeouts['odom']),
        'global_frame': exp['frames']['global'],
        'reference_radius_m': float(evaluation_cfg['reference_radius_m']),
        'density': density, 'path_shape': path_shape,
        # clustering parameters of this run (fixed DWAL: correspondence upstream, no jump)
        'correspondence': dynamic_config['correspondence'] if variable_dwal else 'upstream',
        'length_jump_threshold': (float(dynamic_config['length_jump_threshold'])
                                  if variable_dwal and variant == 'dynamic_split' and active_split == 'jump' else None),
        'split_method': active_split if variable_dwal and variant == 'dynamic_split' else None,
        'change_point_penalty': (float(dynamic_config.get('change_point_penalty', 0.2))
                                 if variable_dwal and variant == 'dynamic_split' and active_split == 'change_point' else None),
        'dbscan_eps': (float(dynamic_config.get('dbscan_eps', 0.15))
                       if variable_dwal and variant == 'dynamic_split' and active_split == 'dbscan' else None),
        'reference_path_xy': scenario_data['robot']['path_xy'],
        'goal_tolerance_m': float(evaluation['goal_tolerance']),
    }, indent=2))
    (target/'resolved_config.yaml').write_text(dump_yaml({**cfg, 'selection': {'controller': 'dynamic_dwal' if variable_dwal else controller_name, 'scenario': scenario_data['name'], 'seed': seed, 'headless': headless, 'variant': variant}}))
    return target


if __name__ == '__main__':
    import argparse
    p = argparse.ArgumentParser()
    p.add_argument('description')
    p.add_argument('wrapper')
    p.add_argument('output')
    p.add_argument('--experiment-config')
    p.add_argument('--scenario')
    p.add_argument('--scenario-config')
    p.add_argument('--seed', type=int)
    p.add_argument('--headless', action=argparse.BooleanOptionalAction, default=None)
    p.add_argument('--controller')
    p.add_argument('--require-intended-user-support', action='store_true')
    p.add_argument('--density')
    p.add_argument('--path-shape')
    a = p.parse_args()
    prepare(a.description, a.wrapper, a.output, a.experiment_config, a.headless,
            a.scenario, a.scenario_config, a.seed, a.controller,
            a.require_intended_user_support, density=a.density, path_shape=a.path_shape)
