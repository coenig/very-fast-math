import os
import re
import glob
import json
import math
import hashlib
import shutil
from functools import lru_cache
from pathlib import Path
from typing import List, Dict, NamedTuple, Optional
import numpy as np
import platform
import ctypes
import ctypes.util
from contextlib import contextmanager
from ctypes import CDLL
from decimal import Decimal
from time import perf_counter


def save_simulation_snapshot(env, path, render=True, viz_state=None):
    from PIL import Image

    image = None
    if render:
        if env.unwrapped.viewer is None and env.unwrapped.config['offscreen_rendering']:
            from highway_env.envs.common.graphics import EnvViewer

            env.unwrapped.viewer = EnvViewer(env.unwrapped)
        if env.unwrapped.viewer is not None and env.unwrapped.viewer.offscreen:
            env.unwrapped.viewer.enabled = True
        image = env.render()
    if image is None:
        image = env.unwrapped.viewer.get_image()
    if viz_state is not None:
        viewer = env.unwrapped.viewer
        surface = viewer.screen if viewer.config['render_agent'] and not viewer.offscreen else viewer.sim_surface
        viz_state._draw_status(viewer, refresh=False, surface=surface)
        image = viewer.get_image()
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(image).save(path, 'PDF', resolution=150.0)


def ensure_empty_file(path: str) -> None:
    p = Path(path)

    if p.exists() and not p.is_file():
        return

    p.parent.mkdir(parents=True, exist_ok=True)
    with p.open('w'):
        pass


def normalize_ucd_parameters(parameters, source):
    normalized = {}
    final_fields = set()
    for key, value in parameters.items():
        final = key.startswith('!')
        name = key[1:] if final else key
        if not name or name.startswith('!'):
            raise ValueError(f'Invalid final parameter {key!r} in {source}')
        if name in normalized:
            raise ValueError(f'Duplicate parameter {name!r} after removing final markers in {source}')
        normalized[name] = value
        if final:
            final_fields.add(name)
    return normalized, final_fields


def _template_object(config, source, allow_final):
    if not isinstance(config, dict):
        raise ValueError(f'{source} must contain a #TEMPLATE object')
    final = '!#TEMPLATE' in config
    if final and '#TEMPLATE' in config:
        raise ValueError(f'{source} contains duplicate #TEMPLATE objects')
    key = '!#TEMPLATE' if final and allow_final else '#TEMPLATE'
    if not isinstance(config.get(key), dict):
        raise ValueError(f'{source} must contain a #TEMPLATE object')
    return config[key], final and allow_final


def _load_task_overrides(task_path, is_ucd, source_files=None):
    content = task_path.read_bytes()
    overrides = json.loads(content)
    values, final_template = _template_object(overrides, task_path, is_ucd)
    parent = overrides.get('EXTENDS', '')
    if not isinstance(parent, str) or (parent and not re.fullmatch(r'[^/\\]+\.tpl\.json', parent)):
        raise ValueError(f'Invalid EXTENDS in {task_path}: expected a task filename or empty string')
    final_fields = set()
    if is_ucd:
        values, final_fields = normalize_ucd_parameters(values, task_path)
    if source_files is not None:
        source_files[Path('master_templates') / task_path.name] = content
    return values, final_fields, parent, final_template


_FUNCTION_DEFINITION = re.compile(r'\s*@f\(\s*([A-Za-z_]\w*)')
_FUNCTION_CALL = re.compile(r'\b([A-Za-z_]\w*)\s*\(')
_FORMULA_VARIABLE = re.compile(r'@([A-Za-z_]\w*)\b(?!\s*\()')


def _formula_text(value):
    return json.dumps(value, ensure_ascii=False).replace('"', '')


def _formula_script(formulas):
    """Evaluate '#' formulas in template-preprocessing order, then dump the VFM heap."""
    keys = sorted(formulas)
    texts = {key: _formula_text(formulas[key]) for key in keys}
    defined = {key: match[1] for key in keys if (match := _FUNCTION_DEFINITION.match(texts[key]))}
    # The script parser rejects some unused LTL helpers, so only evaluate definitions reachable from calls.
    needed, pending = set(), [texts[key] for key in keys if key not in defined]
    while pending:
        for function in set(_FUNCTION_CALL.findall(pending.pop())) - needed:
            if function in defined.values():
                needed.add(function)
                pending += [texts[key] for key in keys if defined.get(key) == function]
    return ''.join(f'@{{{texts[key]}}}@.eval\n' for key in keys
                   if key not in defined or defined[key] in needed) + '@{0}@.vfmheap'


@lru_cache(maxsize=64)
def _formula_heap(script):
    """Run a checked VFM script and parse its heap dump as {address: (value, label)}."""
    size = 1 << 16
    with morty_script_context() as library:
        checked = library.expandScriptChecked
        checked.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t]
        checked.restype = ctypes.c_int
        while True:
            result = ctypes.create_string_buffer(size)
            failed = checked(script.encode('utf-8'), result, size)
            if not failed or len(result.value) < size - 1:
                break
            size *= 4
    output = result.value.decode('utf-8', errors='replace')
    if failed:
        raise ValueError(output)
    heap = {}
    dump = output.split('address\tvalue\t\tlabel', 1)[-1].split('--- end of used part of heap ---', 1)[0]
    for line in dump.splitlines():
        if line.strip():
            address, value, label = line.split('\t')[:3]
            heap[int(address.rstrip('*'))] = value, label.removesuffix(' (const)')
    return heap


def _heap_values(heap, names):
    """Map names to their heap value, the NaN-terminated array it points to, or None if undeclared."""
    addresses = {label: address for address, (_, label) in heap.items() if label}
    values = {}
    for name in names:
        value = heap[addresses[name]][0] if name in addresses else None
        pointer = math.nan if value is None else float(value)
        if pointer.is_integer() and int(pointer) in heap and not heap[int(pointer)][1]:
            value, address = [], int(pointer)
            while address in heap and not heap[address][1] and 'nan' not in heap[address][0]:
                value.append(heap[address][0])
                address += 1
        values[name] = value
    return values


def _heap_text(value):
    if value is None:
        return 'undeclared'
    if isinstance(value, list):
        return '[' + ', '.join(map(_heap_text, value)) + ']'
    return value.rstrip('0').rstrip('.') if '.' in value else value


def _check_final_formula_state(path, template, final_fields, tasks):
    """Reject task files that change @-variables or redefine functions of final ancestor formulas."""
    for name, (task_path, (values, _, parent, _)) in tasks.items():
        own = [_formula_text(value) for key, value in values.items() if key.startswith('#')]
        if not own:
            continue
        chain = [name]
        while parent in tasks and parent not in chain:
            chain.insert(0, parent)
            parent = tasks[parent][1][2]
        if parent:
            continue  # Missing parents and cycles are reported once the task is selected.
        layers = [(path, template, final_fields)] + [(tasks[item][0], *tasks[item][1][:2]) for item in chain]
        variables, functions = {}, {}
        for source, layer, finals in layers[:-1]:
            for key in sorted(key for key in finals if key.startswith('#')):
                text = _formula_text(layer[key])
                definition = _FUNCTION_DEFINITION.match(text)
                if definition:
                    functions.setdefault(definition[1], source)
                else:
                    for variable in _FORMULA_VARIABLE.findall(text):
                        variables.setdefault(variable, source)
        redefined = sorted({match[1] for text in own
                            if (match := _FUNCTION_DEFINITION.match(text)) and match[1] in functions})
        if redefined:
            raise ValueError(f'{task_path} cannot redefine final function(s) '
                             + ', '.join(f'{function} declared in {functions[function]}' for function in redefined))
        if not variables:
            continue
        states = []
        for count in (len(layers) - 1, len(layers)):
            formulas = {key: value for _, layer, _ in layers[:count] for key, value in layer.items() if key.startswith('#')}
            try:
                states.append(_heap_values(_formula_heap(_formula_script(formulas)), variables))
            except ValueError as error:
                raise ValueError(f'Cannot evaluate VFM formulas up to {layers[count - 1][0]}: {error}') from None
        changes = [f'{variable}: {_heap_text(states[0][variable])} -> {_heap_text(states[1][variable])} '
                   f'(declared in {variables[variable]})'
                   for variable in sorted(variables) if states[0][variable] != states[1][variable]]
        if changes:
            raise ValueError(f'{task_path} changes final formula variable(s) ' + '; '.join(changes))


def load_morty_config(path='morty/envmodel_config.tpl.json', *, source_files=None):
    """Load the effective config and optionally capture its selected source files as bytes."""
    path = Path(path)
    content = path.read_bytes()
    config = json.loads(content)
    if source_files is not None:
        source_files.clear()
        source_files[Path(path.name)] = content
    raw_template = config.get('#TEMPLATE', config.get('!#TEMPLATE')) if isinstance(config, dict) else None
    is_ucd = isinstance(raw_template, dict) and (raw_template.get('UCD') is True or raw_template.get('!UCD') is True)
    template, central_final = _template_object(config, path, is_ucd)
    final_fields = set()
    if is_ucd:
        template, final_fields = normalize_ucd_parameters(template, path)
        config.pop('!#TEMPLATE', None)
        config['#TEMPLATE'] = template
    task = template.get('UCD_EXP_NUM')
    if 'UCD_EXP_NUM' in template and (type(task) is not int or task < 0):
        raise ValueError('UCD_EXP_NUM must be a nonnegative integer')
    if template.get('UCD_TASK') == '':
        return config
    task_dir = path.parent / 'master_templates'
    if is_ucd:
        tasks = {candidate.name: (candidate, _load_task_overrides(candidate, is_ucd))
                 for candidate in sorted(task_dir.glob('*.tpl.json')) if candidate.is_file()}
        for candidate, (values, _, parent, _) in tasks.values():
            if central_final:
                raise ValueError(f'{candidate} cannot extend final template {path}')
            if parent in tasks and tasks[parent][1][3]:
                raise ValueError(f'{candidate} cannot extend final template {tasks[parent][0]}')
            protected = final_fields.intersection(values)
            if protected:
                raise ValueError(f'{candidate} cannot override final parameter(s) '
                                 f'{", ".join(sorted(protected))} declared in {path}')
            visited = {candidate.name}
            while parent in tasks and parent not in visited:
                visited.add(parent)
                ancestor, (_, ancestor_finals, parent, _) = tasks[parent]
                protected = ancestor_finals.intersection(values)
                if protected:
                    raise ValueError(f'{candidate} cannot override final parameter(s) '
                                     f'{", ".join(sorted(protected))} declared in {ancestor}')
        _check_final_formula_state(path, template, final_fields, tasks)
    explicit = 'UCD_TASK' in template
    if explicit:
        task_name = template['UCD_TASK']
        if not isinstance(task_name, str) or not re.fullmatch(r'[^/\\]+\.tpl\.json', task_name):
            raise ValueError('UCD_TASK must be a task filename')
        task_path = task_dir / task_name
    elif task is not None:
        task_path = task_dir / f'task_{task}.tpl.json'
        if not task_path.exists():
            matches = []
            for candidate in sorted(task_dir.glob('task_*-*.tpl.json')):
                match = re.fullmatch(r'task_([0-9]+)-([0-9]+)\.tpl\.json', candidate.name)
                if match is None or not candidate.is_file():
                    continue
                first, last = map(int, match.groups())
                if first > last:
                    raise ValueError(f'Task config range is reversed: {candidate}')
                if first <= task <= last:
                    matches.append(candidate)
            if len(matches) > 1:
                raise ValueError(f'Overlapping task config ranges for task {task}: {matches}')
            if not matches:
                return config
            task_path = matches[0]
    else:
        return config

    chain = []
    visited = set()
    while task_path is not None:
        if task_path in visited:
            raise ValueError(f'Task config inheritance cycle at {task_path}')
        visited.add(task_path)
        values, task_finals, parent, _ = _load_task_overrides(task_path, is_ucd, source_files)
        chain.append((task_path, values, task_finals))
        task_path = task_dir / parent if parent else None
    for task_path, values, task_finals in reversed(chain):
        protected = final_fields.intersection(values)
        if protected:
            raise ValueError(f'{task_path} cannot override final parameter(s) {", ".join(sorted(protected))}')
        if 'UCD_TASK' in values:
            raise ValueError(f'{task_path} cannot change UCD_TASK')
        if not explicit and 'UCD_EXP_NUM' in values and (type(values['UCD_EXP_NUM']) is not int
                                                        or values['UCD_EXP_NUM'] != task):
            raise ValueError(f'{task_path} cannot change UCD_EXP_NUM')
        template.update(values)
        final_fields.update(task_finals)
    if 'UCD_EXP_NUM' in template and (type(template['UCD_EXP_NUM']) is not int or template['UCD_EXP_NUM'] < 0):
        raise ValueError('UCD_EXP_NUM must be a nonnegative integer')
    return config


def load_run_settings(template):
    defaults = {
        'start_seed': ('UCD_START_SEED', 0),
        'steps_per_run': ('UCD_STEPS_PER_RUN', 300),
        'heading_adaptation': ('UCD_HEADING_ADAPTATION', -0.5),
        'allow_blind_steps': ('UCD_ALLOW_BLIND_STEPS', 1),
        'allow_crashed_steps': ('UCD_ALLOW_CRASHED_STEPS', 1),
        'min_iterations': ('UCD_MIN_ITERATIONS', 2),
        'mc_selection': ('UCD_MC_SELECTION', 'all'),
        'shortcut_bmc_slack': ('UCD_SHORTCUT_BMC_SLACK', None),
        'shortcut_probe_points': ('UCD_SHORTCUT_PROBE_POINTS', 0),
        'persistent_solver': ('UCD_PERSISTENT_SOLVER', False),
        'steer_every_frame': ('UCD_STEER_EVERY_FRAME', False),
        'junction_batch_recycling': ('UCD_JUNCTION_BATCH_RECYCLING', False),
        'junction_recycle_reaction_time': ('UCD_JUNCTION_RECYCLE_REACTION_TIME', 1.0),
        'junction_recycle_clearance': ('UCD_JUNCTION_RECYCLE_CLEARANCE', 5.0),
        'junction_recycle_junction_margin': ('UCD_JUNCTION_RECYCLE_JUNCTION_MARGIN', 5.0),
        'junction_recycle_preferred_offset': ('UCD_JUNCTION_RECYCLE_PREFERRED_OFFSET', 20.0),
    }
    settings = {}
    for name, (key, default) in defaults.items():
        value = template.get(key, default)
        if value is None and default is None:
            pass
        elif name in ('persistent_solver', 'steer_every_frame', 'junction_batch_recycling'):
            if type(value) is not bool:
                raise ValueError(f'{key} must be true or false')
        elif name in ('junction_recycle_reaction_time', 'junction_recycle_clearance'):
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError(f'{key} must be a finite nonnegative number')
        elif name == 'mc_selection':
            if value not in ('all', 'priority', 'adaptive'):
                raise ValueError(f'{key} must be all, priority, or adaptive')
        elif name in ('heading_adaptation', 'junction_recycle_junction_margin',
                  'junction_recycle_preferred_offset'):
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f'{key} must be a finite number')
        elif type(value) is not int or value < 0:
            raise ValueError(f'{key} must be a nonnegative integer')
        settings[name] = value
    return settings


def shortcut_bmc_bound(point_index, slack, full_bound):
    # Waypoint `point_index` of the previous plan lies point_index + 1 steps ahead.
    return min(full_bound, point_index + 1 + slack)

def shortcut_spec(specification, future_point):
    match = re.match(r'^\s*(INVARSPEC|LTLSPEC)\b', specification)
    if match is None:
        raise ValueError('Shortcut requires an INVARSPEC or LTLSPEC goal')
    prefix = 'LTLSPEC G ' if match.group(1) == 'LTLSPEC' else 'INVARSPEC '
    return prefix + '!(TRUE ' + future_point + ');'


class MCConfigSelector:
    def __init__(self, config_count, policy='adaptive', shortcut_probe_points=0):
        if config_count < 1:
            raise ValueError('At least one MC configuration is required')
        if policy not in ('adaptive', 'priority'):
            raise ValueError('MC selection policy must be adaptive or priority')
        self.config_count = config_count
        self.policy = policy
        self.shortcut_probe_points = shortcut_probe_points
        self.estimates = {}

    def record(self, config_index, shortcut, success, seconds):
        key = (shortcut, config_index)
        elapsed = max(float(seconds), 0.001)
        if key in self.estimates:
            old_elapsed, old_success = self.estimates[key]
            self.estimates[key] = ((old_elapsed + elapsed) / 2,
                                   (old_success + float(success)) / 2)
        else:
            self.estimates[key] = (elapsed, 0.75 if success else 0.25)

    def expected_cost(self, config_index, shortcut):
        estimate = self.estimates.get((shortcut, config_index))
        if estimate is None and shortcut:
            full_estimate = self.estimates.get((False, config_index))
            if full_estimate is not None:
                estimate = (full_estimate[0] / 10, full_estimate[1])
        if estimate is None:
            costs = [elapsed for (kind, _), (elapsed, success) in self.estimates.items()
                     if kind == shortcut and success >= 0.5]
            estimate = (min(costs) if costs else (0.1 if shortcut else 1.0), 0.5)
        return estimate[0] / max(estimate[1], 0.05)

    def ordered_configs(self, shortcut, indices):
        if self.policy == 'priority':
            return sorted(indices)
        return sorted(indices, key=lambda index: (self.expected_cost(index, shortcut), index))

    def queries(self, shortcut_count, max_shortcut_priority, plan_priority=None):
        full_configs = self.ordered_configs(False, range(self.config_count))
        eligible = range(min(self.config_count, max_shortcut_priority + 1)) if max_shortcut_priority is not None else []
        shortcut_configs = self.ordered_configs(True, eligible)
        attempted_shortcuts = set()
        if self.shortcut_probe_points and shortcut_count and shortcut_configs:
            # Cheap bounded probes: follow the current plan's next waypoints before replanning.
            probe_configs = shortcut_configs[:1]
            if plan_priority in eligible and plan_priority not in probe_configs:
                probe_configs.append(plan_priority)
            for point_index in range(min(self.shortcut_probe_points, shortcut_count)):
                for config_index in probe_configs:
                    attempted_shortcuts.add((config_index, point_index))
                    yield config_index, point_index
        elif (shortcut_count and shortcut_configs
                and self.expected_cost(shortcut_configs[0], True) <= self.expected_cost(full_configs[0], False)):
            for config_index in shortcut_configs[:2]:
                attempted_shortcuts.add((config_index, 0))
                yield config_index, 0
        for config_index in full_configs:
            yield config_index, None
        for shortcut_index in range(shortcut_count):
            for config_index in self.ordered_configs(True, eligible):
                if (config_index, shortcut_index) not in attempted_shortcuts:
                    yield config_index, shortcut_index


def min_max_curr(successful_so_far, done_so_far, max_to_expect):
    percent = 100 * successful_so_far / done_so_far
    min_good = 100 * successful_so_far / max_to_expect
    max_good = 100 * (max_to_expect - done_so_far + successful_so_far) / max_to_expect
        
    return str(round(min_good, 1)) + "% <= " + str(round(percent, 1)) + "% <= " + str(round(max_good, 1)) + "%"

# Pure pursuit.
def dpoint_following_angle(dpoint_y, ego_y, heading, ddist, bwd):
    return heading - math.atan((dpoint_y - ego_y) * bwd / ddist)

# A car's control frame is the (long, lat) frame of a straight section, given as (angle_rad, source_x, source_y).
# Same convention as to_global in the C++ input/output mapping; section 0 at 0/0/0 is the identity.
IDENTITY_FRAME = (0.0, 0.0, 0.0)

def fixed_section_values(config, key):
    return [float(value) for value in re.findall(r"@\((-?[0-9.]+)\)@", str(config.get(key, "")))]

def fixed_section_frames(config):
    ids, xs, ys, angles = (fixed_section_values(config, key) for key in
                           ("FIXED_SECTION_IDs", "FIXED_SECTION_SOURCE_Xs",
                            "FIXED_SECTION_SOURCE_Ys", "FIXED_SECTION_ANGLEs"))
    return {int(i): (math.radians(a), x, y) for i, x, y, a in zip(ids, xs, ys, angles)}

def fixed_section_lengths(config):
    return {int(section): length for section, length in zip(
        fixed_section_values(config, "FIXED_SECTION_IDs"), fixed_section_values(config, "FIXED_SECTION_LENGTHs"))}

def frame_to_world(frame, long_pos, lat_pos, lat_center):
    angle, sx, sy = frame
    ca, sa = math.cos(angle), math.sin(angle)
    return (sx + long_pos * ca - lat_pos * sa + lat_center * sa,
            sy + long_pos * sa + lat_pos * ca + lat_center * (1.0 - ca))

def world_to_frame(frame, x, y, lat_center):
    angle, sx, sy = frame
    ca, sa = math.cos(angle), math.sin(angle)
    dx = x - sx - lat_center * sa
    dy = y - sy - lat_center * (1.0 - ca)
    return dx * ca + dy * sa, -dx * sa + dy * ca

class ControlState(NamedTuple):
    """The frame in which the controller measures a car's plan points (with the lateral center that
    world_to_frame and frame_to_world rotate it about), and the car's long and lat position, long speed
    (times its backward sign) and heading in that frame."""
    frame: tuple
    lat_center: float
    x: float
    y: float
    v: float
    heading: float

def control_state(frame, lat_center, observation, backward=1):
    """ControlState of an observed car (a kinematics row: presence, x, y, vx, vy, heading)."""
    angle = frame[0]
    x, y = world_to_frame(frame, observation[1], observation[2], lat_center)
    v = (observation[3] * math.cos(angle) + observation[4] * math.sin(angle)) * backward
    return ControlState(frame, lat_center, x, y, v, observation[5] - angle - math.pi * (1 - backward) / 2)

def own_control_state(observation):
    """ControlState of a forward-driving car in its own frame (x ahead along its heading). Unlike the fixed
    frame of a section it follows the car through a turn; on a straight road both give the same steering."""
    return control_state((float(observation[5]), float(observation[1]), float(observation[2])), 0.0, observation)

def distance_to_plan_point(observation, point, section_frames, section_lengths, lat_center, road_half_width):
    """Distance in m that a forward-driving junction car has to cover along its heading to reach a plan point.

    On a straight section the progress along the road counts, corrected for the car's angle to it. The projection on
    the heading would mix in the lateral offset of a lane change: a slow car that points away from its target lane
    would measure no distance and never start. In a turn the projection on the car's own heading is used."""
    heading = float(observation[5])
    for section, frame in section_frames.items():
        x, y = world_to_frame(frame, observation[1], observation[2], lat_center)
        alignment = math.cos(heading - frame[0])
        if 0.0 <= x <= section_lengths[section] and abs(y - lat_center) <= road_half_width and alignment > 0.5:
            return (world_to_frame(frame, point[0], point[1], lat_center)[0] - x) / alignment
    return world_to_frame((heading, float(observation[1]), float(observation[2])), point[0], point[1], 0.0)[0]

def pure_pursuit_steering(target_y, ego_y, heading, distance, wheelbase, min_lookahead, backward=1):
    """Steering angle in rad, clipped to the action range [-1, 1], of the pure-pursuit curvature law
    delta = atan(2 L sin(alpha) / L_d) towards a target `distance` m ahead (at least `min_lookahead`) at the lateral
    coordinate `target_y`, for a car at lateral coordinate `ego_y` with `heading`, all in the car's control frame."""
    ddist = max(distance, min_lookahead)
    alpha = -dpoint_following_angle(target_y, ego_y, heading, ddist, backward)
    lookahead_dist = max(float(np.hypot(ddist, target_y - ego_y)), min_lookahead)
    return float(np.clip(np.arctan2(2.0 * wheelbase * np.sin(alpha), lookahead_dist), -1.0, 1.0))

def frame_steering_target(frame, points, minimum):
    """The point that FrameSteering aims at from a car in its own `frame` (heading, x, y), given the next plan points
    in world coordinates: the first one at least `minimum` m ahead of the car (interpolated on the polyline through
    the points when it lies between two of them), or the last one if none is that far ahead."""
    previous = None
    for point in points:
        ahead = world_to_frame(frame, point[0], point[1], 0.0)[0]
        if ahead >= minimum:
            if previous is None:
                return point
            (x0, y0), ahead0 = previous
            fraction = (minimum - ahead0) / (ahead - ahead0)
            return (x0 + fraction * (point[0] - x0), y0 + fraction * (point[1] - y0))
        previous = (point, ahead)
    return points[-1]

class FrameSteering:
    """Steering of a forward-driving car recomputed at every simulation frame (UCD_STEER_EVERY_FRAME).

    highway-env applies a policy action in the first frame of a policy step and calls every vehicle's act() without an
    action before each frame. Installed on a car, this keeps the stored acceleration and, at each of these calls,
    replaces the steering by the pure-pursuit law in the car's own frame aimed at its next plan point (the one to reach
    at the end of the policy step); once that point is less than `min_ahead` m ahead of the car, it aims at the point
    that far ahead on the polyline through the following plan points. Without plan `points` the steering of the
    policy action is kept. After `drive_at`, the stored acceleration is replaced as well: the car changes to the given
    speed as fast as allowed and then holds it."""

    def __init__(self, vehicle, wheelbase, min_lookahead, min_ahead):
        self.vehicle, self.wheelbase, self.min_lookahead, self.min_ahead = vehicle, wheelbase, min_lookahead, min_ahead
        self.points = []  # Plan points after the current one, in world coordinates.
        self.target_speed = None
        vehicle.act = self.act

    def drive_at(self, speed, max_acceleration, frame_seconds):
        """Follow the model's motion, which uses the new speed for the whole step. Reaching the same point with one
        constant acceleration would end at 2 * new - old speed, doubling every planned change. None: keep the action."""
        self.target_speed, self.max_acceleration, self.frame_seconds = speed, max_acceleration, frame_seconds

    def act(self, action=None):
        type(self.vehicle).act(self.vehicle, action)
        if self.points:
            frame = (float(self.vehicle.heading), float(self.vehicle.position[0]), float(self.vehicle.position[1]))
            ahead, lateral = world_to_frame(frame, *frame_steering_target(frame, self.points, self.min_ahead), 0.0)
            self.vehicle.action['steering'] = pure_pursuit_steering(lateral, 0.0, 0.0, ahead, self.wheelbase,
                                                                    self.min_lookahead)
        if self.target_speed is not None:
            self.vehicle.action['acceleration'] = float(np.clip(
                (self.target_speed - self.vehicle.speed) / self.frame_seconds, -self.max_acceleration, self.max_acceleration))

def same_future_point(first, second):
    """Whether two stored waypoints agree in everything but their velocity tolerance lines."""
    def fixed_lines(point):
        return [line.strip() for line in point.strip().splitlines() if '.v ' not in line]
    return fixed_lines(first) == fixed_lines(second)

def last_matching_future_point(future_points, index):
    """Index of the last stored waypoint equal to future_points[index].

    A connector stitch can make the stored plan replay its prefix, so a reached waypoint
    can occur again further along; the genuine continuation follows its last occurrence."""
    return max(i for i, point in enumerate(future_points) if same_future_point(point, future_points[index]))

@lru_cache(maxsize=256)
def _connector_curve(origin, origin_from, target, target_from, samples=1000):
    # Same arc as extractVehPosFromNusmvFile: cubic Bezier whose inner control points lie a third of the
    # endpoint distance along the two section directions, sampled for arc-length lookup.
    origin, origin_from, target, target_from = (np.array(point, dtype=float)
                                                for point in (origin, origin_from, target, target_from))
    third = np.linalg.norm(target - origin) / 3.0

    def towards(direction):
        length = np.linalg.norm(direction)
        return direction * (third / length) if length > 0 else direction

    first_control, second_control = origin + towards(origin - origin_from), target + towards(target - target_from)
    t = np.linspace(0.0, 1.0, samples + 1)[:, None]
    points = ((1 - t) ** 3 * origin + 3 * (1 - t) ** 2 * t * first_control
              + 3 * (1 - t) * t ** 2 * second_control + t ** 3 * target)
    lengths = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(points, axis=0).T))))
    return points, lengths

def future_point_world_coords(future_point, nonegos, dist_scale, num_actual_lanes, num_technical_lanes, lane_width,
                              section_frames=None, section_lengths=None):
    """Global [x, y] per car for a stored waypoint (a `future_point_*.txt` body), as extractVehPosFromNusmvFile
    places trace states. Positions are relative to the car's section or connector; waypoints without section
    identity (single-section models) lie on section 0. Returns None if a value or connector geometry is missing."""
    section_frames = section_frames or {}
    section_lengths = section_lengths or {}
    y_max_tech = lane_width * (num_actual_lanes * (1.0 - 1.0 / (2.0 * num_technical_lanes)) - 0.5)
    lat_center = lane_width * (num_actual_lanes - 1) / 2.0
    coords = []
    for car in range(nonegos):
        values = {}
        for name in ('abs_pos', 'on_normalized_lane', 'on_straight_section', 'traversion_from', 'traversion_to'):
            match = re.search(re.escape(f'env.veh___6{car}9___.{name}') + r'\s*=\s*(-?\d+)', future_point)
            if match is not None:
                values[name] = int(match.group(1))
        if 'abs_pos' not in values or 'on_normalized_lane' not in values:
            return None
        long_pos = values['abs_pos'] / dist_scale
        lat_pos = y_max_tech - values['on_normalized_lane'] * 2.0 * num_actual_lanes / num_technical_lanes
        section = values.get('on_straight_section', 0)
        if section >= 0:
            coords.append(list(frame_to_world(section_frames.get(section, IDENTITY_FRAME), long_pos, lat_pos, lat_center)))
            continue
        origin, target = values.get('traversion_from', -1), values.get('traversion_to', -1)
        if any(section_id not in section_frames or section_id not in section_lengths for section_id in (origin, target)):
            return None
        points, lengths = _connector_curve(
            frame_to_world(section_frames[origin], section_lengths[origin], lat_pos, lat_center),
            frame_to_world(section_frames[origin], 0.0, lat_pos, lat_center),
            frame_to_world(section_frames[target], 0.0, lat_pos, lat_center),
            frame_to_world(section_frames[target], section_lengths[target], lat_pos, lat_center))
        along = min(max(long_pos, 0.0), lengths[-1])
        coords.append([float(np.interp(along, lengths, points[:, 0])), float(np.interp(along, lengths, points[:, 1]))])
    return coords

JUNCTION_EXITS = {0: (1, 3), 1: (3, 1)}  # parity of a junction vehicle -> (straight exit, turn exit)

def junction_route(index):
    """Straight route (source section, exit section) of junction vehicle `index`: even IDs 0 -> 1, odd IDs 2 -> 3."""
    return (0, 1) if index % 2 == 0 else (2, 3)

def allowed_sections(config):
    """{car: set of section ids} of NONEGO_ALLOWED_SECTIONS, or {} if the model ignores it (it is only used with
    COMPACT_LOCATION_STATE). Cars without an entry may use every section."""
    if config.get('COMPACT_LOCATION_STATE') is not True:
        return {}
    entries = re.findall(r'@\(@\((-?\d+)\)@@\(((?:@\(-?\d+\)@)*)\)@\)@', str(config.get('NONEGO_ALLOWED_SECTIONS', '')))
    return {int(car): {int(section) for section in re.findall(r'@\((-?\d+)\)@', sections)} for car, sections in entries}

def junction_exits(config, nonegos):
    """Exit sections each junction vehicle may end up on, straight exit first: those of its straight and turn exit that
    its allowed sections contain. A route fixed by the allowed sections (for example 0 -> 3) has one exit."""
    allowed = allowed_sections(config)
    exits = []
    for index in range(nonegos):
        sections = allowed.get(index)
        usable = tuple(exit_id for exit_id in JUNCTION_EXITS[index % 2] if sections is None or exit_id in sections)
        if (sections is not None and junction_route(index)[0] not in sections) or not usable:
            raise ValueError(f'NONEGO_ALLOWED_SECTIONS must give junction vehicle {index} its source section '
                             f'{junction_route(index)[0]} and one of the exits {JUNCTION_EXITS[index % 2]}')
        exits.append(usable)
    return exits

def furthest_exit(vehicle, exit_ids, section_frames, lat_center):
    """(exit section, long, lat) in the frame of the exit along which the vehicle is furthest; a vehicle on one of
    the junction's exits is behind the start of the other one."""
    return max(((exit_id, *world_to_frame(section_frames[exit_id], *vehicle.position, lat_center)) for exit_id in exit_ids),
               key=lambda entry: entry[1])

def _vehicle_exits(index, exits):
    return exits[index] if exits is not None else (junction_route(index)[1],)

def junction_recycling_due(vehicles, section_frames, section_lengths, lat_center, dist_scale, plan_continues=False,
                           threshold=10, brake_decel=3.0, step_seconds=0.5, margin=5.0, exits=None):
    """Whether vehicles that crossed the junction should be recycled after this step.

    Recycling discards the stored plan. While it can still be followed (`plan_continues`), crossed vehicles
    stay on their exit roads and are recycled together once every vehicle is on its exit road (a query from
    a goal state would end the run) or once a crossed vehicle could otherwise not stop before the end of its
    exit road, which the model does not let it pass. `exits` gives the exit sections per vehicle (see
    junction_exits); without it, every vehicle drives straight."""
    if not plan_continues:
        return True
    progress = []
    for index, vehicle in enumerate(vehicles):
        exit_id, exit_long, _ = furthest_exit(vehicle, _vehicle_exits(index, exits), section_frames, lat_center)
        progress.append((exit_id, exit_long, max(float(vehicle.speed), 0.0)))
    if all(exit_long > 0 for _, exit_long, _ in progress):
        return True
    return any(exit_long * dist_scale > threshold
               and section_lengths[exit_id] - exit_long <= speed * step_seconds + speed ** 2 / (2.0 * brake_decel) + margin
               for exit_id, exit_long, speed in progress)

def recycle_junction_vehicles(vehicles, section_frames, section_lengths, lat_center, dist_scale,
                              threshold=10, collision_vehicles=None, brake_decel=3.0, reaction_time=1.0,
                              lane_corridor=4.0, junction_margin=5.0, speed_range=None, rng=None, clearance=5.0,
                              preferred_offset=20.0, exits=None):
    """Teleport vehicles that crossed the junction back onto their source section.

    A vehicle has crossed once it is `threshold` model units beyond the start of one of its exit sections (`exits`
    per vehicle, see junction_exits; without it, the straight exit). A spawn spot keeps a static clearance (vehicle
    boxes enlarged by `clearance` meters in length and width) to all vehicles and a speed-dependent following gap
    (reaction distance + braking-distance difference at `brake_decel`) to same-direction vehicles within
    `lane_corridor` laterally, ahead and behind. The recycled speed is capped so the vehicle can still stop
    `junction_margin` before the junction from the section start. `preferred_offset` is the desired distance before
    the end of the source section, subject to the stopping and collision constraints."""
    recycled = []
    collision_vehicles = vehicles if collision_vehicles is None else collision_vehicles
    for index, vehicle in enumerate(vehicles):
        source_id = junction_route(index)[0]
        source = section_frames[source_id]
        _, target_long, target_lat = furthest_exit(vehicle, _vehicle_exits(index, exits), section_frames, lat_center)
        if target_long * dist_scale <= threshold:
            continue
        section_length = section_lengths[source_id]
        preferred = max(0.0, section_length - preferred_offset)
        safe_speed = math.sqrt(2.0 * brake_decel * max(0.0, section_length - junction_margin))
        if speed_range is not None and safe_speed < speed_range[0]:
            continue
        speed = min(rng.uniform(*speed_range) if speed_range is not None else abs(vehicle.speed), safe_speed)
        vehicle_length, vehicle_width = vehicle.LENGTH + clearance, vehicle.WIDTH + clearance
        radius = math.hypot(vehicle_length, vehicle_width) / 2
        others = []
        for other in collision_vehicles:
            if other is vehicle:
                continue
            other_long, other_lat = world_to_frame(source, *other.position, lat_center)
            other_speed = other.speed * math.cos(other.heading - source[0])
            others.append((other, other_long, other_lat, other_speed,
                           math.cos(other.heading - source[0]) > 0.5 and abs(other_lat - target_lat) < lane_corridor))

        def following_gap_ok(long_pos):
            for other, other_long, _, other_speed, same_lane in others:
                if not same_lane:
                    continue
                gap = abs(other_long - long_pos) - (vehicle.LENGTH + other.LENGTH) / 2
                rear_speed, front_speed = (speed, other_speed) if other_long >= long_pos else (other_speed, speed)
                rear_speed, front_speed = max(rear_speed, 0.0), max(front_speed, 0.0)
                needed = rear_speed * reaction_time + max(0.0, rear_speed ** 2 - front_speed ** 2) / (2.0 * brake_decel)
                if gap < needed:
                    return False
            return True

        latest_stop_pos = section_length - junction_margin - speed ** 2 / (2.0 * brake_decel)
        start = max(0.0, min(preferred, latest_stop_pos))
        for offset in range(math.ceil(start) + 1):
            long_pos = max(0.0, start - offset)
            position = frame_to_world(source, long_pos, target_lat, lat_center)
            if any(math.hypot(position[0] - other.position[0], position[1] - other.position[1])
                   <= radius + math.hypot(max(other.LENGTH, vehicle_length), max(other.WIDTH, vehicle_width)) / 2
                   for other in collision_vehicles if other is not vehicle):
                continue
            if not following_gap_ok(long_pos):
                continue
            vehicle.position[0], vehicle.position[1] = position
            vehicle.heading = source[0]
            vehicle.speed = speed
            recycled.append(index)
            break
    return recycled

def place_junction_wave(vehicles, section_frames, section_lengths, lat_center, dist_scale, laterals, exits=None, **spawn):
    """Place all junction vehicles on their approach roads like one recycled wave (`spawn` and `exits` as in
    recycle_junction_vehicles), keeping the given lateral positions. Returns False and leaves the
    vehicles unchanged if not all of them fit."""
    saved = [(vehicle.position.copy(), vehicle.heading, vehicle.speed) for vehicle in vehicles]
    for index, (vehicle, lateral) in enumerate(zip(vehicles, laterals)):
        exit_id = _vehicle_exits(index, exits)[0]
        # Far apart beyond the junction, so that only vehicles placed before constrain a spawn spot.
        vehicle.position[:] = frame_to_world(section_frames[exit_id], 1000.0 + 100.0 * index, lateral, lat_center)
    if len(recycle_junction_vehicles(vehicles, section_frames, section_lengths, lat_center, dist_scale,
                                     threshold=0, exits=exits, **spawn)) == len(vehicles):
        return True
    for vehicle, (position, heading, speed) in zip(vehicles, saved):
        vehicle.position[:] = position
        vehicle.heading, vehicle.speed = heading, speed
    return False

def randomize_until_collision_free(env, base_positions, rng, y_min_tech, y_max_tech,
                                   pos_scale=10.0, lat_scale=10.0,
                                   collision_margin=0.5, max_retries=1000,
                                   frames=None, lat_center=0.0):
    """Jitter all controlled vehicles around their deterministic base positions with a gaussian
    offset and re-draw the whole set until no two cars collide. The gaussian jitter can place two
    cars on top of each other, which highway-env would immediately flag as a crash; redrawing all
    cars together (rather than only the offending one) keeps the accepted positions statistically
    independent of a rejected colliding draw. Base positions are (long, lat) in each car's frame
    (identity by default); cars are aligned with multiples of pi/2, so an AABB overlap test on
    LENGTH/WIDTH is exact. Vehicle positions are mutated in place; if no
    collision-free layout is found within max_retries, warns and keeps the last draw."""
    vehs = env.unwrapped.controlled_vehicles
    frames = frames or [IDENTITY_FRAME] * len(vehs)

    def half_extents(v):
        c, s = abs(math.cos(v.heading)), abs(math.sin(v.heading))
        return (c * v.LENGTH + s * v.WIDTH) / 2.0, (s * v.LENGTH + c * v.WIDTH) / 2.0

    def collision_free():
        for a in range(len(vehs)):
            for b in range(a + 1, len(vehs)):
                va, vb = vehs[a], vehs[b]
                (ax, ay), (bx, by) = half_extents(va), half_extents(vb)
                if abs(va.position[0] - vb.position[0]) < ax + bx + collision_margin and \
                   abs(va.position[1] - vb.position[1]) < ay + by + collision_margin:
                    return False
        return True

    for _attempt in range(max_retries):
        # shift cars a little with gauss distribution (scale is deviation in meters for 2/3).
        for i, vehicle in enumerate(vehs):
            long_pos = base_positions[i][0] + rng.normal(loc=0.0, scale=pos_scale)
            long_pos = max(0.0, long_pos) # Clamp to non-negative longitudinal position
            lat_pos = base_positions[i][1] + rng.normal(loc=0.0, scale=lat_scale)
            # Clamp lateral position to valid road boundaries.
            lat_pos = max(min(lat_pos, y_max_tech), y_min_tech)
            vehicle.position[0], vehicle.position[1] = frame_to_world(frames[i], long_pos, lat_pos, lat_center)
        if collision_free():
            return
    print(f"Warning: no collision-free start configuration found after {max_retries} "
          f"attempts; continuing with the last drawn one.")

def maxDifferenceArray(A):
    maxDiff = -1
    for i in range(len(A)):
        for j in range(len(A)):
            maxDiff = max(maxDiff, abs(A[j] - A[i]))
    return maxDiff

def inverseSortingArray(egos_x: List[float]):
    b = True
    for i in range(len(egos_x) - 1):
        b = b and (egos_x[i + 1] < egos_x[i])
    return b


def _latest_nuxmv_runtime_seconds(config_name: str, generated_path_prefix: str):
    """Return latest nuXmv runtime in seconds from mc_runtimes.txt for a given config.

    Parameters:
    - config_name: name of the config directory
    - generated_path_prefix: prefix path where config dirs live
    """
    runtime_file = os.path.join(generated_path_prefix + config_name, 'mc_runtimes.txt')
    if not os.path.exists(runtime_file):
        return np.nan

    try:
        with open(runtime_file, "r", encoding="utf-8", errors="ignore") as f:
            lines = f.readlines()
    except OSError:
        return np.nan

    for line in reversed(lines):
        if "nuXmv" not in line:
            continue
        m = re.search(r"(\d+):(\d+):(\d+(?:\.\d+)?)\s+time elapsed", line)
        if m:
            hours = int(m.group(1))
            minutes = int(m.group(2))
            seconds = float(m.group(3))
            return hours * 3600 + minutes * 60 + seconds

    return np.nan
 
def _hash_file(path: str) -> str:
    h = hashlib.md5()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(8192), b''):
            h.update(chunk)
    return h.hexdigest()

def _snapshot_configs(ucd_config_prios_str: List[str], generated_path_prefix: str, restrict_to: Optional[Dict[str, List[str]]] = None):
    """Return {config_name: {rel_path: md5_hex}} for all config dirs.
    If restrict_to is given, only include rel_paths present in that dict."""
    snap = {}
    for config_name in ucd_config_prios_str:
        config_dir = generated_path_prefix + config_name
        allowed = restrict_to.get(config_name) if restrict_to else None
        file_hashes = {}
        for dirpath, _, filenames in os.walk(config_dir):
            for fname in filenames:
                full_path = os.path.join(dirpath, fname)
                rel_path = os.path.relpath(full_path, config_dir)
                if allowed is not None and rel_path not in allowed:
                    continue
                file_hashes[rel_path] = _hash_file(full_path)
        snap[config_name] = file_hashes
    return snap

def _save_source_configs_to_archive(run_id, generated_path_prefix, source_files):
    archive_path = Path(f'{generated_path_prefix}/detailed_archive/run_{run_id}/source_config')
    for relative_path, content in source_files.items():
        destination = archive_path / relative_path
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes(content)

def _save_merged_config_to_archive(run_id, generated_path_prefix, config):
    archive_path = Path(f'{generated_path_prefix}/detailed_archive/run_{run_id}/merged_config.tpl.json')
    merged = dict(config)
    merged['#TEMPLATE'] = dict(config['#TEMPLATE'], UCD_TASK='')
    archive_path.parent.mkdir(parents=True, exist_ok=True)
    archive_path.write_text(json.dumps(merged, indent=3) + '\n', encoding='utf-8')

def _save_configs_to_archive(seedo: int, subfolder: str, generated_path_prefix: str, ucd_config_prios_str: List[str], restrict_to: Optional[Dict[str, List[str]]] = None):
    """Copy config files into the detailed archive under the given subfolder.
    If restrict_to is given ({config_name: set_of_rel_paths}), only copy those files."""
    archive_path = f'{generated_path_prefix}/detailed_archive/run_{seedo}/{subfolder}/'
    for config_name in ucd_config_prios_str:
        config_dir = generated_path_prefix + config_name
        allowed = restrict_to.get(config_name) if restrict_to else None
        for dirpath, _, filenames in os.walk(config_dir):
            for fname in filenames:
                full_path = os.path.join(dirpath, fname)
                rel_path = os.path.relpath(full_path, config_dir)
                if allowed is not None and rel_path not in allowed:
                    continue
                dest = os.path.join(archive_path + config_name, rel_path)
                os.makedirs(os.path.dirname(dest), exist_ok=True)
                shutil.copy2(full_path, dest)

def archive(seedo: int, global_counter: int, detailed_archive_flag: bool, generated_path_prefix: str, ucd_config_prios_str: List[str], snapshot_hashes: Dict[str, Dict[str, str]], selected_config: Optional[str] = None):
    if detailed_archive_flag:
        archive_path = f'{generated_path_prefix}/detailed_archive/run_{seedo}/iteration_{global_counter}/'
        if not os.path.exists(archive_path):
            os.makedirs(archive_path)
        for config_name in ucd_config_prios_str:
            config_dir = generated_path_prefix + config_name
            baseline = snapshot_hashes.get(config_name, {})
            for dirpath, _, filenames in os.walk(config_dir):
                for fname in filenames:
                    full_path = os.path.join(dirpath, fname)
                    rel_path = os.path.relpath(full_path, config_dir)
                    current_hash = _hash_file(full_path)
                    if rel_path not in baseline or baseline[rel_path] != current_hash:
                        dest = os.path.join(archive_path + config_name, rel_path)
                        os.makedirs(os.path.dirname(dest), exist_ok=True)
                        shutil.copy2(full_path, dest)
        # Record which config was selected this iteration. This is the single source
        # of truth for downstream tooling: it cannot be reliably reconstructed from
        # the raw archived files.
        if selected_config:
            with open(os.path.join(archive_path, 'selected_config.txt'), 'w') as f:
                f.write(selected_config + '\n')

def _run_seed_map_path(generated_path_prefix: str) -> str:
    return generated_path_prefix + "/run_seeds.json"

def dump_run_seed_map(run_seed_map: Dict[int, int], generated_path_prefix: str) -> None:
    """Persist the run_id -> seed mapping so a later --dryrun can reproduce the exact
    car initialization for each run ID. Keys are stored as strings (JSON requirement)."""
    path = _run_seed_map_path(generated_path_prefix)
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w") as f:
        json.dump({str(run_id): seed for run_id, seed in run_seed_map.items()}, f, indent=2, sort_keys=True)

def load_run_seed_pairs(generated_path_prefix: str):
    """Load the persisted run_id -> seed mapping as a list of (run_id, seed) pairs sorted by
    run_id. Returns an empty list if no mapping file exists (e.g. pre-split archives)."""
    path = _run_seed_map_path(generated_path_prefix)
    if not os.path.exists(path):
        return []
    try:
        with open(path) as f:
            data = json.load(f)
    except (OSError, ValueError):
        return []
    return [(int(run_id), int(seed)) for run_id, seed in sorted(data.items(), key=lambda kv: int(kv[0]))]

def discard_run_files(run_id: int, generated_path_prefix: str, ucd_config_prios_str: List[str], mc_results_offsets: Dict[str, int]) -> None:
    """Remove every on-disk artifact of a run that was excluded for failing before the
    minimum-iterations threshold, so excluded runs leave no data/statistics/archives behind."""
    # Per-run debug plots.
    for name in (f"mc_runtime_debug_{run_id}.pdf", f"cex_length_debug_{run_id}.pdf"):
        plot_path = f"{generated_path_prefix}/{name}"
        if os.path.exists(plot_path):
            os.remove(plot_path)

    # Recorded videos.
    for video_file in glob.glob(f"{generated_path_prefix}/videos/vid_{run_id}*"):
        try:
            os.remove(video_file)
        except OSError:
            pass

    # Detailed archive folder and any (partial) zip for this run.
    archive_folder = f"{generated_path_prefix}/detailed_archive/run_{run_id}"
    if os.path.isdir(archive_folder):
        shutil.rmtree(archive_folder, ignore_errors=True)
    for zip_file in glob.glob(f"{generated_path_prefix}/detailed_archive/run_{run_id}.zip*"):
        try:
            os.remove(zip_file)
        except OSError:
            pass

    # Truncate the per-config MC results log back to its pre-run length, dropping this run's lines.
    for config_name, offset in mc_results_offsets.items():
        results_path = generated_path_prefix + config_name + "/morty_mc_results.txt"
        if os.path.exists(results_path):
            with open(results_path, "r+b") as f:
                f.truncate(offset)


def clear_previous_plans(generated_path_prefix: str, ucd_config_prios_str: List[str]) -> None:
    """Remove the previous run's traces and stored plans, which the native planner would otherwise reuse."""
    for config_name in ucd_config_prios_str:
        package = Path(generated_path_prefix + config_name)
        for path in [package / 'debug_trace_array.txt', *package.glob('future_point_*.txt')]:
            path.unlink(missing_ok=True)


class RunScheduler:
    """Decouples simulation seeds from run IDs.

    In a normal run it keeps issuing fresh seeds and only advances the run ID once a run is
    committed (i.e. it reached the min-iterations threshold), so early, unsolvable failures
    neither consume a run ID nor leave artifacts behind. In a dry run it instead replays the
    recorded (run_id, seed) pairs so the exact same car initialization is reproduced.

    Usage:
        scheduler = RunScheduler(generated_path_prefix, max_exps, args.dryrun)
        for run_id, seed in scheduler:
            ... run ...
            if valid:
                scheduler.commit()   # advances run_id and persists the seed
            # otherwise just continue; the next seed reuses the same run_id
    """

    def __init__(self, generated_path_prefix: str, max_exps: int, dryrun: bool, persist: bool = True,
                 start_seed: int = 0):
        self.generated_path_prefix = generated_path_prefix
        self.max_exps = max_exps
        self.dryrun = bool(dryrun)
        self.persist = persist
        self.run_id = 0
        self.seed = start_seed - 1
        self.run_seed_map: Dict[int, int] = {}
        if self.dryrun:
            # Backward compatibility with archives created before the seed/run_id split.
            self.dryrun_pairs = load_run_seed_pairs(generated_path_prefix) or [(i, start_seed + i) for i in range(max_exps)]
        else:
            self.dryrun_pairs = None
            if self.persist:
                dump_run_seed_map(self.run_seed_map, generated_path_prefix)
        self.dryrun_index = 0

    def __iter__(self):
        return self

    def __next__(self):
        if self.dryrun:
            if self.dryrun_index >= len(self.dryrun_pairs):
                raise StopIteration
            self.run_id, self.seed = self.dryrun_pairs[self.dryrun_index]
            self.dryrun_index += 1
        else:
            if self.run_id >= self.max_exps:
                raise StopIteration
            self.seed += 1  # run_id advances only once a run turns out to be valid (see commit()).
        return self.run_id, self.seed

    def commit(self):
        """Persist the seed for the current run_id and advance to the next run ID.

        No-op for dry runs, which iterate a fixed (run_id, seed) list."""
        if not self.dryrun:
            if self.persist:
                self.run_seed_map[self.run_id] = self.seed
                dump_run_seed_map(self.run_seed_map, self.generated_path_prefix)
            self.run_id += 1


def snapshot_mc_results_offsets(ucd_config_prios_str: List[str], generated_path_prefix: str) -> Dict[str, int]:
    """Record the current byte length of each config's morty_mc_results.txt so that an excluded
    run's appended lines can later be truncated away again (see discard_run)."""
    offsets = {}
    for config_name in ucd_config_prios_str:
        results_path = generated_path_prefix + config_name + "/morty_mc_results.txt"
        offsets[config_name] = os.path.getsize(results_path) if os.path.exists(results_path) else 0
    return offsets


def run_reached_threshold(success: bool, global_counter: int, min_iterations: int, dryrun: bool) -> bool:
    """Whether a run counts as valid. A dry run and any (quick) success always count; a genuine
    run counts once it reached min_iterations iterations. Only early FAILURES return False."""
    return bool(dryrun) or success or global_counter >= min_iterations


def discard_run(run_id: int, generated_path_prefix: str, ucd_config_prios_str: List[str],
                mc_results_offsets: Dict[str, int], all_cex_length_histories: dict,
                all_selected_runtime_histories: dict) -> None:
    """Undo everything an excluded (early-failing) run produced: drop its in-memory statistics,
    regenerate the cumulative plots without it, and delete its on-disk artifacts."""
    from .morty_debug_plots import plot_cex_lengths_cumulative, plot_mc_runtimes_cumulative

    all_cex_length_histories.pop(run_id, None)
    all_selected_runtime_histories.pop(run_id, None)
    plot_cex_lengths_cumulative(all_cex_length_histories, f"{generated_path_prefix}/cex_length_debug_all.pdf")
    plot_mc_runtimes_cumulative(all_selected_runtime_histories, f"{generated_path_prefix}/mc_runtime_debug_all.pdf")
    plot_mc_runtimes_cumulative(all_selected_runtime_histories, f"{generated_path_prefix}/mc_runtime_debug_all_log.pdf", log_scale=True)
    discard_run_files(run_id, generated_path_prefix, ucd_config_prios_str, mc_results_offsets)

if platform.system() == 'Windows':
    kernel32 = ctypes.WinDLL('kernel32', use_last_error=True)
    kernel32.FreeLibrary.argtypes = [ctypes.c_void_p]
    kernel32.FreeLibrary.restype = ctypes.c_int
elif platform.system() == 'Linux':
    libc = ctypes.CDLL(ctypes.util.find_library('c'))
    libc.dlclose.argtypes = [ctypes.c_void_p]
    libc.dlclose.restype = ctypes.c_int
    
@contextmanager
def clean_library_context(lib_path):
    try:
        lib = ctypes.CDLL(lib_path)
        yield lib
    finally:
        if 'lib' in locals():
            handle = lib._handle
            
            if platform.system() == 'Windows':
                kernel32.FreeLibrary(handle)
            elif platform.system() == 'Linux':
                libc.dlclose(handle)
        else:
            print("Warning: Library object not found for cleanup.")
               
_live_morty_lib = None


@contextmanager
def morty_script_context(live=False):
    global _live_morty_lib

    # Assum Linux until...
    dll_name = 'libvfm.so'
    dll_dir = './lib'
    
    if platform.system() == 'Windows': # ...proven otherwise.
        dll_name = 'VFM_MAIN_LIB.dll'
        dll_dir = os.path.join(os.getcwd(), 'bin')
        # Ensure the directory with native DLLs is discoverable on Windows so CDLL can load dependencies.
        # Add bin to PATH if not already present (works on Python 3.7+).
        if dll_dir not in os.environ.get('PATH', ''):
            os.environ['PATH'] = dll_dir + os.pathsep + os.environ.get('PATH', '')
   
    if live:
        if _live_morty_lib is None:
            morty_lib = ctypes.CDLL(dll_dir + '/' + dll_name)
            try:
                morty_lib.setMortyLiveMode.argtypes = [ctypes.c_bool]
                morty_lib.setMortyLiveMode.restype = None
            except AttributeError as error:
                raise RuntimeError('--live requires rebuilding the native VFM library') from error
            morty_lib.expandScript.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t]
            morty_lib.expandScript.restype = ctypes.c_char_p
            _live_morty_lib = morty_lib
        _live_morty_lib.setMortyLiveMode(True)
        yield _live_morty_lib
        return

    with clean_library_context(dll_dir + '/' + dll_name) as morty_lib:
        if _live_morty_lib is not None:
            _live_morty_lib.setMortyLiveMode(False)
        morty_lib.expandScript.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t]
        morty_lib.expandScript.restype = ctypes.c_char_p
        
        yield morty_lib

def success_condition_variables(positions, laterals, velocities, nonegos, section_frames=None):
    """Define VFM scalars and per-vehicle fields exposed to success conditions.

    Add inputs here and pass newly needed observations from the caller.
    Vehicle fields become both veh_<field>[i] and veh_<i>.<field>.
    """
    scalars = {
        'NONEGOS': nonegos,
    }
    for section_id, (angle, source_x, source_y) in (section_frames or {}).items():
        scalars[f'fixed_section_{section_id}.source.x'] = source_x
        scalars[f'fixed_section_{section_id}.source.y'] = source_y
        scalars[f'fixed_section_{section_id}.angle'] = angle
    vehicles = {
        'x': positions,
        'y': laterals,
        'v': velocities,
    }
    return scalars, vehicles


def evaluate_success_condition(condition, positions, laterals, velocities, nonegos, *, section_frames=None, live=False):
    if not isinstance(condition, str) or not condition.strip() or '@{' in condition or '}@' in condition:
        raise ValueError('UCD_SUCCESS_CONDITION must be a nonempty VFM expression without script tags')
    scalars, vehicles = success_condition_variables(positions, laterals, velocities, nonegos, section_frames)
    if any(len(values) != nonegos for values in vehicles.values()):
        raise ValueError('Success-condition vehicle arrays must match NONEGOS')
    normalized_scalars = []
    for name, value in scalars.items():
        value = float(value)
        if not math.isfinite(value) or not math.isfinite(ctypes.c_float(value).value):
            raise ValueError(f'Non-finite or out-of-range {name} in success condition')
        normalized_scalars.append((name, value))
    normalized = []
    for field, values in vehicles.items():
        numbers = []
        for index, value in enumerate(values):
            value = float(value)
            if not math.isfinite(value) or not math.isfinite(ctypes.c_float(value).value):
                raise ValueError(f'Non-finite or out-of-range veh_{index}.{field} in success condition')
            numbers.append(value)
        normalized.append((field, numbers))
    if condition.strip() in ('true', 'false', '1', '0'):
        return condition.strip() in ('true', '1')
    assignments = [f'@{name} = {format(Decimal(repr(value)), "f")}' for name, value in normalized_scalars]
    for field, values in normalized:
        assignments.append(f'@veh_{field} = array({len(values)})')
        for index, value in enumerate(values):
            number = format(Decimal(repr(value)), 'f')
            assignments.append(f'@veh_{field}[{index}] = {number}')
            assignments.append(f'@veh_{index}.{field} = {number}')
    script = '@{' + '; '.join(assignments) + '; ' + condition + '}@.eval'
    result = ctypes.create_string_buffer(4096)
    with morty_script_context(live=live) as library:
        try:
            checked = library.expandScriptChecked
        except AttributeError as error:
            raise RuntimeError('Success conditions require rebuilding the native VFM library') from error
        checked.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t]
        checked.restype = ctypes.c_int
        if checked(script.encode('utf-8'), result, ctypes.sizeof(result)):
            raise ValueError(f'Invalid UCD_SUCCESS_CONDITION: {result.value.decode("utf-8", errors="replace")}')
    try:
        value = float(result.value.decode('utf-8'))
    except ValueError as error:
        raise ValueError('UCD_SUCCESS_CONDITION did not produce a boolean result') from error
    if value not in (0.0, 1.0):
        raise ValueError('UCD_SUCCESS_CONDITION must evaluate to 0 or 1')
    return bool(value)

# --- How to use
# for item in [...]:
#     with morty_script_context() as morty_lib:
#         # morty_lib is already loaded, configured, and will be cleaned up
#         res1 = morty_lib.expandScript(b"call_one", b"data", 1024)
#         res2 = morty_lib.expandScript(b"call_two", b"data", 1024)


# ============================================================================
# Visualization / painting helpers.
# These keep highway-env rendering monkey-patches and geometry math out of the
# pure model-checking loop in morty.py. Nothing here is needed for the MC logic
# itself; it only affects how frames are drawn.
# ============================================================================

# --- Fixed geometry of the generated plain_road PNG -------------------------
# Measured directly from a generated plain_road_0.png (2400x1820, see repo
# memory plain-road-image-geometry.md). The generator (Plain2DTranslator) is
# Euclidean in meters: the lane-based lateral layout is already resolved into
# pixels when painting, so the SAME pixels-per-meter applies to BOTH axes (no
# stretch, no per-axis scale). We therefore use one uniform scale:
#   image_px = world_m * BG_PIXELS_PER_METER + BG_ZERO_PIXEL   (per axis)
# The PNG is regenerated for the current scene each step and already contains
# the full, correct road graph (merges/branches/curves) at the right places, so
# we blit it EXACTLY ONCE with a single uniform scale (no tiling, no stretch).
# A fixed image pixel is pinned to world x=0 (ego-independent). If the road is
# shorter than the visible region, the fix is to generate a longer road, NOT to
# repeat pixels (which would corrupt non-straight graphs).
# T&E knobs:
#   * BG_PIXELS_PER_METER = 12: CONFIRMED. Lane 48 px / 4.0 m; scaled road width
#     matches HE exactly. Same value governs longitudinal spacing (dashes).
#   * BG_ZERO_PIXEL_X = 500 (Plain2DTranslator x-offset; world x 0 -> image x 500).
#   * BG_ZERO_PIXEL_Y = 1019: CONFIRMED. Center of the road band.
BG_PIXELS_PER_METER = 12.0
BG_ZERO_PIXEL_X = 0.0
BG_ZERO_PIXEL_Y = 961.0
CAMERA_PADDING_M = 30.0
CAMERA_TRANSITION_HOLD_FRAMES = 20
CAMERA_TRANSITION_ALPHA = 0.01


def load_visualization_settings(template):
    defaults = {
        'zoom_to_roads': ('UCD_VISU_ZOOM_TO_ROADS', -1.0),
        'screen_width': ('UCD_VISU_SCREEN_WIDTH', 1500),
        'screen_height': ('UCD_VISU_SCREEN_HEIGHT', 200),
        'camera_padding': ('UCD_VISU_CAMERA_PADDING_M', CAMERA_PADDING_M),
        'camera_hold_frames': ('UCD_VISU_CAMERA_TRANSITION_HOLD_FRAMES', CAMERA_TRANSITION_HOLD_FRAMES),
        'camera_alpha': ('UCD_VISU_CAMERA_TRANSITION_ALPHA', CAMERA_TRANSITION_ALPHA),
    }
    settings = {}
    for name, (key, default) in defaults.items():
        value = template.get(key, default)
        if name in ('screen_width', 'screen_height', 'camera_hold_frames'):
            valid = type(value) is int and value >= (0 if name == 'camera_hold_frames' else 1)
        else:
            valid = type(value) in (int, float) and math.isfinite(value)
            if valid:
                valid = (value != 0 if name == 'zoom_to_roads' else
                         0 < value <= 1 if name == 'camera_alpha' else value >= 0)
        if not valid:
            raise ValueError(f'{key} has an invalid value: {value!r}')
        settings[name] = value
    return settings


class CameraFramingState:
    """Keep a padded camera frame stable while the scene changes.

    Frame edges wait for a few stable frames and then ease toward their targets,
    avoiding jumps when vehicles appear or disappear.
    """

    def __init__(self, padding=CAMERA_PADDING_M,
                 transition_hold_frames=CAMERA_TRANSITION_HOLD_FRAMES,
                 transition_alpha=CAMERA_TRANSITION_ALPHA):
        if not math.isfinite(padding) or padding < 0:
            raise ValueError("Camera padding must be a finite nonnegative number")
        if type(transition_hold_frames) is not int or transition_hold_frames < 0:
            raise ValueError("Camera transition hold must be a nonnegative integer")
        if not math.isfinite(transition_alpha) or not 0 < transition_alpha <= 1:
            raise ValueError("Camera transition alpha must be in (0, 1]")
        self.padding = float(padding)
        self.transition_hold_frames = transition_hold_frames
        self.transition_alpha = float(transition_alpha)
        self._frame = None
        self._transition_frames = [0, 0, 0, 0]
        self._transition_directions = [0, 0, 0, 0]

    @property
    def bounding_box(self):
        if self._frame is None:
            return None
        return dict(zip(("xmin", "ymin", "xmax", "ymax"), self._frame))

    def hold_current(self):
        self._reset_transitions()
        return self.bounding_box

    def _reset_transitions(self, index=None):
        if index is None:
            self._transition_frames = [0, 0, 0, 0]
            self._transition_directions = [0, 0, 0, 0]
            return
        self._transition_frames[index] = 0
        self._transition_directions[index] = 0

    def _ease_edge(self, index, target):
        delta = target - self._frame[index]
        if math.isclose(delta, 0.0, abs_tol=1e-9):
            self._reset_transitions(index)
            return

        direction = 1 if delta > 0 else -1
        if self._transition_directions[index] != direction:
            self._reset_transitions(index)
            self._transition_directions[index] = direction
        self._transition_frames[index] += 1
        if self._transition_frames[index] > self.transition_hold_frames:
            self._frame[index] += self.transition_alpha * delta

    def update(self, scene_bbox):
        scene = np.array([scene_bbox["xmin"], scene_bbox["ymin"],
                          scene_bbox["xmax"], scene_bbox["ymax"]], dtype=float)
        if not np.all(np.isfinite(scene)):
            raise ValueError("Scene bounding box must contain finite coordinates")
        if scene[0] > scene[2] or scene[1] > scene[3]:
            raise ValueError("Scene bounding box coordinates are reversed")

        desired = scene + np.array([-self.padding, -self.padding,
                                    self.padding, self.padding])
        if self._frame is None:
            self._frame = desired
            return self.bounding_box

        for index, lower_edge in ((0, True), (1, True), (2, False), (3, False)):
            current = self._frame[index]
            outside = scene[index] < current if lower_edge else scene[index] > current
            shrinking = desired[index] > current if lower_edge else desired[index] < current
            target_direction = 1 if desired[index] > current else -1 if desired[index] < current else 0
            continuing = target_direction == self._transition_directions[index] != 0
            if outside or shrinking or continuing:
                self._ease_edge(index, desired[index])
            else:
                self._reset_transitions(index)

        return self.bounding_box


def set_world_surface_camera(surface, bounding_box, zoom=1.0):
    """Apply a world-coordinate bounding box to a highway-env WorldSurface."""
    target_width_m = max(1.0, bounding_box["xmax"] - bounding_box["xmin"])
    target_height_m = max(1.0, bounding_box["ymax"] - bounding_box["ymin"])
    scale_x = surface.get_width() / target_width_m
    scale_y = surface.get_height() / target_height_m
    surface.scaling = min(scale_x, scale_y) * zoom
    surface.origin = np.array([
        (bounding_box["xmin"] + bounding_box["xmax"]) / 2.0,
        (bounding_box["ymin"] + bounding_box["ymax"]) / 2.0,
    ]) - np.array([
        surface.get_width() / (2.0 * surface.scaling),
        surface.get_height() / (2.0 * surface.scaling),
    ])


def reset_world_surface_camera(env):
    """Discard camera history so a manually initialized scene is framed anew."""
    viewer = env.unwrapped.viewer
    if viewer is not None:
        viewer.sim_surface._morty_camera_framing = None


PLANNED_POSITION_COLORS = ((200, 0, 0), (0, 200, 0), (0, 0, 255),
                           (255, 255, 0), (255, 0, 255), (0, 150, 150),
                           (255, 255, 255), (100, 100, 100), (200, 200, 200))


class VizState:
    """Shared mutable state for the visualization monkey-patches.

    Held in a single object so the patched render callbacks (installed once) and
    the main loop in morty.py refer to the same containers by reference. This is
    what lets the MC loop stay free of loose module-level globals.
    """

    def __init__(self):
        self.trajectories = {}    # vehicle id -> list of [x, y, priority]
        self.pp_targets = {}      # vehicle id -> [x, y] pure-pursuit target
        self.car_colors = {}      # vehicle id -> planned-position color
        self.selected_cnt = None  # currently active CEX priority (for coloring)
        self.shortcut_level = None
        self.pos_to_draw = []     # (coord, color, length_m, width_m, heading) planned MC boxes
        self.zones_to_draw = []   # (outline, color) lane stretches blocked by a car's next planned position
        self.status = ""
        self.run_id = None
        self.seed = None
        self.mc_running = False
        self._status_font = None
        self._status_viewer = None
        self.mc_cycle_seconds = 0.0
        self.mc_config_seconds = {}
        self.last_mc_ms = None

    def begin_mc_cycle(self):
        self.mc_cycle_seconds = 0.0
        self.mc_config_seconds.clear()

    @contextmanager
    def measure_mc_query(self, enabled=True, config_name=None):
        if not enabled:
            yield
            return
        started = perf_counter()
        try:
            yield
        finally:
            elapsed = perf_counter() - started
            self.mc_cycle_seconds += elapsed
            if config_name is not None:
                self.mc_config_seconds[config_name] = self.mc_config_seconds.get(config_name, 0.0) + elapsed

    def finish_mc_cycle(self):
        self.last_mc_ms = self.mc_cycle_seconds * 1000

    def attach_status(self, env):
        viewer = env.unwrapped.viewer
        if viewer is None or viewer.offscreen or not viewer.enabled:
            return
        self._status_font = None
        original_display = viewer.display
        window_size = viewer.screen.get_size()

        def display_with_status():
            import pygame

            # Undo user resizes (some WMs ignore SDL's fixed-size hint); video frames must keep one size.
            surface = pygame.display.get_surface()
            if surface is not None and surface.get_size() != window_size:
                viewer.screen = pygame.display.set_mode(window_size)
            original_display()
            self._draw_status(viewer)

        viewer.display = display_with_status

    def set_status(self, env, text, mc_running=False):
        viewer = env.unwrapped.viewer
        if viewer is None or viewer.offscreen or not viewer.enabled:
            return
        self.status = text
        self.mc_running = mc_running
        self._draw_status(viewer)

    def _draw_status(self, viewer, refresh=True, surface=None):
        if not self.status and self.last_mc_ms is None and self.run_id is None and self.selected_cnt is None:
            return
        import pygame

        if not pygame.font.get_init():
            pygame.font.init()
            self._status_font = None
        if self._status_font is None or self._status_viewer is not viewer:
            self._status_font = pygame.font.Font(None, 22)
            self._status_viewer = viewer
        if surface is None:
            surface = viewer.screen
        strip = pygame.Rect(0, 0, surface.get_width(), 30)
        background = (255, 221, 92) if self.mc_running else (229, 235, 239)
        pygame.draw.rect(surface, background, strip)
        text = self.status
        if self.run_id is not None:
            text = f"Run {self.run_id} | Seed {self.seed}" + (f" | {text}" if text else "")
        available_width = max(0, strip.width - 16)
        summary = []
        if self.selected_cnt is not None:
            summary.append(f"Prio {self.selected_cnt}")
            summary.append(f"Shortcut {self.shortcut_level if self.shortcut_level is not None else 'infinite'}")
        if self.last_mc_ms is not None:
            summary.append(f"MC time: {self.last_mc_ms:.1f} ms")
        if summary:
            timing = self._status_font.render(" | ".join(summary), True, (25, 30, 35))
            surface.blit(timing, (strip.width - timing.get_width() - 8,
                                 (strip.height - timing.get_height()) // 2))
            available_width = max(0, available_width - timing.get_width() - 16)
        if self._status_font.size(text)[0] > available_width:
            while text and self._status_font.size(text + "...")[0] > available_width:
                text = text[:-1]
            text = text + "..." if text else ""
        label = self._status_font.render(text, True, (25, 30, 35))
        surface.blit(label, (8, (strip.height - label.get_height()) // 2))
        if refresh:
            pygame.display.update(strip)
            pygame.event.pump()


def get_scene_bounding_box(env, car_ids):
    """
    Finds the tightest axis-aligned (unrotated) bounding box that contains 
    every point of the specified cars in the highway-env scene.
    
    Args:
        env: The highway-env / gymnasium environment instance.
        car_ids (list): List of vehicle IDs to include.
        
    Returns:
        dict: A dictionary containing the bounding box boundaries:
              xmin, ymin, xmax, ymax and the box dimensions.
    """
    all_corners = []
    
    # Access all active vehicles in the current road scene
    vehicles = env.unwrapped.road.vehicles
    
    # Filter for the requested cars based on ID
    # Note: Depending on your wrapper/setup, you can match by ID, or index.
    # Here, we assume vehicles can be filtered or matched. If you have unique custom IDs:
    target_vehicles = [v for v in vehicles if getattr(v, 'id', None) in car_ids]
    
    # Fallback if your vehicles do not have an 'id' attribute (match by list index):
    if not target_vehicles:
        for idx, v in enumerate(vehicles):
            if idx in car_ids:
                target_vehicles.append(v)
                
    if not target_vehicles:
        raise ValueError(
            f"No IDs found in scene. Specified: {car_ids}, Available: {vehicles}")

    for vehicle in target_vehicles:
        # Correctly unpack position coordinates
        x, y = vehicle.position[0], vehicle.position[1]
        heading = vehicle.heading
        length = vehicle.LENGTH
        width = vehicle.WIDTH
        
        # Define corners relative to the vehicle's center (local coordinates)
        local_corners = np.array([
            [length / 2,  width / 2],
            [length / 2, -width / 2],
            [-length / 2, -width / 2],
            [-length / 2,  width / 2]
        ])
        
        # 2. Construct 2D rotation matrix for the heading angle
        cos_h = np.cos(heading)
        sin_h = np.sin(heading)
        rotation_matrix = np.array([
            [cos_h, -sin_h],
            [sin_h,  cos_h]
        ])
        
        # 3. Rotate and translate corners to global coordinates
        global_corners = (local_corners @ rotation_matrix.T) + np.array([x, y])
        all_corners.extend(global_corners)
        
    # 4. Find the global minimum and maximum across all gathered corners
    all_corners = np.array(all_corners)
    x_min, y_min = np.min(all_corners, axis=0)
    x_max, y_max = np.max(all_corners, axis=0)
    
    return {
        "xmin": x_min,
        "ymin": y_min,
        "xmax": x_max,
        "ymax": y_max,
        "width": x_max - x_min,
        "height": y_max - y_min
    }


def blit_background_rigid(surface, image, world_ref_x_m, world_ref_y_m, num_lanes,
                          pixels_per_meter=BG_PIXELS_PER_METER,
                          ref_pixel_x=BG_ZERO_PIXEL_X,
                          ref_pixel_y=BG_ZERO_PIXEL_Y):
    """
    Blit the generated road PNG so image pixel (ref_pixel_x, ref_pixel_y) lands
    exactly on world coordinate (world_ref_x_m, world_ref_y_m) under the current
    camera. A SINGLE uniform scale is used for both axes (the source PNG is
    Euclidean in meters, so it must not be stretched) and the image is blitted
    exactly once: it already encodes the full road graph for the current scene,
    so there is nothing to tile. The reference pixel stays pinned to the given
    world coordinate, keeping the road fixed regardless of the ego.
    """
    import pygame

    # screen px per image px = (screen px / world m) / (image px / world m)
    scale = surface.scaling / pixels_per_meter
    src_w, src_h = image.get_size()
    scaled_w = max(1, int(round(src_w * scale)))
    scaled_h = max(1, int(round(src_h * scale)))
    # Nearest-neighbour scale (not smoothscale) so the (0,0,0) colorkey stays
    # exact and no anti-aliased near-black fringe leaks through.
    scaled_bg = pygame.transform.scale(image, (scaled_w, scaled_h))
    scaled_bg.set_colorkey((0, 0, 0))

    anchor_screen_x, anchor_screen_y = surface.vec2pix((world_ref_x_m, world_ref_y_m))
    blit_x = anchor_screen_x - ref_pixel_x * scale
    # TODO: replace 4 with actual lane width; TODO: find out why odd num_lanes behave differently than even.
    blit_y = anchor_screen_y - (ref_pixel_y + (num_lanes - 1.0) * pixels_per_meter * 4.0 / 2.0 - 1.0 * (num_lanes - 1) % 2) * scale

    surface.blit(scaled_bg, (int(round(blit_x)), int(round(blit_y))))


def get_road_world_rect(env):
    """
    Compute the world-space rectangle (in meters) covered by the HE road network,
    including lateral lane width. Returns (x_min, y_min, width, height).
    """
    road = env.unwrapped.road
    xs = []
    ys = []
    for lane in road.network.lanes_list():
        for longitudinal in (0.0, lane.length):
            half_width = lane.width_at(longitudinal) / 2.0
            for lateral in (-half_width, half_width):
                pos = lane.position(longitudinal, lateral)
                xs.append(float(pos[0]))
                ys.append(float(pos[1]))
    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)
    return x_min, y_min, x_max - x_min, y_max - y_min


def get_background_world_rect(image, world_ref_x_m, world_ref_y_m, num_lanes,
                              pixels_per_meter=BG_PIXELS_PER_METER,
                              ref_pixel_x=BG_ZERO_PIXEL_X,
                              ref_pixel_y=BG_ZERO_PIXEL_Y):
    """Return the world-space rectangle covered by the generated background image."""
    src_w, src_h = image.get_size()
    lane_offset_px = (num_lanes - 1.0) * pixels_per_meter * 4.0 / 2.0 - 1.0 * (num_lanes - 1) % 2
    anchor_pixel_y = ref_pixel_y + lane_offset_px

    x_min = world_ref_x_m - ref_pixel_x / pixels_per_meter
    x_max = world_ref_x_m + (src_w - ref_pixel_x) / pixels_per_meter
    y_min = world_ref_y_m - anchor_pixel_y / pixels_per_meter
    y_max = world_ref_y_m + (src_h - anchor_pixel_y) / pixels_per_meter
    return x_min, y_min, x_max - x_min, y_max - y_min


def get_background_content_pixel_bbox(image, black_tol=10):
    """Return the tight pixel bbox (px_min_x, px_min_y, px_max_x, px_max_y) of the
    non-black (i.e. actual road) content in the generated background PNG.

    The PNG is padded with (0,0,0) black that is rendered transparent via the
    colorkey, so its raw rectangle is much larger than the drawn road. Framing on
    this content bbox avoids centering on that empty padding. Returns None if the
    image is entirely black.
    """
    import pygame

    arr = pygame.surfarray.array3d(image)  # shape (width, height, 3)
    mask = np.any(arr > black_tol, axis=2)  # True where a pixel is non-black
    cols = np.any(mask, axis=1)  # any content per x-column
    rows = np.any(mask, axis=0)  # any content per y-row
    if not cols.any() or not rows.any():
        return None
    xs = np.where(cols)[0]
    ys = np.where(rows)[0]
    return int(xs[0]), int(ys[0]), int(xs[-1]), int(ys[-1])


def get_background_content_world_rect(image, world_ref_x_m, world_ref_y_m, num_lanes,
                                      content_px_bbox=None,
                                      pixels_per_meter=BG_PIXELS_PER_METER,
                                      ref_pixel_x=BG_ZERO_PIXEL_X,
                                      ref_pixel_y=BG_ZERO_PIXEL_Y):
    """World-space rectangle covered by the actual (non-black) road content of the
    generated background image, using the same pixel<->world anchoring as
    blit_background_rigid. Falls back to the full-image rect if there is no
    content. Returns (x_min, y_min, width, height)."""
    if content_px_bbox is None:
        content_px_bbox = get_background_content_pixel_bbox(image)
    if content_px_bbox is None:
        return get_background_world_rect(
            image, world_ref_x_m, world_ref_y_m, num_lanes,
            pixels_per_meter, ref_pixel_x, ref_pixel_y)

    px_min_x, px_min_y, px_max_x, px_max_y = content_px_bbox
    lane_offset_px = (num_lanes - 1.0) * pixels_per_meter * 4.0 / 2.0 - 1.0 * (num_lanes - 1) % 2
    anchor_pixel_y = ref_pixel_y + lane_offset_px

    x_min = world_ref_x_m + (px_min_x - ref_pixel_x) / pixels_per_meter
    x_max = world_ref_x_m + (px_max_x - ref_pixel_x) / pixels_per_meter
    y_min = world_ref_y_m + (px_min_y - anchor_pixel_y) / pixels_per_meter
    y_max = world_ref_y_m + (px_max_y - anchor_pixel_y) / pixels_per_meter
    return x_min, y_min, x_max - x_min, y_max - y_min


class SimulationWindowClosed(SystemExit):
    pass


def install_window_close_handler():
    """Exit cleanly (running atexit hooks) when the window gets a quit event.

    highway-env would call env.close() and then crash in render() on the dropped viewer.
    SDL also posts a quit event when the Wayland connection is lost.
    """
    import pygame
    from highway_env.envs.common.graphics import EnvViewer

    original_handle_events = EnvViewer.handle_events

    def handle_events(self):
        if pygame.event.peek(pygame.QUIT):
            pygame.display.quit()
            raise SimulationWindowClosed("Simulation window closed (by the user or a lost display connection).")
        original_handle_events(self)

    EnvViewer.handle_events = handle_events


_x11_io_error_hook = None


def install_x11_io_error_hook(callback):
    """Run callback before Xlib terminates the process (bypassing atexit) on a lost X server connection."""
    global _x11_io_error_hook
    library = ctypes.util.find_library('X11')
    if _x11_io_error_hook is not None or library is None:
        return
    xlib = CDLL(library)
    xlib.XSetIOErrorHandler.restype = ctypes.c_void_p
    xlib.XSetIOErrorHandler.argtypes = [ctypes.c_void_p]
    handler_type = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p)
    previous = None

    def on_io_error(display):
        callback()
        return previous(display) if previous else 0

    _x11_io_error_hook = handler_type(on_io_error)
    address = xlib.XSetIOErrorHandler(ctypes.cast(_x11_io_error_hook, ctypes.c_void_p))
    previous = handler_type(address) if address else None


def install_vehicle_graphics_patches(args, viz_state):
    """Patch highway-env's VehicleGraphics for morty's rendering.

    - get_color: make crash red take priority over morty's custom colors.
    - display: overlay per-vehicle trajectories, pure-pursuit targets, planned
      MC positions and vehicle-index labels.

    All mutable drawing state lives on `viz_state`; `args` toggles overlays.
    """
    from highway_env.vehicle.graphics import VehicleGraphics

    # COP: Patch VehicleGraphics.get_color so that crashed always takes priority over custom color.
    # Without this, highway-env checks vehicle.color BEFORE vehicle.crashed, so any custom
    # color (blue for blind, green for CEX) would suppress the native red crash rendering —
    # including during the intermediate simulation sub-steps within env.step().
    _original_get_color = VehicleGraphics.get_color

    @classmethod
    def _patched_get_color(cls, vehicle, transparent=False):
        if vehicle.crashed:
            color = cls.RED
            if transparent:
                color = (color[0], color[1], color[2], 30)
            return color
        return _original_get_color.__func__(cls, vehicle, transparent)
    VehicleGraphics.get_color = _patched_get_color

    # COP: Patch VehicleGraphics.display to draw trajectories and car IDs.
    # Important: Draw trajectories from inside VehicleGraphics.display so lines are rendered
    # before the frame blit/flip done by EnvViewer.display.
    _original_display = VehicleGraphics.display.__func__
    car_image = None
    colored_car_images = {}
    scaled_car_images = {}
    shadow_car_images = {}

    @classmethod
    def _patched_display(cls, vehicle, surface, transparent=False, offscreen=False, label=False, draw_roof=False):
        nonlocal car_image
        try:
            import pygame

            # Persist trajectory in world coordinates and draw it in the current camera view.
            vehicle_id = id(vehicle)
            trajectory = []
            if not args.hide_trajectories:
                trajectory = viz_state.trajectories.setdefault(vehicle_id, [])
            current_position = [float(vehicle.position[0]), float(vehicle.position[1])]
            stationary = abs(getattr(vehicle, 'speed', 0.0)) < 0.1

            if not args.hide_trajectories and not trajectory:
                trajectory.append([*current_position, viz_state.selected_cnt])
            elif not args.hide_trajectories and not stationary:
                last_position = trajectory[-1]
                dx = current_position[0] - last_position[0]
                dy = current_position[1] - last_position[1]
                moved = abs(dx) > 0.05 or abs(dy) > 0.05
                # Ignore one-time teleport/snap after initialization to avoid fake long tails.
                if moved:
                    jump2 = dx * dx + dy * dy
                    if len(trajectory) == 1 and jump2 > 100.0:  # >10 m in one render step is likely a teleport.
                        trajectory[0] = [*current_position, viz_state.selected_cnt]
                    else:
                        trajectory.append([*current_position, viz_state.selected_cnt])
                        if len(trajectory) > 2000:
                            viz_state.trajectories[vehicle_id] = trajectory[-2000:]

            if not args.hide_trajectories and len(trajectory) > 1:
                # Draw trajectory segments colored by priority
                priority_color_map = {
                    None: (100, 150, 200),
                    0: (31, 119, 180),    # tab:blue
                    1: (255, 127, 14),    # tab:orange
                    2: (44, 160, 44),     # tab:green
                    3: (214, 39, 40),     # tab:red
                    4: (148, 103, 189),   # tab:purple
                    5: (140, 86, 75),     # tab:brown
                }
                font = pygame.font.Font(None, 14)
                for i in range(len(trajectory) - 1):
                    p1_pix = surface.pos2pix(trajectory[i][0], trajectory[i][1])
                    p2_pix = surface.pos2pix(trajectory[i + 1][0], trajectory[i + 1][1])
                    priority = trajectory[i][2] if len(trajectory[i]) > 2 else None
                    color = priority_color_map.get(priority, (100, 150, 200))
                    pygame.draw.line(surface, color, p1_pix, p2_pix, width=2)

                    # Label each priority block once, near its first segment.
                    prev_priority = trajectory[i - 1][2] if i > 0 and len(trajectory[i - 1]) > 2 else None
                    if i == 0 or priority != prev_priority:
                        label = "X" if priority is None else str(priority)
                        midx = (p1_pix[0] + p2_pix[0]) // 2
                        midy = (p1_pix[1] + p2_pix[1]) // 2
                        text = font.render(label, True, (20, 20, 20), (255, 255, 255))
                        if args.show_prio_numbers:
                            surface.blit(text, (midx + 2, midy - 10))

            if not args.hide_pure_pursuit and vehicle_id in viz_state.pp_targets:
                target = viz_state.pp_targets[vehicle_id]
                # Offset line start to front axle instead of vehicle center
                front_offset = vehicle.LENGTH / 2.0
                p_vehicle_x = current_position[0] + front_offset * np.cos(vehicle.heading)
                p_vehicle_y = current_position[1] + front_offset * np.sin(vehicle.heading)
                p_vehicle = surface.pos2pix(p_vehicle_x, p_vehicle_y)
                p_target = surface.pos2pix(target[0], target[1])
                pygame.draw.line(surface, (255, 140, 0), p_vehicle, p_target, width=2)
                pygame.draw.circle(surface, (255, 180, 0), p_target, 5)

        except Exception as e:
            print(f"Warning: Error drawing trajectories: {e}")
            input("Press Enter to continue..." + str(e))

        if viz_state.zones_to_draw and vehicle is vehicle.road.vehicles[0]:
            # One layer per color: zones of different cars blend, while overlapping zones of one car stay uniform.
            overlay = pygame.Surface(surface.get_size(), pygame.SRCALPHA)
            for color in dict.fromkeys(color for _, color in viz_state.zones_to_draw):
                overlay.fill((0, 0, 0, 0))
                for outline, outline_color in viz_state.zones_to_draw:
                    if outline_color == color:
                        pygame.draw.polygon(overlay, (*color, 70), [surface.pos2pix(*point) for point in outline])
                surface.blit(overlay, (0, 0))

        if args.car_images and surface.is_visible(vehicle.position):
            if car_image is None:
                source = pygame.image.load(str(Path(__file__).resolve().parent.parent / 'parking' / 'ego_car.png'))
                source.set_colorkey((255, 255, 255))
                car_image = pygame.Surface(source.get_size(), pygame.SRCALPHA)
                car_image.blit(source, (0, 0))
            color = viz_state.car_colors.get(vehicle_id, PLANNED_POSITION_COLORS[0])
            if color not in colored_car_images:
                colored = car_image.copy()
                if color != (255, 0, 0):
                    pixels = pygame.surfarray.pixels3d(colored)
                    original = pixels.copy()
                    red = original[:, :, 0].astype(np.int32)
                    mask = (red > original[:, :, 1].astype(np.int16) + 15) & (red > original[:, :, 2].astype(np.int16) + 15)
                    highlights = np.maximum(red - 160, 0) // 2
                    for channel in range(3):
                        component = color[channel]
                        pixels[:, :, channel][mask] = ((red * component + highlights * (255 - component)) // 255)[mask]
                    del pixels
                colored_car_images[color] = colored
            vehicle_size = (max(1, surface.pix(vehicle.LENGTH)), max(1, surface.pix(vehicle.WIDTH)))
            size = (max(1, surface.pix(vehicle.LENGTH * 1.1)), max(1, surface.pix(vehicle.WIDTH * 1.1)))
            cache_key = (size, color)
            if cache_key not in scaled_car_images:
                if len(scaled_car_images) >= 64:
                    scaled_car_images.clear()
                    shadow_car_images.clear()
                scaled_car_images[cache_key] = pygame.transform.smoothscale(colored_car_images[color], size)
            if size not in shadow_car_images:
                shadow = pygame.Surface(size, pygame.SRCALPHA)
                alpha = pygame.surfarray.pixels_alpha(shadow)
                alpha[:] = pygame.surfarray.array_alpha(scaled_car_images[cache_key]).astype(np.uint16) * 70 // 255
                del alpha
                shadow_car_images[size] = shadow
            tire_length = max(1, surface.pix(1))
            tire_width = max(1, surface.pix(0.3))
            image = pygame.Surface((size[0] + 2 * tire_length, size[1] + 2 * tire_length), pygame.SRCALPHA)
            tire = pygame.Surface((tire_length, tire_width), pygame.SRCALPHA)
            tire.fill(cls.BLACK)
            tire = pygame.transform.rotate(tire, np.rad2deg(-vehicle.action.get('steering', 0)))
            wheel_x = round(image.get_width() / 2 + vehicle_size[0] * 0.3)
            for lateral in (-vehicle_size[1] / 2, vehicle_size[1] / 2):
                wheel_y = round(image.get_height() / 2 + lateral)
                image.blit(tire, tire.get_rect(center=(wheel_x, wheel_y)))
            image.blit(scaled_car_images[cache_key], (tire_length, tire_length))
            if transparent:
                image.set_alpha(30)
            heading = vehicle.heading if abs(vehicle.heading) > 2 * np.pi / 180 else 0
            position = surface.pos2pix(*vehicle.position)
            shadow = shadow_car_images[size]
            if transparent:
                shadow = shadow.copy()
                shadow.set_alpha(30)
            cls.blit_rotate(surface, shadow,
                            (position[0] - max(1, surface.pix(0.35)), position[1] - max(1, surface.pix(0.1))),
                            np.rad2deg(-heading))
            cls.blit_rotate(surface, image, position, np.rad2deg(-heading))
        elif not args.car_images:
            _original_display(cls, vehicle, surface, transparent=transparent, offscreen=offscreen, label=False, draw_roof=draw_roof)

        try:
            import pygame

            if viz_state.pos_to_draw and vehicle is vehicle.road.vehicles[0]:
                for coord, color, length, width, heading in dict.fromkeys(viz_state.pos_to_draw):
                    if not args.hide_planned_boxes:
                        box = pygame.Surface((max(1, surface.pix(length)), max(1, surface.pix(width))),
                                             pygame.SRCALPHA)
                        box.fill((*color, 20))
                        pygame.draw.rect(box, (*color, 255), box.get_rect(), width=1)
                        cls.blit_rotate(surface, box, surface.pos2pix(*coord), np.rad2deg(-heading))
                if not args.hide_planned_positions:
                    for coord, color in dict.fromkeys((pos[0], pos[1]) for pos in viz_state.pos_to_draw):
                        pygame.draw.circle(surface, color, surface.pos2pix(*coord), args.planned_position_marker_size)

        except Exception as e:
            raise RuntimeError(f"Error drawing global positions: {e}")

        if not surface.is_visible(vehicle.position):
            return
        try:
            import pygame
            idx = vehicle.road.vehicles.index(vehicle)
            font = pygame.font.Font(None, args.vehicle_label_size)
            text = font.render(str(idx), True, (0, 0, 0), (255, 255, 255))
            position = [*surface.pos2pix(vehicle.position[0], vehicle.position[1])]
            surface.blit(text, text.get_rect(midbottom=(position[0], position[1] - 3)))
        except (ValueError, AttributeError):
            pass
    VehicleGraphics.display = _patched_display


def install_world_surface_patches(bg_image_state, num_lanes, road_zoom=None, camera_settings=None):
    """Patch highway-env's WorldSurface/RoadGraphics for morty's camera + road.

    - WorldSurface.move_display_window_to: frame the camera on ALL vehicles
      (instead of a single ego), retaining padded bounds briefly and easing
      inward so disappearing vehicles do not make the camera jump.
    - RoadGraphics.display: after the native HE road (grey fill + lane markings),
      blit the generated "background" road on top of it, so the HE road sits
      UNDERNEATH the generated road while vehicles (drawn later) stay on top.

    `bg_image_state` is the mutable dict holding the loaded/converted PNG.
    """
    from highway_env.road.graphics import WorldSurface, RoadGraphics
    import highway_env as _he
    import pygame  # Required to draw/scale images

    # Publish the CURRENT render state on the highway_env module so the
    # install-once RoadGraphics.display patch below always reads the latest
    # bg_image_state, not a dict captured on the first call. The caller recreates
    # bg_image_state for every run/seed; with the seed scheduler the first seed(s)
    # may be discarded before ever loading a background, which previously pinned
    # the patch to an empty dict and suppressed the background for all later runs.
    _he._morty_bg_state = bg_image_state
    _he._morty_bg_num_lanes = num_lanes
    _he._morty_bg_zoom = road_zoom
    _he._morty_camera_settings = camera_settings or {}

    if not getattr(WorldSurface, "_morty_camera_patched", False):
        _orig_move_display_window_to = WorldSurface.move_display_window_to

        def _move_display_window_to_all(self, position):
            try:
                env_ref = getattr(_he, '_display_env', None)
                if env_ref is None:
                    return _orig_move_display_window_to(self, position)

                framing = getattr(self, "_morty_camera_framing", None)
                bg_state = getattr(_he, '_morty_bg_state', None)
                road_zoom = getattr(_he, '_morty_bg_zoom', None)
                fit = road_zoom is not None and road_zoom > 0 and bg_state is not None and bg_state["image"] is not None
                zoom = abs(road_zoom) if road_zoom is not None and (fit or road_zoom < 0) else 1.0
                vehicles = getattr(env_ref.unwrapped, 'road').vehicles
                if not vehicles:
                    if framing is None or framing.bounding_box is None:
                        return _orig_move_display_window_to(self, position)
                    set_world_surface_camera(self, framing.hold_current(), zoom)
                    return

                if fit != getattr(self, '_morty_camera_using_road_fit', False):
                    framing = None
                    self._morty_camera_using_road_fit = fit

                nlanes = getattr(_he, '_morty_bg_num_lanes', num_lanes)

                if fit:
                    image = bg_state["image"]
                    road_x, road_y, road_w, road_h = get_road_world_rect(env_ref)
                    # Cache the (expensive) non-black content scan per image object.
                    if bg_state.get("content_bbox_for") != id(image):
                        bg_state["content_bbox"] = get_background_content_pixel_bbox(image)
                        bg_state["content_bbox_for"] = id(image)
                    bbox_x, bbox_y, bbox_w, bbox_h = get_background_content_world_rect(
                        image,
                        world_ref_x_m=0.0,
                        world_ref_y_m=road_y + road_h / 2.0,
                        num_lanes=nlanes,
                        content_px_bbox=bg_state["content_bbox"],
                    )
                    bbox = {
                        "xmin": bbox_x,
                        "ymin": bbox_y,
                        "xmax": bbox_x + bbox_w,
                        "ymax": bbox_y + bbox_h,
                    }
                else:
                    bbox = get_scene_bounding_box(env_ref, range(1000))

                if framing is None:
                    framing = CameraFramingState(**getattr(_he, '_morty_camera_settings', {}))
                    self._morty_camera_framing = framing
                set_world_surface_camera(self, framing.update(bbox), zoom)
            except Exception:
                _orig_move_display_window_to(self, position)
                raise

        WorldSurface.move_display_window_to = _move_display_window_to_all
        WorldSurface._morty_camera_patched = True
    # Provide a hook so the patched function can find the current env.
    _he._display_env = None

    # Patch RoadGraphics.display so the generated "background" road is blitted
    # AFTER the highway-env road (grey fill + HE lane markings). This puts the
    # HE road UNDERNEATH the generated road; vehicles are drawn afterwards by
    # display_traffic, so they end up on top of both. Patch only once.
    if not getattr(RoadGraphics, "_morty_bg_patched", False):
        _orig_road_display = RoadGraphics.display

        def _road_display_with_bg(road, surface):
            _orig_road_display(road, surface)
            try:
                env_ref = getattr(_he, '_display_env', None)
                # Read the CURRENT state (updated on every install call) rather than
                # a dict captured once, so a background loaded in a later run is used.
                bg_state = getattr(_he, '_morty_bg_state', None)
                nlanes = getattr(_he, '_morty_bg_num_lanes', num_lanes)
                if (env_ref is None or bg_state is None
                        or bg_state["image"] is None):
                    return
                # convert_alpha requires an initialized display/surface.
                if (not bg_state["converted"] and pygame.display.get_init()
                        and pygame.display.get_surface() is not None):
                    bg_state["image"] = bg_state["image"].convert_alpha()
                    bg_state["image"].set_colorkey((0, 0, 0))
                    bg_state["converted"] = True
                # Derive background world extent/anchor from HE road geometry so the
                # painted road matches highway-env's road under camera scale/translation.
                road_x, road_y, road_w, road_h = get_road_world_rect(env_ref)
                blit_background_rigid(
                    surface,
                    bg_state["image"],
                    world_ref_x_m=0.0,
                    world_ref_y_m=road_y + road_h / 2.0,
                    num_lanes = nlanes
                )
            except Exception as e:
                raise e

        RoadGraphics.display = staticmethod(_road_display_with_bg)
        RoadGraphics._morty_bg_patched = True
