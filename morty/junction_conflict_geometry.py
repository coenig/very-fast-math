"""Conflict geometry of the task-11 junction on the real connector curves (no model checker involved).

The junction model reasons about vehicles on seclets (the four straight sections s0..s3 and the connectors c01, c03,
c23, c21) by normalized lane and position along the seclet. Straight-through traffic needs only same-seclet,
same-route and perpendicular-crossing rules. Turns (c03 and c21) add diverging and merging pairs and curved lanes
whose boxes overlap although the lane centres are a lane apart. This module samples every pair of seclets, lanes and
positions, places the vehicle boxes on the curves exactly as the simulation does (morty_helper.future_point_world_coords)
and reports:

  lengths     connector length per lane as the simulation draws it, and as the template computes it
              (Script::arclengthCubicBezierFromEndPoints, which also rounds to whole metres),
  conflicts   seclet pairs and lane pairs whose boxes overlap, and for how many position pairs,
  rules       which share of the overlapping position pairs the model's collision rules flag, optionally with
              bounding-box zones for chosen seclet pairs,
  zones       how tightly K axis-aligned boxes in (position, position) space cover each conflict region,
  spacing     how far apart two cars on the same lane of the same seclet can be while their boxes still overlap,
              against the model's spacing rule (one vehicle length),
  mapping     how far the former native observation mapping (connector position = arclength of the centre line; it now
              measures along the car's own lane) was off on the outer lanes of a turn, and the error of scaling the
              centre-line parameter by the car's own lane length,
  sizes       whether the zones of the largest vehicle box also cover every smaller configuration,
  witness     overlapping vehicle boxes in model-checking witnesses (every state, optionally also inside the steps).

Positions are model units (DISTANCESCALING / 1000 units per metre) and, by default, every integer position is
sampled, because the model's positions are integers. A zone is a pair of open position intervals, one per seclet; two
cars on the zone's lanes and inside both intervals collide. Results for the 9x9 vehicle configuration are in
JUNCTION_TURNING_EVALUATION.md.

Usage (repository root; --config defaults to the expanded configuration of the committed benchmark fixture):
  python -m morty.junction_conflict_geometry lengths
  python -m morty.junction_conflict_geometry conflicts
  python -m morty.junction_conflict_geometry rules --rules same,route_straight --zones c01:c03,s0:c03
  python -m morty.junction_conflict_geometry zones --max-k 3
  python -m morty.junction_conflict_geometry spacing
  python -m morty.junction_conflict_geometry mapping
  python -m morty.junction_conflict_geometry witness <trace_NAME.txt next to main_NAME.smv, or next to main.smv> --fractions 0.25,0.5,0.75
"""

import argparse
import json
import math
import sys
from itertools import combinations, combinations_with_replacement, product
from pathlib import Path

import numpy as np

from .morty_helper import _connector_curve, fixed_section_frames, fixed_section_lengths, frame_to_world

REPO = Path(__file__).resolve().parent.parent
NOISE = 1e-6  # metres: boxes that merely touch can show a float-noise penetration of about 1e-12 m
FIXTURE = REPO / 'morty' / 'benchmarks' / 'task_11_junction'
DEFAULT_CONFIG = FIXTURE / 'expanded_config.json'
DEFAULT_CONFIG_NAME = '_config_vehlen=9_vehwidth=9'
CONNECTORS = {'c01': (0, 1), 'c03': (0, 3), 'c23': (2, 3), 'c21': (2, 1)}
SECLETS = ['s0', 's1', 's2', 's3'] + list(CONNECTORS)
# Route name -> (source section, connector, exit section). 01 and 23 are the straight routes.
ROUTES = {'01': ('s0', 'c01', 's1'), '23': ('s2', 'c23', 's3'), '03': ('s0', 'c03', 's3'), '21': ('s2', 'c21', 's1')}
STRAIGHT_ROUTES = ('01', '23')
RULES = ('same', 'route_straight', 'route_turn')


class Junction:
    """Fixed sections and connectors of a configuration, with the vehicle box of that configuration."""

    def __init__(self, config, window_m=30.0):
        self.units = float(config['DISTANCESCALING']) / 1000.0
        self.vehicle_length = float(config['VEHICLE_LENGTH'])
        self.vehicle_width = float(config['VEHICLE_WIDTH']) / 100.0
        lane_width = float(config['LANE_WIDTH']) / 100.0
        self.actual_lanes = int(config['NUMLANES'])
        self.technical_lanes = self.actual_lanes + int(config.get('LATERAL_LC_GRANULARITY', 0))
        self.frames = fixed_section_frames(config)
        self.section_lengths = fixed_section_lengths(config)
        self.lat_center = lane_width * (self.actual_lanes - 1) / 2.0
        self.lat_max = lane_width * (self.actual_lanes * (1.0 - 1.0 / (2.0 * self.technical_lanes)) - 0.5)
        self.lane_step = 2.0 * self.actual_lanes / self.technical_lanes
        self.lane_width = lane_width
        self.window = window_m * self.units
        self._poses = {}

    @property
    def veh_length_units(self):
        return int(round(self.vehicle_length * self.units))

    def lateral(self, normalized_lane):
        """Lateral coordinate of a normalized lane in the frame of a straight section (same as the simulation)."""
        return self.lat_max - normalized_lane * self.lane_step

    def normalized_lanes(self, seclet):
        """Lanes a car can occupy: every half lane on a section, only lane centres on a connector."""
        top = 2 * (self.technical_lanes - 1)
        return list(range(top + 1)) if seclet.startswith('s') else list(range(0, top + 1, 2))

    def connector_curve(self, connector, lane):
        """(points, arc lengths in metres) of the centre line of technical lane `lane` of a connector."""
        origin, target = CONNECTORS[connector]
        lat = self.lateral(2 * lane)
        world = lambda section, long_pos: frame_to_world(self.frames[section], long_pos, lat, self.lat_center)
        return _connector_curve(world(origin, self.section_lengths[origin]), world(origin, 0.0),
                                world(target, 0.0), world(target, self.section_lengths[target]))

    def connector_units(self, connector, lane):
        """Exact length of a connector lane in model units (the simulation draws this curve)."""
        return float(self.connector_curve(connector, lane)[1][-1]) * self.units

    def model_length_units(self, connector, lane):
        """Length of a connector lane as the model's constant `arclength_from_sec_a_to_sec_b_on_lane_<lane>` has it:
        the native function rounds to whole metres before scaling, so the model's connector can be up to half a metre
        longer or shorter than the drawn curve."""
        return math.floor(self.connector_units(connector, lane) / self.units + 0.5) * self.units

    def positions(self, seclet, normalized_lane, step):
        """Model positions sampled on a seclet: the whole connector (up to the model's constant), or the window
        next to the junction on a section."""
        if seclet.startswith('c'):
            return np.arange(0.0, self.model_length_units(seclet, normalized_lane // 2) + 1e-9, step)
        section = int(seclet[1])
        end = self.section_lengths[section] * self.units
        approach = any(origin == section for origin, _ in CONNECTORS.values())
        return np.arange(end - self.window, end + 1e-9, step) if approach else np.arange(0.0, self.window + 1e-9, step)

    def poses(self, seclet, normalized_lane, step):
        """(positions in units, box centres (N, 2), unit headings (N, 2)) along a seclet."""
        key = (seclet, normalized_lane, step)
        if key not in self._poses:
            positions = self.positions(seclet, normalized_lane, step)
            self._poses[key] = (positions,) + self.pose_along(seclet, normalized_lane, positions)
        return self._poses[key]

    def pose_along(self, seclet, normalized_lane, positions):
        """(centres (N, 2), unit headings (N, 2)) of a vehicle at the given positions (units) of a seclet.

        Positions on a connector are clamped to its length, as the simulation does."""
        positions = np.asarray(positions, dtype=float)
        if seclet.startswith('s'):
            section = int(seclet[1])
            angle = self.frames[section][0]
            lat = self.lateral(normalized_lane)
            centres = np.array([frame_to_world(self.frames[section], p / self.units, lat, self.lat_center)
                                for p in positions])
            return centres, np.tile([np.cos(angle), np.sin(angle)], (len(positions), 1))
        points, lengths = self.connector_curve(seclet, normalized_lane // 2)
        along = np.clip(positions / self.units, 0.0, lengths[-1])
        sample = lambda s, axis: np.interp(s, lengths, points[:, axis])
        centres = np.stack([sample(along, 0), sample(along, 1)], axis=1)
        ahead, behind = np.minimum(along + 0.05, lengths[-1]), np.maximum(along - 0.05, 0.0)
        tangent = np.stack([sample(ahead, 0) - sample(behind, 0), sample(ahead, 1) - sample(behind, 1)], axis=1)
        return centres, tangent / np.hypot(tangent[:, 0], tangent[:, 1])[:, None]

    def corners(self, centres, headings):
        """Box corners (N, 4, 2); the box is vehicle_length long along the heading and vehicle_width wide."""
        normals = np.stack([-headings[:, 1], headings[:, 0]], axis=1)
        half_length, half_width = self.vehicle_length / 2.0, self.vehicle_width / 2.0
        return np.stack([centres + sl * half_length * headings + sw * half_width * normals
                         for sl, sw in ((1, 1), (1, -1), (-1, -1), (-1, 1))], axis=1)

    def overlap_depth(self, first, lane_first, second, lane_second, step=2.0):
        """Penetration depth in metres (> 0: overlap) of the boxes at every pair of sampled positions.

        Returns (depth matrix (N, M), positions of the first seclet, positions of the second seclet)."""
        pos_a, centres_a, heads_a = self.poses(first, lane_first, step)
        pos_b, centres_b, heads_b = self.poses(second, lane_second, step)
        depth = box_depth(self.corners(centres_a, heads_a), heads_a, self.corners(centres_b, heads_b), heads_b)
        return depth, pos_a, pos_b

    def overlap_mask(self, first, lane_first, second, lane_second, step=1.0, tolerance=NOISE):
        """Boolean (N, M) of box overlaps deeper than `tolerance` metres (touching boxes do not count)."""
        depth, pos_a, pos_b = self.overlap_depth(first, lane_first, second, lane_second, step)
        return depth > tolerance, pos_a, pos_b

    def laterally_overlapping(self, lane_first, lane_second):
        """The model's lane-index overlap test (EnvModel_Behavior_Nonego.tpl): lane distance <= vehicle width."""
        return abs(self.lateral(lane_first) - self.lateral(lane_second)) <= self.vehicle_width


def box_depth(corners_a, headings_a, corners_b, headings_b):
    """Penetration depth in metres (> 0: overlap) of box i of the first set and box j of the second, shape (N, M).

    Separating-axis test over the two edge directions of each box; corners are (N, 4, 2), headings (N, 2)."""
    depth = np.full((len(corners_a), len(corners_b)), np.inf)
    for owner_is_a, headings in ((True, headings_a), (False, headings_b)):
        for axes in (headings, np.stack([-headings[:, 1], headings[:, 0]], axis=1)):
            proj_a, proj_b = np.einsum('nci,ki->nkc', corners_a, axes), np.einsum('mci,ki->mkc', corners_b, axes)
            if owner_is_a:  # axis k is the axis of box k of the first set
                k = np.arange(len(corners_a))
                high = np.minimum(proj_a.max(2)[k, k][:, None], proj_b.max(2)[:, k].T)
                low = np.maximum(proj_a.min(2)[k, k][:, None], proj_b.min(2)[:, k].T)
            else:
                k = np.arange(len(corners_b))
                high = np.minimum(proj_a.max(2)[:, k], proj_b.max(2)[k, k][None, :])
                low = np.maximum(proj_a.min(2)[:, k], proj_b.min(2)[k, k][None, :])
            depth = np.minimum(depth, high - low)
    return depth


def template_connector_units(junction, connector, lane):
    """Connector length per lane as the template computes it, in units: a re-implementation of
    Script::arclengthCubicBezierFromEndPoints (including its rounding to whole metres).

    The native function measures the lane it is given mirrored (offset of lane `num_lanes - 1 - k` along the ortho of
    the heading, like the road graph painter, whose y axis points up). The template passes the mirrored index, so the
    constant of lane k is the length of the simulation's lane k. Before that was fixed, the template passed k itself,
    and on a curved connector the constant of lane k was the length of lane num_lanes - 1 - k."""
    origin, target = CONNECTORS[connector]
    centre = junction.lat_center
    world = lambda section, long_pos: np.array(frame_to_world(junction.frames[section], long_pos, centre, centre))
    out_start, out_end = world(origin, 0.0), world(origin, junction.section_lengths[origin])
    in_start, in_end = world(target, 0.0), world(target, junction.section_lengths[target])
    source_direction, target_direction = out_end - out_start, in_end - in_start
    offset = (lane - (junction.technical_lanes - 1.0) / 2.0) * junction.lane_width
    ortho = lambda v: np.array([v[1], -v[0]]) / np.hypot(*v)
    start, end = out_end + ortho(source_direction) * offset, in_start + ortho(target_direction) * offset
    handle = np.hypot(*(end - start)) / 3.0
    controls = [start, start + source_direction / np.hypot(*source_direction) * handle,
                end - target_direction / np.hypot(*target_direction) * handle, end]
    t = np.linspace(0.0, 1.0, 1001)[:, None]
    p0, p1, p2, p3 = controls
    points = (1 - t) ** 3 * p0 + 3 * (1 - t) ** 2 * t * p1 + 3 * (1 - t) * t ** 2 * p2 + t ** 3 * p3
    metres = float(np.sum(np.hypot(*np.diff(points, axis=0).T)))
    return math.floor(metres + 0.5) * junction.units


def summarise(mask, positions_first, positions_second, parts, margin_units):
    """K open boxes ((lo, hi), (lo, hi)) in units covering every True cell, split along the first position."""
    rows, cols = np.nonzero(mask)
    if len(rows) == 0:
        return []
    first = positions_first[rows]
    edges = np.linspace(first.min(), first.max(), parts + 1)
    boxes = []
    for k in range(parts):
        pick = (first >= edges[k] - 1e-9) & (first <= edges[k + 1] + 1e-9)
        if not pick.any():
            continue
        a, b = positions_first[rows[pick]], positions_second[cols[pick]]
        boxes.append(((int(np.floor(a.min() - margin_units)), int(np.ceil(a.max() + margin_units))),
                      (int(np.floor(b.min() - margin_units)), int(np.ceil(b.max() + margin_units)))))
    return boxes


def box_mask(boxes, positions_first, positions_second):
    covered = np.zeros((len(positions_first), len(positions_second)), dtype=bool)
    for (a_low, a_high), (b_low, b_high) in boxes:
        covered |= np.outer((positions_first > a_low) & (positions_first < a_high),
                            (positions_second > b_low) & (positions_second < b_high))
    return covered


def station(junction, route, seclet, positions, route_units):
    """Continuous position along a route (0 at the connector start), as the template's station defines it."""
    source, connector, _ = ROUTES[route]
    if seclet == source:
        return positions - junction.section_lengths[int(source[1])] * junction.units
    return positions if seclet == connector else positions + route_units


def rule_flags(junction, rules, first, lane_first, second, lane_second, pos_a, pos_b, route_units):
    """Position pairs the model's collision rules flag for two cars on the given seclets and lanes."""
    flagged = np.zeros((len(pos_a), len(pos_b)), dtype=bool)
    if not junction.laterally_overlapping(lane_first, lane_second):
        return flagged
    limit = junction.veh_length_units
    if first == second and 'same' in rules:
        flagged |= np.abs(pos_a[:, None] - pos_b[None, :]) <= limit
    for route, members in ROUTES.items():
        turn_rule = route not in STRAIGHT_ROUTES
        if first != second and first in members and second in members \
                and ('route_turn' if turn_rule else 'route_straight') in rules:
            difference = (station(junction, route, first, pos_a, route_units[route])[:, None]
                          - station(junction, route, second, pos_b, route_units[route])[None, :])
            flagged |= np.abs(difference) <= limit
    return flagged


def seclet_pairs(only=None):
    """All unordered seclet pairs (including a seclet with itself), or just those named in `only` ("c01:c03" style)."""
    wanted = {tuple(sorted(pair.split(':'))) if isinstance(pair, str) else tuple(sorted(pair)) for pair in only or ()}
    return [pair for pair in combinations_with_replacement(SECLETS, 2) if not wanted or tuple(sorted(pair)) in wanted]


def size_coverage(reference, other, parts, margin_units, step, tolerance, only=None):
    """How well zones built for the `reference` vehicle serve the (smaller or equal) vehicle of `other`.

    Returns (uncovered, needed, zone cells): overlapping position pairs of `other` that no reference zone covers (must
    be 0), overlapping pairs of `other`, and position pairs inside the reference zones. Only pairs that involve a
    connector are used, because the straight rules of the model already use the configured vehicle size."""
    uncovered = needed = zone_cells = 0
    for first, second in seclet_pairs(only):
        if first.startswith('s') and second.startswith('s'):
            continue
        for lane_first, lane_second in product(reference.normalized_lanes(first), reference.normalized_lanes(second)):
            if first == second and lane_first >= lane_second:
                continue
            mask_ref, pos_a, pos_b = reference.overlap_mask(first, lane_first, second, lane_second, step, tolerance)
            mask_other, _, _ = other.overlap_mask(first, lane_first, second, lane_second, step, tolerance)
            zones = box_mask(summarise(mask_ref, pos_a, pos_b, parts, margin_units), pos_a, pos_b)
            uncovered += int((mask_other & ~zones).sum())
            needed += int(mask_other.sum())
            zone_cells += int(zones.sum())
    return uncovered, needed, zone_cells


def conflict_map(junction, step, tolerance, only=None):
    """{(first, second): [(lane_first, lane_second, overlapping cells)]} for every seclet pair with an overlap."""
    result = {}
    for first, second in seclet_pairs(only):
        entries = []
        for lane_first, lane_second in product(junction.normalized_lanes(first), junction.normalized_lanes(second)):
            if first == second and lane_first > lane_second:
                continue
            mask, _, _ = junction.overlap_mask(first, lane_first, second, lane_second, step, tolerance)
            if mask.any():
                entries.append((lane_first, lane_second, int(mask.sum())))
        if entries:
            result[(first, second)] = entries
    return result


def rule_coverage(junction, rules, zone_pairs, parts, margin_units, step, tolerance, only=None):
    """Per seclet pair: (first, second, overlapping cells, cells flagged by a rule, flagged cells without an overlap).

    The perpendicular crossing of the straight connectors (c01 x c23) is left to the model's exact crossing rule."""
    route_units = {route: min(junction.connector_units(members[1], k) for k in range(junction.technical_lanes))
                   for route, members in ROUTES.items()}
    rows = []
    for first, second in seclet_pairs(only):
        if {first, second} == {'c01', 'c23'}:
            continue
        geometric = covered = flagged_total = extra = 0
        for lane_first, lane_second in product(junction.normalized_lanes(first), junction.normalized_lanes(second)):
            mask, pos_a, pos_b = junction.overlap_mask(first, lane_first, second, lane_second, step, tolerance)
            flagged = rule_flags(junction, rules, first, lane_first, second, lane_second, pos_a, pos_b, route_units)
            if tuple(sorted((first, second))) in zone_pairs:
                flagged |= box_mask(summarise(mask, pos_a, pos_b, parts, margin_units), pos_a, pos_b)
            geometric += int(mask.sum())
            covered += int((mask & flagged).sum())
            flagged_total += int(flagged.sum())
            extra += int((flagged & ~mask).sum())
        if geometric:
            rows.append((first, second, geometric, covered, extra))
    return rows


def zone_quality(junction, max_k, margin_units, step, tolerance, only=None):
    """(per pair details, totals) of how tightly 1..max_k boxes cover each conflict region (covered / true cells)."""
    totals = {k: [0, 0, 0] for k in range(1, max_k + 1)}  # boxes, covered cells, true cells
    details = {}
    for first, second in seclet_pairs(only):
        if first.startswith('s') and second.startswith('s'):
            continue
        for lane_first, lane_second in product(junction.normalized_lanes(first), junction.normalized_lanes(second)):
            if first == second and lane_first >= lane_second:
                continue
            mask, pos_a, pos_b = junction.overlap_mask(first, lane_first, second, lane_second, step, tolerance)
            true_cells = int(mask.sum())
            if not true_cells:
                continue
            factors = []
            for k in range(1, max_k + 1):
                boxes = summarise(mask, pos_a, pos_b, k, margin_units)
                covered = box_mask(boxes, pos_a, pos_b)
                assert not (mask & ~covered).any(), 'the boxes must cover the overlap'
                totals[k][0] += len(boxes)
                totals[k][1] += int(covered.sum())
                totals[k][2] += true_cells
                factors.append(covered.sum() / true_cells)
            details[(first, second, lane_first, lane_second)] = (true_cells, factors)
    return details, totals


def load_junction(config_path, config_name):
    return Junction(json.loads(Path(config_path).read_text())[config_name])


def trace_main(trace):
    """The main.smv a nuXmv output ran on: main_<name>.smv next to trace_<name>.txt if present, else main.smv."""
    named = trace.with_name(trace.name.replace('trace_', 'main_', 1)).with_suffix('.smv')
    return named if named.exists() else trace.parent / 'main.smv'


def spacing_gaps(junction, step=1.0, tolerance=NOISE):
    """{(seclet, normalized lane): largest spacing in units at which two cars on that lane still overlap}.

    The model's same-seclet rule keeps two cars on the same seclet more than one vehicle length apart, which is exact
    on a straight seclet. On a curved connector the end edges of the boxes fan out, so their corners still overlap
    slightly beyond one vehicle length; the entries whose spacing exceeds `junction.veh_length_units` are those gaps."""
    result = {}
    for seclet in SECLETS:
        for lane in junction.normalized_lanes(seclet):
            depth, pos_a, pos_b = junction.overlap_depth(seclet, lane, seclet, lane, step)
            mask = depth > tolerance
            if mask.any():
                result[(seclet, lane)] = int(np.abs(pos_a[:, None] - pos_b[None, :])[mask].max())
    return result


def mapping_errors(junction, step=1.0):
    """{(turn connector, lane): (largest centre-line error, largest scaled error, mean scaled error)} in model units.

    The native observation mapping (interactive_testing.cpp) projected a car on the centre line of a connector and
    reported best_rel * the length of that centre line as its position (it now projects the car onto its own lane),
    whereas the model counts positions along the car's own lane (the simulation draws, and the extractor places, cars
    on that curve). `centre-line` is the error of the former; `scaled` is the error of best_rel * the length of the
    car's own lane. Both are measured by placing a car on the lane's curve every `step` units and mapping its pose back
    to the centre line (an odd number of technical lanes is assumed, so that the middle lane is the centre line)."""
    result = {}
    for connector in ('c03', 'c21'):
        points, lengths = junction.connector_curve(connector, junction.technical_lanes // 2)
        centre_total = lengths[-1] * junction.units
        for lane in range(junction.technical_lanes):
            lane_length = junction.connector_units(connector, lane)
            centre_line, scaled = [], []
            for position in np.arange(0.0, lane_length, step):
                centres, _ = junction.pose_along(connector, 2 * lane, [position])
                nearest = int(np.argmin(np.hypot(points[:, 0] - centres[0, 0], points[:, 1] - centres[0, 1])))
                mapped = lengths[nearest] * junction.units
                centre_line.append(abs(mapped - position))
                scaled.append(abs(mapped / centre_total * lane_length - position))
            result[connector, lane] = (max(centre_line), max(scaled), float(np.mean(scaled)))
    return result


def car_seclet(state, prefix):
    section = state[prefix + 'on_straight_section']
    if section >= 0:
        return f's{section}'
    return f"c{state[prefix + 'traversion_from']}{state[prefix + 'traversion_to']}"


def state_poses(junction, state, cars):
    """[(seclet, box corners, headings)] of every car in a trace state, or None if a car's position is missing."""
    poses = []
    try:
        for car in range(cars):
            prefix = f'env.veh___6{car}9___.'
            seclet = car_seclet(state, prefix)
            centres, headings = junction.pose_along(seclet, state[prefix + 'lane_coordinate'], [state[prefix + 'abs_pos']])
            poses.append((seclet, junction.corners(centres, headings), headings))
    except KeyError:
        return None
    return poses


def overlapping_pairs(poses, tolerance):
    """{(car, car): depth in metres} of the vehicle boxes that overlap deeper than `tolerance`."""
    result = {}
    for first, second in combinations(range(len(poses)), 2):
        depth = float(box_depth(poses[first][1], poses[first][2], poses[second][1], poses[second][2])[0, 0])
        if depth > tolerance:
            result[(first, second)] = depth
    return result


def witness_overlaps(junction, states, cars, tolerance):
    """Overlapping vehicle boxes in a model-checking witness: [(step, car, car, seclet, seclet, depth in metres)].

    Every state after the first is checked with the real connector geometry. State 0 is the observation, which the
    model exempts from its collision invariants. States that lack a car's position are skipped."""
    overlaps = []
    for step, state in enumerate(states[1:], start=1):
        poses = state_poses(junction, state, cars)
        if poses is None:
            continue
        for (first, second), depth in overlapping_pairs(poses, tolerance).items():
            overlaps.append((step, first, second, poses[first][0], poses[second][0], depth))
    return overlaps


def route_station(junction, state, car, route, connector_lane):
    """Position of a car along its route in units, 0 at the start of the connector (negative on the source section)."""
    prefix = f'env.veh___6{car}9___.'
    source, exit_section = route
    section, position = state[prefix + 'on_straight_section'], state[prefix + 'abs_pos']
    if section == source:
        return position - junction.section_lengths[source] * junction.units
    if section < 0:
        return position
    return position + junction.model_length_units(f'c{source}{exit_section}', connector_lane // 2)


def pose_on_route(junction, route, station, lane_start, lane_end, fraction, connector_lane):
    """(seclet, corners, headings) of a car at a route station, `fraction` of the way through a step.

    Sections interpolate the lateral lane between the two ends of the step (cars change lanes during a step); a
    connector is driven on one lane."""
    source, exit_section = route
    connector = f'c{source}{exit_section}'
    lane_section = lane_start + fraction * (lane_end - lane_start)
    length = junction.model_length_units(connector, connector_lane // 2)
    if station < 0:
        seclet, position, lane = f's{source}', station + junction.section_lengths[source] * junction.units, lane_section
    elif station <= length:
        seclet, position, lane = connector, station, connector_lane
    else:
        seclet, position, lane = f's{exit_section}', station - length, lane_section
    centres, headings = junction.pose_along(seclet, lane, [position])
    return seclet, junction.corners(centres, headings), headings


def substep_overlaps(junction, states, cars, fractions, tolerance):
    """Overlaps that exist inside a step but at neither end of it: [(step, fraction, car, car, seclet, seclet, depth)].

    The model checks collisions only at the step boundaries. Here every car moves linearly along its route between
    two states (even cars 0 to 1 or 0 to 3, odd cars 2 to 3 or 2 to 1, the exit of the last state) and the boxes are
    tested at the given fractions of the step. Cars skip no connector within a step (positions advance by a few ten
    units, connectors are 68 or more units long)."""
    routes = []
    for car in range(cars):
        prefix = f'env.veh___6{car}9___.'
        last = states[-1]
        exit_section = last[prefix + 'on_straight_section']
        routes.append((0 if car % 2 == 0 else 2, exit_section if exit_section >= 0 else last[prefix + 'traversion_to']))
    found = []
    for step in range(len(states) - 1):
        state_a, state_b = states[step], states[step + 1]
        at_ends = {}
        for state in (state_a, state_b):
            poses = state_poses(junction, state, cars)
            if poses is not None:
                at_ends.update(overlapping_pairs(poses, tolerance))
        stations, lanes = [], []
        for car in range(cars):
            prefix = f'env.veh___6{car}9___.'
            lane_a, lane_b = state_a[prefix + 'lane_coordinate'], state_b[prefix + 'lane_coordinate']
            on_connector_a = state_a[prefix + 'on_straight_section'] < 0
            connector_lane = (lane_a if on_connector_a else lane_b) // 2 * 2
            stations.append((route_station(junction, state_a, car, routes[car], connector_lane),
                             route_station(junction, state_b, car, routes[car], connector_lane)))
            lanes.append((lane_a, lane_b, connector_lane))
        for fraction in fractions:
            poses = [pose_on_route(junction, routes[car], stations[car][0] + fraction * (stations[car][1] - stations[car][0]),
                                   lanes[car][0], lanes[car][1], fraction, lanes[car][2]) for car in range(cars)]
            for (first, second), depth in overlapping_pairs(poses, tolerance).items():
                if (first, second) not in at_ends:
                    found.append((step, fraction, first, second, poses[first][0], poses[second][0], depth))
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=['lengths', 'conflicts', 'rules', 'zones', 'spacing', 'mapping', 'sizes', 'witness'])
    parser.add_argument('traces', nargs='*', type=Path,
                        help='witness: nuXmv outputs trace_<name>.txt, each next to its main_<name>.smv (or main.smv)')
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--config-name', default=DEFAULT_CONFIG_NAME)
    parser.add_argument('--step', type=float, default=1.0, help='position sampling step in units (1: every model position)')
    parser.add_argument('--tolerance', type=float, default=NOISE, help='metres of penetration that count as overlap')
    parser.add_argument('--margin', type=int, default=1,
                        help='units added on each side of a zone box (1: exactly the sampled positions at step 1)')
    parser.add_argument('--rules', default='same,route_straight', help='comma list of ' + ', '.join(RULES))
    parser.add_argument('--zones', default='', help='seclet pairs that get zone boxes, e.g. c01:c03,s0:c03')
    parser.add_argument('--k', type=int, default=1, help='boxes per lane pair for --zones')
    parser.add_argument('--max-k', type=int, default=4, help='largest K of the zones command')
    parser.add_argument('--only', default='', help='restrict conflicts, rules and zones to these seclet pairs, e.g. c01:c03')
    parser.add_argument('--cars', type=int, default=8, help='number of non-ego cars of the witness command')
    parser.add_argument('--witness-tolerance', type=float, default=0.001,
                        help='witness: metres of penetration that count as a collision')
    parser.add_argument('--fractions', default='',
                        help='witness: also test these fractions of every step (for example 0.25,0.5,0.75)')
    args = parser.parse_args()
    junction = load_junction(args.config, args.config_name)
    only = [pair for pair in args.only.split(',') if pair]
    print(f'{args.config_name}: box {junction.vehicle_length:g} x {junction.vehicle_width:g} m, '
          f'{junction.units:g} units per metre, step {args.step:g} units, tolerance {args.tolerance:g} m')

    if args.command == 'witness':
        from .evaluate_location_state import read_trace

        fractions = [float(value) for value in args.fractions.split(',') if value]
        total = substeps = 0
        for trace in args.traces:
            states = read_trace(trace.read_text(), trace_main(trace).read_text())
            overlaps = witness_overlaps(junction, states, args.cars, args.witness_tolerance)
            total += len(overlaps)
            examples = '; '.join(f'step {step} cars {a},{b} on {sa}/{sb} ({depth:.2f} m)'
                                 for step, a, b, sa, sb, depth in overlaps[:4])
            line = f'{trace}: {len(states) - 1} steps, {len(overlaps)} overlapping box pairs' + (f', e.g. {examples}' if overlaps else '')
            if fractions:
                inside = substep_overlaps(junction, states, args.cars, fractions, args.witness_tolerance)
                substeps += len(inside)
                line += f'; {len(inside)} more inside the steps'
            print(line)
        print(f'TOTAL overlapping box pairs: {total}' + (f', inside the steps only: {substeps}' if fractions else ''))
        sys.exit(1 if total else 0)
    elif args.command == 'spacing':
        gaps = spacing_gaps(junction, args.step, args.tolerance)
        limit = junction.veh_length_units
        print(f'model rule: cars on the same seclet and lane are kept more than {limit} units apart')
        for (seclet, lane), spacing in gaps.items():
            if spacing > limit or seclet.startswith('c'):
                print(f'{"GAP" if spacing > limit else "OK "} {seclet} lane {lane}: boxes overlap up to a spacing of {spacing} units')
        print('GAP: the rule misses these overlaps' if any(value > limit for value in gaps.values())
              else 'OK: the rule is exact for every lane')
    elif args.command == 'mapping':
        for (connector, lane), (centre_line, scaled, mean) in mapping_errors(junction, args.step).items():
            print(f'{connector} lane {lane} (length {junction.connector_units(connector, lane):5.1f} units): '
                  f'centre-line arclength is off by up to {centre_line:4.1f} units ({centre_line / junction.units:3.1f} m); '
                  f'best_rel x lane length by up to {scaled:3.1f} units ({scaled / junction.units:4.2f} m), mean {mean:3.1f}')
    elif args.command == 'sizes':
        configs = {name: value for name, value in json.loads(args.config.read_text()).items() if name.startswith('_config')}
        junctions = {name: Junction(value) for name, value in configs.items()}
        largest = max(junctions, key=lambda name: (junctions[name].vehicle_length, junctions[name].vehicle_width))
        reference = junctions[largest]
        print(f'zones of {largest} ({reference.vehicle_length:g} x {reference.vehicle_width:g} m), K={args.k}, '
              f'margin {args.margin} units, checked against every configuration')
        failures = 0
        for name, other in junctions.items():
            uncovered, needed, zone_cells = size_coverage(reference, other, args.k, args.margin, args.step,
                                                          args.tolerance, only)
            failures += uncovered
            print(f'{name}: box {other.vehicle_length:g} x {other.vehicle_width:g} m, overlapping position pairs {needed}, '
                  f'not covered {uncovered}, zone cells {zone_cells} ({zone_cells / max(needed, 1):.2f}x)')
        print('OK: the zones of the largest vehicle cover every smaller vehicle' if not failures
              else f'FAILED: {failures} overlapping position pairs are not covered')
        sys.exit(1 if failures else 0)
    elif args.command == 'lengths':
        for connector in CONNECTORS:
            sim = [junction.connector_units(connector, k) for k in range(junction.technical_lanes)]
            template = [template_connector_units(junction, connector, k) for k in range(junction.technical_lanes)]
            print(f'{connector}: simulation {[round(v, 1) for v in sim]}  template constants {[round(v, 1) for v in template]}')
    elif args.command == 'conflicts':
        for (first, second), entries in conflict_map(junction, args.step, args.tolerance, only).items():
            print(f'{first:>3} x {second:<3}: {len(entries):2d} lane pairs overlap, {sum(e[2] for e in entries)} cells')
    elif args.command == 'rules':
        rules = set(filter(None, args.rules.split(',')))
        unknown = rules - set(RULES)
        if unknown:
            parser.error(f'unknown rules {sorted(unknown)}')
        zone_pairs = {tuple(sorted(pair.split(':'))) for pair in filter(None, args.zones.split(','))}
        print(f'rules {sorted(rules)}, zones {sorted(zone_pairs)} with K={args.k}')
        rows = rule_coverage(junction, rules, zone_pairs, args.k, args.margin, args.step, args.tolerance, only)
        for first, second, geometric, covered, extra in rows:
            print(f'{"OK " if covered == geometric else "GAP"} {first:>3} x {second:<3}: overlap {geometric:6d}, '
                  f'flagged {covered:6d} ({100.0 * covered / geometric:5.1f}%), flagged without overlap {extra:6d}')
        geometric, covered = sum(row[2] for row in rows), sum(row[3] for row in rows)
        print(f'TOTAL overlap {geometric}, flagged {covered} ({100.0 * covered / geometric:.1f}%), '
              f'flagged without overlap {sum(row[4] for row in rows)}')
    else:
        details, totals = zone_quality(junction, args.max_k, args.margin, args.step, args.tolerance, only)
        for (first, second, lane_first, lane_second), (cells, factors) in details.items():
            print(f'{first:>3} x {second:<3} lanes ({lane_first},{lane_second}): {cells:5d} cells, over-approximation '
                  + ' '.join(f'K={k}: x{f:.2f}' for k, f in enumerate(factors, start=1)))
        for k, (boxes, covered, true_cells) in totals.items():
            print(f'K={k}: x{covered / true_cells:.2f} over-approximation, {boxes} boxes')


if __name__ == '__main__':
    main()
