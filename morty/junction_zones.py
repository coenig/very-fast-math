"""SMV collision constraints shared by task 11 and the offline turn evaluator."""

import hashlib
import json
import re
from itertools import product
from pathlib import Path

from .junction_conflict_geometry import CONNECTORS, NOISE, Junction, spacing_gaps, summarise
from .morty_helper import allowed_sections

ZONE_PAIRS_CONNECTOR = [('c01', 'c03'), ('c23', 'c21'), ('c01', 'c21'), ('c03', 'c23'), ('c03', 'c21'),
                        ('c03', 'c03'), ('c21', 'c21')]
ZONE_PAIRS_SECTION = [('s0', 'c03'), ('s3', 'c03'), ('s2', 'c21'), ('s1', 'c21')]
ZONE_HEADER = '\n-- BOUNDING-BOX CONFLICT ZONES\n'


def alive_flags(model):
    """({car: sections}, {car: connectors}) whose location flags are real variables in the generated model."""
    sections, connectors = {}, {}
    for car, section in re.findall(r'VAR veh___6(\d+)9___\.is_on_sec_(\d) : 0\.\.1;', model):
        sections.setdefault(int(car), set()).add(int(section))
    for car, origin, target in re.findall(r'VAR veh___6(\d+)9___\.is_traversing_from_sec_(\d)_to_sec_(\d) : 0\.\.1;', model):
        connectors.setdefault(int(car), set()).add((int(origin), int(target)))
    return sections, connectors


def _bound(value):
    return f'm{-value}' if value < 0 else str(value)


def _presence(seclet, car, lane):
    prefix = f'veh___6{car}9___.'
    if seclet.startswith('s'):
        return f'{prefix}is_on_sec_{seclet[1]} = 1 & {prefix}lane_coordinate = {lane}'
    origin, target = CONNECTORS[seclet]
    return f'{prefix}is_traversing_from_sec_{origin}_to_sec_{target} = 1 & {prefix}lane_coordinate = {lane}'


def _alive(seclet, car, sections, connectors):
    if seclet.startswith('s'):
        return int(seclet[1]) in sections.get(car, set())
    return CONNECTORS[seclet] in connectors.get(car, set())


def zone_block(model, junction, parts, zone_set='all', margin_units=1, step=1.0, tolerance=NOISE, pair_parts=None):
    """SMV text with the bounding-box exclusion zones of all alive car pairs, to append to the generated EnvModel.

    Per seclet pair and lane pair the overlap region of the vehicle boxes (positions in model units) is covered by
    `parts` open boxes (interval on the first seclet, interval on the second); `pair_parts` maps a seclet pair such as
    ('c03', 'c21') to its own number of boxes. A car is `in a zone` if it is on the seclet and lane and inside the
    interval; two cars collide if each is in the matching interval of one box. Pairs whose location flags are not
    variables in the model are skipped, so a compact model gets only the zones of the routes it allows.

    Every integer position is sampled (the model's positions are integers), and an open interval with a margin of one
    unit contains exactly the sampled positions, so the zones contain every integer position pair whose boxes overlap;
    with a larger margin they are conservative. Same-lane pairs on a curved connector additionally get a spacing band:
    the model keeps cars on one seclet more than one vehicle length apart, but the boxes on a curve still overlap by
    up to 0.3 m at one or two units beyond that (see junction_conflict_geometry.spacing_gaps).
    Returns (text, statistics)."""
    sections, connectors = alive_flags(model)
    cars = sorted(sections)
    pairs = ZONE_PAIRS_CONNECTOR + (ZONE_PAIRS_SECTION if zone_set == 'all' else [])
    predicates, lines, stats = {}, [], {'pairs': 0, 'terms': 0, 'spacing': 0}
    for first, second in pairs:
        boxes = []
        for lane_first, lane_second in product(junction.normalized_lanes(first), junction.normalized_lanes(second)):
            if first == second and lane_first == lane_second:
                continue  # same lane on the same seclet: the same-seclet rule and the spacing band
            mask, pos_a, pos_b = junction.overlap_mask(first, lane_first, second, lane_second, step, tolerance)
            boxes += [(lane_first, lane_second) + box
                      for box in summarise(mask, pos_a, pos_b, (pair_parts or {}).get((first, second), parts), margin_units)]
        for i in cars:
            if not _alive(first, i, sections, connectors):
                continue
            for j in cars:
                if i == j or not _alive(second, j, sections, connectors) or (first == second and j < i):
                    continue
                terms = []
                for lane_first, lane_second, interval_first, interval_second in boxes:
                    names = []
                    for car, seclet, lane, interval in ((i, first, lane_first, interval_first),
                                                        (j, second, lane_second, interval_second)):
                        name = f'veh_{car}_zone_{seclet}_l{lane}_{_bound(interval[0])}_{_bound(interval[1])}'
                        if name not in predicates:
                            prefix = f'veh___6{car}9___.'
                            predicates[name] = (f'DEFINE {name} := {_presence(seclet, car, lane)} & {prefix}abs_pos > '
                                                f'{interval[0]} & {prefix}abs_pos < {interval[1]};')
                        names.append(name)
                    terms.append(f'({names[0]} & {names[1]})')
                if terms:
                    pair = f'veh_{i}_and_veh_{j}_zone_{first}_{second}'
                    lines.append(f'DEFINE {pair} := {" | ".join(terms)};')
                    lines.append(f'INVAR cnt = 0 | !{pair};')
                    stats['pairs'] += 1
                    stats['terms'] += len(terms)
    limit = junction.veh_length_units
    bands = {}
    for (seclet, lane), gap in spacing_gaps(junction, step, tolerance).items():
        if seclet.startswith('c') and gap > limit:
            bands.setdefault(seclet, {})[lane] = gap
    for seclet, lane_gaps in bands.items():
        origin, target = CONNECTORS[seclet]
        for i in cars:
            for j in cars:
                if j <= i or not (_alive(seclet, i, sections, connectors) and _alive(seclet, j, sections, connectors)):
                    continue
                first_car, second_car = f'veh___6{i}9___.', f'veh___6{j}9___.'
                both = (f'{first_car}is_traversing_from_sec_{origin}_to_sec_{target} = 1 & '
                        f'{second_car}is_traversing_from_sec_{origin}_to_sec_{target} = 1')
                close = ' | '.join(f'({first_car}lane_coordinate = {lane} & {second_car}lane_coordinate = {lane} & '
                                   f'abs({first_car}abs_pos - {second_car}abs_pos) <= {gap})'
                                   for lane, gap in sorted(lane_gaps.items()))
                lines.append(f'DEFINE veh_{i}_and_veh_{j}_spacing_{seclet} := {both} & ({close});')
                lines.append(f'INVAR cnt = 0 | !veh_{i}_and_veh_{j}_spacing_{seclet};')
                stats['spacing'] += 1
    stats['predicates'] = len(predicates)
    return ZONE_HEADER + '\n'.join(list(predicates.values()) + lines) + '\n', stats


def install_junction_zones(path, config):
    """Complete a generated task-11 package before either solver backend opens it."""
    original = path.read_text()
    model = original.partition(ZONE_HEADER)[0]
    sections, connectors = alive_flags(model)
    allowed = allowed_sections(config)
    for car in range(config['NONEGOS']):
        expected = allowed.get(car, {0, 1, 2, 3})
        routes = {(a, b) for a, b in CONNECTORS.values() if a in expected and b in expected}
        if sections.get(car) != expected or not routes <= connectors.get(car, set()):
            raise ValueError(f'{path}: missing or inconsistent location flags for junction vehicle {car}')

    block = ''
    if any(routes & {(0, 3), (2, 1)} for routes in connectors.values()):
        block = _cached_zone_block(model, config)
    if model + block != original:
        path.write_text(model + block)


def _cached_zone_block(model, config):
    # The native cache cleans up subdirectories that aren't model packages. Keep zone files at its root.
    cache = config.get('_CACHED_PATH')
    if not cache:
        return zone_block(model, Junction(config), 4)[0]
    key = hashlib.sha256(json.dumps(config, sort_keys=True).encode())
    key.update(model.encode())
    for source in (__file__, Path(__file__).with_name('junction_conflict_geometry.py'), Path(__file__).with_name('morty_helper.py')):
        key.update(Path(source).read_bytes())
    path = Path(cache) / f'junction_zones_{key.hexdigest()}.smv'
    if path.exists():
        checksum, _, block = path.read_text().partition('\n')
        if checksum == hashlib.sha256(block.encode()).hexdigest() and block.startswith(ZONE_HEADER):
            return block
        raise ValueError(f'Invalid junction zone cache entry: {path}. Remove it and regenerate.')
    block = zone_block(model, Junction(config), 4)[0]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(hashlib.sha256(block.encode()).hexdigest() + '\n' + block)
    return block
