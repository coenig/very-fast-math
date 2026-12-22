"""Cost and soundness of letting task-11 cars turn (0 -> 3 for even, 2 -> 1 for odd cars) with bounding-box zones.

The shipped task-11 model lets every car drive its straight route only. This evaluator builds model variants in which
cars may take the turn, solves the same observation blocks with the production persistent backend and checks every
witness against the real vehicle boxes (junction_conflict_geometry.witness_overlaps). Results and conclusions are in
JUNCTION_TURNING_EVALUATION.md.

Variants (--variant NAME=key=value,key=value, several times; without --variant a default set is used):
  mode     static   one model per route assignment: the cars that may turn and still stand on their approach section
                    get the turn exit as their only exit, everyone else keeps the observed straight exit. Needs one
                    native model generation (about 1.3 s) per distinct assignment; the model is as large as the shipped
                    one before the zones are added.
           choice   one model in which the cars of `turners` may take either exit; the solver chooses (goal: `goal`).
           frozen   as choice, plus a frozen per-car route variable pinned by the observation to the assignment.
  turners  none, all, or car ids joined by + (for example 0+1+4+5). Default: all.
  zones    none, or K >= 1: bounding-box exclusion zones with K boxes per lane pair for every pair of seclets that the
           straight rules do not cover, plus a spacing band for cars on the same lane of a curved connector.
           Default: none (the variant is then unsound: cars may collide on the turns).
  margin   zones only: model units (4 per metre) added on each side of every box. 1 is exactly the set of integer
           position pairs whose boxes overlap; a larger margin is conservative. Default: 1.
  sliver   zones only: boxes K for the pair c03 x c21 (the two turns), whose conflict region is a few dozen position
           pairs along thin diagonals, so that one box flags 80 times its area; same or K >= 1. Default: same.
  zone_set all (connector x connector and section x connector pairs) or conn. Default: all.
  goal     choice mode only: straight (every car on its straight exit) or any (every car on an exit). Default: straight.
  lanes    fixed (the connector lane lengths as the template generates them, in the simulation's lane order) or raw
           (the lane order of the template before its lane mirror was fixed: the constant of lane k is the length of
           lane lanes - 1 - k, as in rounds R1 and R3, see the evaluation). Default: fixed.
  turn_speed  none (the template's limit for turns, 20 m/s like every connector) or the speed limit in m/s on the two
           turn connectors (UCD_JUNCTION_TURN_MAX_SPEED). A car is then only assigned its turn if it can still slow
           down to that speed before the end of its approach section (the model brakes by at most a_min per step);
           otherwise it keeps its straight exit, and the row counts it as `late_turners`. Default: none.
The variant named `base` (the shipped model, all cars straight) is always solved first. Every witness of every variant
is checked against the real vehicle boxes at all states; a witness of a zone variant that contains an overlap deeper
than OVERLAP_LIMIT makes the run fail (shallower ones are counted separately: the shipped model itself leaves up to
0.04 m at the crossing of its straight connectors). With --substeps the boxes are also tested at a quarter, half and
three quarters of every step (informational: the model checks the step boundaries only).

Without --package, --config and --queries the committed benchmark fixture morty/benchmarks/task_11_junction is used:
twelve observation blocks of two live eight-car runs and the package and expanded configuration they ran with.
Without --variant the three variants below run: cars 0 and 1 may turn, cars 0, 1, 4 and 5, and all approaching cars.

Example (repository root, about 15 minutes on one worker for the twelve fixture queries; use a new output directory; the
native library prints many NOTE lines, the results are the lines starting with QUERY and SUMMARY):
  python -m morty.evaluate_turn_encodings --output tmp/turn_comparison --substeps
To use observation blocks of another live run, pass --package (its generated example folder), --config (its expanded
morty/envmodel_config.json) and --queries (files with a `-- INIT CONSTRAINTS` block).
"""

import argparse
import copy
import json
import re
import time
from itertools import product
from pathlib import Path

from .evaluate_location_state import (INIT_BEGIN, INIT_END, generate_model, load_library, observation_block,
                                      read_trace, statements)
from .junction_conflict_geometry import (CONNECTORS, DEFAULT_CONFIG, FIXTURE, NOISE, Junction, spacing_gaps,
                                         substep_overlaps, summarise, witness_overlaps)
from .persistent_solver import PersistentSolverPool

REPO = Path(__file__).resolve().parent.parent
SOURCE = {0: 0, 1: 2}  # parity of the car -> source section of its road
EXITS = {0: (1, 3), 1: (3, 1)}  # parity -> (straight exit, turn exit)
ZONE_PAIRS_CONNECTOR = [('c01', 'c03'), ('c23', 'c21'), ('c01', 'c21'), ('c03', 'c23'), ('c03', 'c21'),
                        ('c03', 'c03'), ('c21', 'c21')]
ZONE_PAIRS_SECTION = [('s0', 'c03'), ('s3', 'c03'), ('s2', 'c21'), ('s1', 'c21')]
SLIVER_PAIR = ('c03', 'c21')  # the two turns touch in a thin diagonal sliver that few boxes cannot fit tightly
DEFAULT_VARIANTS = ['turn01=mode=static,turners=0+1,zones=1', 'turn0145=mode=static,turners=0+1+4+5,zones=4',
                    'turnall=mode=static,turners=all,zones=4']
WITNESS_TOLERANCE = 0.001  # metres of penetration that are reported at all
OVERLAP_LIMIT = 0.1  # metres: deeper overlaps of two vehicle boxes in a witness count as collisions of the encoding;
# the shipped straight-through model itself leaves up to 0.04 m at the perpendicular crossing of the straight
# connectors (rounding of the crossing-zone constants), which is not a property of the turn encodings.
SUBSTEP_FRACTIONS = (0.25, 0.5, 0.75)


def parse_variant(text):
    """'name=key=value,key=value' -> (name, options with defaults)."""
    name, _, spec = text.partition('=')
    options = {'mode': 'static', 'turners': 'all', 'zones': 'none', 'margin': '1', 'sliver': 'same', 'zone_set': 'all',
               'goal': 'straight', 'lanes': 'fixed', 'turn_speed': 'none'}
    for item in filter(None, spec.split(',')):
        key, _, value = item.partition('=')
        if key not in options:
            raise ValueError(f'unknown variant option {key!r} in {text!r}')
        options[key] = value
    if options['mode'] not in ('static', 'choice', 'frozen'):
        raise ValueError(f'unknown mode {options["mode"]!r}')
    if options['zones'] != 'none' and int(options['zones']) < 1:
        raise ValueError('zones must be none or at least 1')
    if int(options['margin']) < 0:
        raise ValueError('margin must not be negative')
    if options['sliver'] != 'same' and int(options['sliver']) < 1:
        raise ValueError('sliver must be same or at least 1')
    if options['zone_set'] not in ('all', 'conn') or options['goal'] not in ('straight', 'any') \
            or options['lanes'] not in ('fixed', 'raw'):
        raise ValueError(f'invalid variant {text!r}')
    if options['turn_speed'] != 'none' and float(options['turn_speed']) <= 0:
        raise ValueError('turn_speed must be none or positive')
    return name, options


def turner_set(text, cars):
    if text == 'none':
        return set()
    return set(range(cars)) if text == 'all' else {int(car) for car in text.split('+')}


def observed_cars(block, cars):
    """[(on_straight_section, traversion_from, traversion_to, abs_pos, v)] per car from an observation block (None if
    absent)."""
    result = []
    for car in range(cars):
        values = []
        for name in ('on_straight_section', 'traversion_from', 'traversion_to', 'abs_pos', 'v'):
            match = re.search(rf'INIT env\.veh___6{car}9___\.{name} = (-?\d+);', block)
            values.append(int(match.group(1)) if match else None)
        result.append(tuple(values))
    return result


def can_slow_down(position, speed, end, limit, deceleration):
    """Whether a car at `position` with `speed` (model units, units per step) can be at or below `limit` when it passes
    `end`: per step the model lowers the speed by at most `deceleration` and then advances by the new speed."""
    while speed > limit:
        speed -= deceleration
        position += speed
        if position > end and speed > limit:
            return False
    return True


def assign_routes(block, turners, cars, can_turn=None):
    """Exit section per car: cars past the divergence keep the exit they are heading to, cars still on their approach
    section take the turn exit if they are in `turners` and `can_turn(car, abs_pos, v)` holds (if given), everyone else
    the straight exit."""
    exits = []
    for car, (section, _, target, position, speed) in enumerate(observed_cars(block, cars)):
        straight, turn = EXITS[car % 2]
        if section in (1, 3):
            exits.append(section)
        elif section == -1 and target in (1, 3):
            exits.append(target)
        else:
            turns = car in turners and section == SOURCE[car % 2] and (can_turn is None or can_turn(car, position, speed))
            exits.append(turn if turns else straight)
    return exits


def allowed_sections_heap(sections):
    """NONEGO_ALLOWED_SECTIONS value for {car: [sections]}."""
    return ''.join(f'@(@({car})@@({"".join(f"@({section})@" for section in allowed)})@)@'
                   for car, allowed in sorted(sections.items()))


def route_sections(cars, exits=None, turners=()):
    """Allowed sections: [source, exit] for a fixed exit, [source, straight exit, turn exit] for cars in `turners`."""
    sections = {}
    for car in range(cars):
        straight, turn = EXITS[car % 2]
        if exits is not None:
            sections[car] = [SOURCE[car % 2], exits[car]]
        else:
            sections[car] = [SOURCE[car % 2], straight] + ([turn] if car in turners else [])
    return sections


def exit_goal(exits):
    terms = ' & '.join(f'env.veh___6{car}9___.is_on_sec_{exit_section} = 1 & env.veh___6{car}9___.abs_pos > 5'
                       for car, exit_section in enumerate(exits))
    return f'INVARSPEC  !({terms}) ;'


def any_exit_goal(cars):
    terms = ' & '.join(f'(env.veh___6{car}9___.is_on_sec_1 = 1 | env.veh___6{car}9___.is_on_sec_3 = 1)'
                       f' & env.veh___6{car}9___.abs_pos > 5' for car in range(cars))
    return f'INVARSPEC  !({terms}) ;'


def alive_flags(model):
    """({car: sections}, {car: connectors}) whose location flags are real variables in the generated model."""
    sections, connectors = {}, {}
    for car, section in re.findall(r'VAR veh___6(\d+)9___\.is_on_sec_(\d) : 0\.\.1;', model):
        sections.setdefault(int(car), set()).add(int(section))
    for car, origin, target in re.findall(r'VAR veh___6(\d+)9___\.is_traversing_from_sec_(\d)_to_sec_(\d) : 0\.\.1;', model):
        connectors.setdefault(int(car), set()).add((int(origin), int(target)))
    return sections, connectors


def mirror_connector_lanes(model):
    """Reverse the lane order of the arclength constants of every connector (variant option lanes=raw).

    This restores the constants of the template before its lane mirror was fixed, which passed the technical lane
    index unmirrored to Script::arclengthCubicBezierFromEndPoints, so that the constant of lane k was the length of
    the simulation's lane (lanes - 1 - k). Straight connectors are unaffected."""
    pattern = r'arclength_from_sec_(\d)_to_sec_(\d)_on_lane_(\d) := (\d+)'
    values = {}
    for origin, target, lane, value in re.findall(pattern, model):
        values.setdefault((origin, target), {})[int(lane)] = int(value)

    def mirrored(match):
        origin, target, lane = match[1], match[2], int(match[3])
        lanes = values[(origin, target)]
        return f'arclength_from_sec_{origin}_to_sec_{target}_on_lane_{lane} := {lanes[max(lanes) - lane]}'

    return re.sub(pattern, mirrored, model)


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
    return '\n'.join(['', '-- BOUNDING-BOX CONFLICT ZONES'] + list(predicates.values()) + lines) + '\n', stats


def route_variable_block(model):
    """FROZENVAR route_turn per car that has both exits alive: 1 forbids the straight exit, 0 the turn exit."""
    sections, connectors = alive_flags(model)
    lines = []
    for car in sorted(sections):
        source = SOURCE[car % 2]
        straight, turn = EXITS[car % 2]
        if not {source, straight, turn} <= sections[car]:
            continue
        prefix = f'veh___6{car}9___.'
        lines += [f'FROZENVAR {prefix}route_turn : 0 .. 1;',
                  f'INVAR {prefix}route_turn = 1 -> ({prefix}is_traversing_from_sec_{source}_to_sec_{straight} = 0 '
                  f'& {prefix}is_on_sec_{straight} = 0);',
                  f'INVAR {prefix}route_turn = 0 -> ({prefix}is_traversing_from_sec_{source}_to_sec_{turn} = 0 '
                  f'& {prefix}is_on_sec_{turn} = 0);']
    return '\n'.join(['', '-- ROUTE CHOICE'] + lines) + '\n'


def route_pins(exits, turners):
    """INIT lines that pin route_turn of a `frozen` model (one variable per car in `turners`) to the assigned exits."""
    return ''.join(f'INIT env.veh___6{car}9___.route_turn = {int(exits[car] != EXITS[car % 2][0])};\n'
                   for car in sorted(turners))


def remove_turn_ban(main):
    """Drop the task add-on that forbids the turn connectors (it would forbid every turn)."""
    return re.sub(r'(?m)^INVAR env\.veh___6\d+9___\.is_traversing_from_sec_0_to_sec_3 = 0 & [^;]*;\r?\n', '', main)


def prepare_package(folder, source, model, block, goal, cars, pins=''):
    folder.mkdir(parents=True, exist_ok=True)
    for name in ('planner.cpp_combined.k2', 'planner.cpp_combined.k2.smv'):
        (folder / name).write_bytes((source / name).read_bytes())
    (folder / 'EnvModel.smv').write_text(model)
    main = remove_turn_ban((source / 'main.smv').read_text())
    main = re.sub(r'(?m)^[ \t]*INVARSPEC\b[^;]*;', lambda _: goal, main, count=1)
    main = re.sub(INIT_BEGIN + '.*' + INIT_END, lambda _: block.replace(INIT_END, pins + INIT_END), main, flags=re.S)
    (folder / 'main.smv').write_text(main)
    return main


class ModelFactory:
    """Generates and caches the task-11 models of the variants (native expansion, about 1.3 s per distinct model)."""

    def __init__(self, library, config, junction):
        self.library, self.config, self.junction = library, config, junction
        self.generated, self.finished = {}, {}

    def shipped(self):
        """The model of the configuration as it is (the task overlay's allowed sections)."""
        return generate_model(self.library, self.config, compact=True)

    def generate(self, heap, turn_speed='none'):
        if (heap, turn_speed) not in self.generated:
            config = copy.deepcopy(self.config)
            config['NONEGO_ALLOWED_SECTIONS'] = heap
            if turn_speed != 'none':
                config['UCD_JUNCTION_TURN_MAX_SPEED'] = float(turn_speed)
            self.generated[heap, turn_speed] = generate_model(self.library, config, compact=True)
        return self.generated[heap, turn_speed]

    def model(self, options, heap):
        key = (heap, options['mode'], options['zones'], options['margin'], options['sliver'], options['zone_set'],
               options['lanes'], options['turn_speed'])
        if key not in self.finished:
            model = self.generate(heap, options['turn_speed'])
            if options['lanes'] == 'raw':
                model = mirror_connector_lanes(model)
            if options['mode'] == 'frozen':
                model += route_variable_block(model)
            if options['zones'] != 'none':
                pair_parts = {SLIVER_PAIR: int(options['sliver'])} if options['sliver'] != 'same' else None
                model += zone_block(model, self.junction, int(options['zones']), options['zone_set'],
                                    margin_units=int(options['margin']), pair_parts=pair_parts)[0]
            self.finished[key] = model
        return self.finished[key]


def solve(pool, folder, command, junction, cars, stem, substeps=False):
    started = time.perf_counter()
    try:
        output = pool.check(folder, command)
    except (TimeoutError, RuntimeError) as error:
        pool.close()
        return {'seconds': time.perf_counter() - started, 'error': str(error)[:200]}
    seconds = time.perf_counter() - started
    pool.close()  # keep only one solver process alive at a time
    if output is None:
        raise ValueError('The package is unsupported by the persistent backend')
    sat = 'is false' in output
    row = {'seconds': seconds, 'sat': sat, 'depth': output.count('-> State: ') - 1 if sat else None}
    if sat:
        main = (folder / 'main.smv').read_text()
        states = read_trace(output, main)
        depths = [depth for *_, depth in witness_overlaps(junction, states, cars, WITNESS_TOLERANCE)]
        row['overlaps'] = sum(1 for depth in depths if depth > OVERLAP_LIMIT)
        row['shallow_overlaps'] = len(depths) - row['overlaps']
        row['max_overlap'] = round(max(depths, default=0.0), 3)
        if substeps:
            inside = [depth for *_, depth in substep_overlaps(junction, states, cars, SUBSTEP_FRACTIONS, WITNESS_TOLERANCE)]
            row['substep_overlaps'] = sum(1 for depth in inside if depth > OVERLAP_LIMIT)
        row['turning_cars'] = len(set(re.findall(
            r'env\.(veh___6\d+9___)\.is_traversing_from_sec_(?:0_to_sec_3|2_to_sec_1) = 1', output)))
        (folder / f'trace_{stem}.txt').write_text(output)
        (folder / f'main_{stem}.smv').write_text(main)
    return row


def evaluate(args):
    config = json.loads(args.config.read_text())[args.config_name]
    cars = int(config['NONEGOS'])
    junction = Junction(config)
    variants = dict(parse_variant(text) for text in (args.variant or DEFAULT_VARIANTS))
    if args.output.exists():
        raise ValueError(f'{args.output} already exists; use a new output directory')
    factory = ModelFactory(load_library(), config, junction)
    pool = PersistentSolverPool(REPO / 'external', timeout=args.timeout)
    command = f'msat_check_invar_bmc -i -a falsification -k {args.bound or config["BMC_CNT"]}'
    base_model = factory.shipped()
    deceleration = -int(re.search(r'\ba_min\s*:=\s*(-?\d+)', base_model).group(1))
    approach_ends = {parity: junction.section_lengths[section] * junction.units for parity, section in SOURCE.items()}
    straight = [EXITS[car % 2][0] for car in range(cars)]
    results = []
    try:
        for index, query in enumerate(args.queries):
            block = observation_block(query)
            row = {'query': query.name}
            for name in ['base'] + (list(variants) if index % 2 == 0 else list(variants)[::-1]):
                late = {}
                if name == 'base':
                    model, goal, pins = base_model, exit_goal(straight), ''
                else:
                    options = variants[name]
                    turners = turner_set(options['turners'], cars)
                    can_turn = None
                    if options['turn_speed'] != 'none':
                        limit = round(float(options['turn_speed']) * float(config['DISTANCESCALING'])
                                      / float(config['TIMESCALING']))
                        can_turn = lambda car, position, speed, limit=limit: can_slow_down(
                            position, speed, approach_ends[car % 2], limit, deceleration)
                    exits = assign_routes(block, turners, cars, can_turn)
                    dropped = sum(a != b for a, b in zip(exits, assign_routes(block, turners, cars)))
                    late = {'late_turners': dropped} if dropped else {}
                    if options['mode'] == 'static':
                        if exits == straight:
                            row[name] = {'note': 'no approach car turns, same as base', **late}
                            continue
                        heap, goal, pins = allowed_sections_heap(route_sections(cars, exits=exits)), exit_goal(exits), ''
                    else:
                        heap = allowed_sections_heap(route_sections(cars, turners=turners))
                        goal = any_exit_goal(cars) if options['goal'] == 'any' else exit_goal(straight)
                        pins = route_pins(exits, turners) if options['mode'] == 'frozen' else ''
                        goal = exit_goal(exits) if options['mode'] == 'frozen' else goal
                    model = factory.model(options, heap)
                folder = args.output / name
                prepare_package(folder, args.package, model, block, goal, cars, pins)
                row[name] = solve(pool, folder, command, junction, cars, Path(query.name).stem, args.substeps) | late
            results.append(row)
            print('QUERY', json.dumps(row), flush=True)
    finally:
        pool.close()
    summary = summarise_results(results, list(variants), statements(base_model),
                                [name for name, options in variants.items() if options['zones'] != 'none'])
    (args.output / 'summary.json').write_text(json.dumps({'queries': results, **summary}, indent=2) + '\n')
    print('SUMMARY', json.dumps(summary), flush=True)
    if summary['overlap_violations']:
        raise AssertionError(f'Witnesses of zone variants contain overlaps deeper than {OVERLAP_LIMIT} m '
                             f'between vehicle boxes: {summary["overlap_violations"]}')


def summarise_results(results, names, base_statements, zone_variants=()):
    """Per variant: total seconds, ratio to base over the queries both solved, timeouts and witness overlaps.

    `overlaps` counts the overlaps deeper than OVERLAP_LIMIT, `shallow_overlaps` the shallower ones.
    `overlap_violations` lists the zone variants (`zone_variants`) whose witnesses contain a deep overlap."""
    summary = {'base_statements': len(base_statements), 'totals': {}, 'ratios': {}, 'overlaps': {}, 'shallow_overlaps': {},
               'timeouts': {}, 'substep_overlaps': {}, 'overlap_violations': []}
    for name in ['base'] + names:
        rows = [row for row in results if isinstance(row.get(name), dict) and 'seconds' in row[name]]
        summary['totals'][name] = sum(row[name]['seconds'] for row in rows)
        summary['timeouts'][name] = sum(1 for row in rows if 'error' in row[name])
        summary['overlaps'][name] = sum(row[name].get('overlaps', 0) for row in rows)
        summary['shallow_overlaps'][name] = sum(row[name].get('shallow_overlaps', 0) for row in rows)
        summary['substep_overlaps'][name] = sum(row[name].get('substep_overlaps', 0) for row in rows)
        if name != 'base':
            both = [row for row in rows if 'seconds' in row['base']]
            summary['ratios'][name] = (sum(row[name]['seconds'] for row in both)
                                       / max(sum(row['base']['seconds'] for row in both), 1e-9))
            if name in zone_variants and summary['overlaps'][name]:
                summary['overlap_violations'].append(name)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--package', type=Path, default=FIXTURE / 'package')
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--config-name', default='_config_vehlen=9_vehwidth=9')
    parser.add_argument('--queries', type=Path, nargs='+', default=sorted((FIXTURE / 'queries').glob('*.txt')))
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--variant', action='append', default=[])
    parser.add_argument('--bound', type=int)
    parser.add_argument('--timeout', type=float, default=300)
    parser.add_argument('--substeps', action='store_true', help='also count box overlaps inside the steps of every witness')
    args = parser.parse_args()
    if args.timeout <= 0 or (args.bound is not None and args.bound < 1):
        parser.error('timeout and bound must be positive')
    args.package, args.output = args.package.resolve(), args.output.resolve()
    evaluate(args)


if __name__ == '__main__':
    main()
