"""Matched-query screening of the production perpendicular-crossing encodings."""

import argparse
import ctypes
import hashlib
import json
import os
from pathlib import Path
import re
import statistics
import subprocess
import tempfile
import time

from .evaluate_smv_encodings import pin_trace, read_trace
from .persistent_solver import PersistentSolverPool


REPO = Path(__file__).resolve().parent.parent
BEGIN = '-- Collision checks for cars on different straight connectors'
END = '-- >>> Car 0 <<<'
DEFINITION = re.compile(r'DEFINE\s+(\w+)\s*:=\s*([^;]+);')
PAIR = re.compile(r'veh_(\d+)_on_(\d+)_to_(\d+)_and_veh_(\d+)_on_(\d+)_to_(\d+)(?:_lanes_\d+)?_overlapping')


def crossing_block(model):
    start = model.index(BEGIN)
    end = model.index(END, start)
    return model[start:end]


def generate(config, factored):
    library = ctypes.CDLL(str(REPO / 'lib/libvfm.so'))
    library.expandScript.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int]
    library.expandScript.restype = ctypes.c_char_p
    assignments = []
    strings = []
    for key, value in config.items():
        if isinstance(value, (bool, int, float)):
            assignments.append(f'@{key}={str(value).lower()};')
        elif key.startswith('FIXED_SECTION_') or key in (
                'FORWARD_DRIVING_CAR_IDS', 'BACKWARD_DRIVING_CAR_IDS', 'LANES_MIN_SPEEDS', 'LANES_MAX_SPEEDS'):
            strings.append(f'@{{{value}}}@***********.stringToHeap[{key}].nil')
    assignments.append(f'@FACTORED_CROSSING_CHECKS={str(factored).lower()};')
    script = (f'@{{{REPO / "src/templates"}}}@***********.stringToHeap[MY_PATH].nil\n'
              + '@{' + ' '.join(assignments) + '}@***********.eval.nil\n'
              + '\n'.join(strings) + '\n@{EnvModel.tpl}@********.include\n')
    buffer = ctypes.create_string_buffer(32 * 1024 * 1024)
    model = library.expandScript(script.encode(), buffer, len(buffer)).decode()
    if '@{' in model or '#error' in model or len(model) >= len(buffer) - 1:
        raise ValueError('Native template expansion failed or exceeded the output buffer')
    return crossing_block(model)


def atoms(expression):
    return tuple(sorted(' '.join(term.split()) for term in expression.split('&')))


def verify(original, factored):
    """Expand the factored Boolean DAG and compare every conjunction, including self-pairs."""
    expected = {}
    for name, expression in DEFINITION.findall(original):
        match = PAIR.fullmatch(name)
        if match:
            expected.setdefault(match.groups(), set()).add(atoms(expression))
    definitions = dict(DEFINITION.findall(factored))
    actual = {}
    for name, expression in definitions.items():
        match = PAIR.fullmatch(name)
        if not match:
            continue
        if not expression.lstrip().startswith('FALSE'):
            actual.setdefault(match.groups(), set()).add(atoms(expression))
            continue
        terms = set()
        for alternative in expression.strip().split('|')[1:]:
            first, second = alternative.strip().removeprefix('(').removesuffix(')').split('&')
            first_expression, second_expression = definitions[first.strip()], definitions[second.strip()]
            if first_expression.strip() != 'FALSE' and second_expression.strip() != 'FALSE':
                terms.add(atoms(first_expression + ' & ' + second_expression))
        if terms:
            actual[match.groups()] = terms
    if not expected or actual != expected:
        raise AssertionError('Factored collision relation differs from the original')
    for block in (original, factored):
        names = {name for name, _ in DEFINITION.findall(block) if PAIR.fullmatch(name)}
        constraints = set(re.findall(r'INVAR cnt = 0 \| !(\w+);', block))
        if constraints != names:
            raise AssertionError('Missing or unexpected collision invariant')
    return {'pairs': len(actual), 'legacy_definitions': len(DEFINITION.findall(original)),
            'factored_definitions': len(DEFINITION.findall(factored)),
            'legacy_bytes': len(original), 'factored_bytes': len(factored)}


def self_test():
    config = {'UCD': True, 'EGOLESS': True, 'UCD_COMPACT_ENCODING': True, 'SIMPLE_LC': True,
              'SECTIONS': 4, 'SEGMENTS': 1, 'NONEGOS': 2, 'NUMLANES': 3,
              'LATERAL_LC_GRANULARITY': 0, 'MODEL_INTERSECTION_GEOMETRY': True,
              'TIMESCALING': 2000, 'DISTANCESCALING': 4000,
              'MAX_JUMP_OVER_TECHNICAL_LANES': 1, 'MAX_JUMP_UNTIL_VELOCITY': 3,
              'MIN_JUMP_FROM_VELOCITY': 12,
              'FIXED_SECTION_IDs': '@(0)@@(1)@@(2)@@(3)@',
              'FIXED_SECTION_SOURCE_Xs': '@(0)@@(130)@@(115)@@(115)@',
              'FIXED_SECTION_SOURCE_Ys': '@(0)@@(0)@@(-115)@@(15)@',
              'FIXED_SECTION_ANGLEs': '@(0)@@(0)@@(90)@@(90)@',
              'FIXED_SECTION_LENGTHs': '@(100)@@(100)@@(100)@@(100)@',
              'FIXED_SECTION_CONNECTORS': '@(@(0)@@(@(1)@)@)@@(@(1)@@(@(-1)@)@)@@(@(2)@@(@(3)@)@)@@(@(3)@@(@(-1)@)@)@'}
    for count, lanes, scaling in ((2, 3, 4000), (8, 3, 4000), (3, 2, 2500)):
        config.update(NONEGOS=count, NUMLANES=lanes, DISTANCESCALING=scaling)
        original, factored = generate(config, False), generate(config, True)
        print('CHECK', count, lanes, scaling, verify(original, factored), flush=True)
        broken = factored.replace('INVAR cnt = 0 | !', 'INVAR cnt = 1 | !', 1)
        try:
            verify(original, broken)
        except AssertionError:
            pass
        else:
            raise AssertionError('Verifier accepted a missing invariant')
    config.update(NONEGOS=2, NUMLANES=3, DISTANCESCALING=4000,
                  VEHICLE_LENGTH=5, VEHICLE_WIDTH=200,
                  FIXED_SECTION_SOURCE_Xs='@(0)@@(110)@@(100)@@(100)@',
                  FIXED_SECTION_SOURCE_Ys='@(0)@@(0)@@(-100)@@(10)@')
    original, factored = generate(config, False), generate(config, True)
    print('CHECK filtered_lane_cases', verify(original, factored), flush=True)
    print('CHECK filtered_lane_native_miter', verify_native_relation(original, factored, 4), flush=True)
    config.update(FIXED_SECTION_SOURCE_Xs='@(0)@@(130)@@(0)@@(130)@',
                  FIXED_SECTION_SOURCE_Ys='@(0)@@(0)@@(-115)@@(15)@',
                  FIXED_SECTION_ANGLEs='@(0)@@(0)@@(45)@@(45)@')
    original, factored = generate(config, False), generate(config, True)
    if ''.join(original.split()) != ''.join(factored.split()):
        raise AssertionError('Oblique crossing did not retain the legacy encoding')
    print('CHECK oblique_fallback', len(original), flush=True)


def verify_native_relation(original, factored, max_lane):
    references = {}
    candidates = {}
    definitions = []
    for name, expression in DEFINITION.findall(original):
        match = PAIR.fullmatch(name)
        if match:
            references.setdefault(match.groups(), []).append('reference_' + name)
            definitions.append(f'DEFINE reference_{name} := {expression};')
    for name, expression in DEFINITION.findall(factored):
        definitions.append(f'DEFINE {name} := {expression};')
        match = PAIR.fullmatch(name)
        if match:
            candidates.setdefault(match.groups(), []).append(name)
    variables = sorted(set(re.findall(
        r'veh___6\d+9___\.(?:on_straight_route_\d+_to_\d+|station_on_straight_route_\d+_to_\d+|on_normalized_lane)',
        '\n'.join(definitions))))
    declarations = []
    for variable in variables:
        kind = ('boolean' if '.on_straight_route_' in variable else
                f'0..{max_lane}' if variable.endswith('.on_normalized_lane') else 'integer')
        declarations.append(f'{variable} : {kind};')
    properties = [f'(({" | ".join(names)}) <-> ({" | ".join(candidates.get(pair, ["FALSE"]))}))'
                  for pair, names in references.items()]
    if not properties or candidates.keys() - references.keys():
        raise AssertionError('Unexpected pair coverage in native miter')
    with tempfile.TemporaryDirectory(prefix='vfm-crossing-miter-') as temporary:
        package = Path(temporary)
        (package / 'main.smv').write_text('MODULE main\nVAR\n' + '\n'.join(declarations)
                                         + '\n' + '\n'.join(definitions)
                                         + '\nINVARSPEC ' + ' & '.join(properties) + ';\n')
        result = solve(package, 1, 30, package / 'solver.log')
        if result['outcome'] != 'bounded_unsat':
            raise AssertionError(f'Native collision relation miter failed: {result}')
        return result


def solve(package, bound, timeout, output, pool=None):
    command = package / 'script.cmd'
    command.write_text(f'set on_failure_script_quits 1\ngo_msat\nmsat_check_invar_bmc -i -a falsification -k {bound}\nquit\n')
    environment = dict(os.environ)
    environment['LD_LIBRARY_PATH'] = str(REPO / 'external/linux64/lib') + ':' + environment.get('LD_LIBRARY_PATH', '')
    started = time.perf_counter()
    try:
        if pool is None:
            result = subprocess.run([str(REPO / 'external/linux64/nuXmv'), '-pre', 'cpp', '-source',
                                     command.name, 'main.smv'], cwd=package, env=environment,
                                    capture_output=True, text=True, timeout=timeout)
            text = result.stdout + result.stderr
            if result.returncode:
                output.write_text(text)
                raise RuntimeError(f'nuXmv failed; see {output}')
        else:
            text = pool.check(package, f'msat_check_invar_bmc -i -a falsification -k {bound}')
            if text is None:
                raise ValueError('Package is unsupported by the persistent backend')
    except (subprocess.TimeoutExpired, TimeoutError):
        return {'outcome': 'timeout', 'seconds': time.perf_counter() - started}
    elapsed = time.perf_counter() - started
    output.write_text(text)
    if re.search(r'\b(?:error|syntax error)\b', text, re.I):
        raise RuntimeError(f'nuXmv failed; see {output}')
    states = re.findall(r'-> State: \d+\.(\d+) <-', text)
    if states:
        return {'outcome': 'sat', 'depth': len(states) - 1, 'seconds': elapsed}
    if not re.search(r'no counterexample|cannot falsify', text, re.I):
        raise RuntimeError(f'Unrecognized nuXmv result; see {output}')
    return {'outcome': 'bounded_unsat', 'seconds': elapsed}


def replay_witnesses(folder, config, timeout):
    checks = []
    for source, destination in (('legacy', 'factored'), ('factored', 'legacy')):
        main = (folder / destination / 'main.smv').read_text()
        states = read_trace((folder / f'{source}_0.log').read_text(), main)
        lanes = config['NUMLANES'] + config['LATERAL_LC_GRANULARITY']
        for state in states:
            for name in list(state):
                match = re.search(r'\.lane_b(\d+)$', name)
                if match and int(match[1]) >= lanes:
                    del state[name]
        package = folder / f'replay_{source}_to_{destination}'
        package.mkdir()
        for filename in ('EnvModel.smv', 'planner.cpp_combined.k2.smv'):
            (package / filename).write_bytes((folder / destination / filename).read_bytes())
        (package / 'main.smv').write_text(pin_trace(main, states))
        result = solve(package, len(states) - 1, timeout, package / 'replay.log')
        if result['outcome'] != 'sat' or result['depth'] != len(states) - 1:
            raise AssertionError(f'Projected witness replay failed: {result}')
        result['direction'] = f'{source}_to_{destination}'
        checks.append(result)
    return checks


def benchmark(args):
    config = json.loads(args.config.read_text())[args.config_name]
    original_model = (args.package / 'EnvModel.smv').read_text()
    original = crossing_block(original_model)
    generated = generate(config, False)
    normalize = lambda text: ''.join(text.split())
    if normalize(generated) != normalize(original):
        raise ValueError('Generated crossing geometry does not match the supplied package/config')
    factored = generate(config, True)
    metadata = verify(original, factored)
    args.output.mkdir(parents=True, exist_ok=False)
    results = []
    for label, block in (('legacy', original), ('factored', factored)):
        package = args.output / label
        package.mkdir()
        for filename in ('main.smv', 'planner.cpp_combined.k2.smv'):
            (package / filename).write_bytes((args.package / filename).read_bytes())
        (package / 'EnvModel.smv').write_text(original_model.replace(original, block, 1))
    pool = PersistentSolverPool(REPO / 'external', timeout=args.timeout) if args.persistent else None
    try:
        for repeat in range(args.repeats):
            for label in (('legacy', 'factored') if repeat % 2 == 0 else ('factored', 'legacy')):
                result = solve(args.output / label, args.bound or config['BMC_CNT'], args.timeout,
                               args.output / f'{label}_{repeat}.log', pool)
                result.update(encoding=label, repeat=repeat)
                results.append(result)
                print('SOLVE', result, flush=True)
    finally:
        if pool is not None:
            pool.close()
    signatures = {(result['outcome'], result.get('depth')) for result in results}
    if len(signatures) != 1 or any(result['outcome'] == 'timeout' for result in results):
        raise AssertionError('Outcomes/depths differ or a query timed out')
    medians = {label: statistics.median(result['seconds'] for result in results if result['encoding'] == label)
               for label in ('legacy', 'factored')}
    summary = {'metadata': metadata, 'results': results, 'median_seconds': medians,
               'persistent': args.persistent,
               'speedup': medians['legacy'] / medians['factored'],
               'source_hash': hashlib.sha256(original_model.encode()).hexdigest(),
               'main_hash': hashlib.sha256((args.package / 'main.smv').read_bytes()).hexdigest()}
    if results[0]['outcome'] == 'sat':
        summary['witness_replays'] = replay_witnesses(args.output, config, args.timeout)
    (args.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print('SUMMARY', json.dumps(summary), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--self-test', action='store_true')
    parser.add_argument('--package', type=Path)
    parser.add_argument('--config', type=Path, default=REPO / 'morty/envmodel_config.json')
    parser.add_argument('--config-name', default='_config_vehlen=9_vehwidth=9')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--repeats', type=int, default=3)
    parser.add_argument('--persistent', action='store_true')
    parser.add_argument('--bound', type=int)
    parser.add_argument('--timeout', type=float, default=120)
    args = parser.parse_args()
    if args.self_test:
        self_test()
    elif args.package and args.output:
        if args.repeats < 1 or args.timeout <= 0 or (args.bound is not None and args.bound < 1):
            parser.error('repeats, timeout and bound must be positive')
        args.package = args.package.resolve()
        args.output = args.output.resolve()
        benchmark(args)
    else:
        parser.error('Use --self-test or --package and --output')


if __name__ == '__main__':
    main()