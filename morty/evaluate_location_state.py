"""Matched-query comparison of the original and the compact road-location junction model (task 11).

For each observation block the original model (COMPACT_LOCATION_STATE and FINITE_LANE_COORDINATE off) and the
compact model (both on) are generated from the same expanded configuration and solved with persistent nuXmv
sessions. Outcomes and first witness depths must agree. With --replay every witness is also replayed in the other
model (positions, velocities, lanes and section/connector identity pinned for every step), and a witness with an
injected impossible acceleration must be rejected by the compact model (negative control).

Example (repository root; without --package, --config and --queries the committed fixture
morty/benchmarks/task_11_junction is used: twelve observation blocks of two live eight-car runs):
  python -m morty.evaluate_location_state --output tmp/location_state_comparison --replay
Example with the observation blocks of another live task-11 run that saved its packages:
  python -m morty.evaluate_location_state --package examples/exp_config_vehlen=9_vehwidth=9 \
      --config morty/envmodel_config.json --queries tmp/inits/cycle_000.txt tmp/inits/cycle_001.txt \
      --output tmp/location_state_comparison --replay
The package supplies main.smv (with the task add-ons) and the planner translation; its observation block and
goal are replaced per query. Use a new output directory.
"""

import argparse
import ctypes
import json
import os
import platform
import re
import statistics
import subprocess
import time
from pathlib import Path

from .evaluate_smv_encodings import pin_trace
from .persistent_solver import PersistentSolverPool

REPO = Path(__file__).resolve().parent.parent
FIXTURE = REPO / 'morty' / 'benchmarks' / 'task_11_junction'
INIT_BEGIN, INIT_END = '-- INIT CONSTRAINTS', '-- EO INIT CONSTRAINTS'
HEAP_KEYS = ('FORWARD_DRIVING_CAR_IDS', 'BACKWARD_DRIVING_CAR_IDS', 'LANES_MIN_SPEEDS', 'LANES_MAX_SPEEDS',
             'NONEGO_ALLOWED_SECTIONS')
MODELS = {'original': False, 'compact': True}


def load_library():
    if platform.system() == 'Windows':
        os.environ['PATH'] = str(REPO / 'bin') + os.pathsep + os.environ['PATH']
        library = ctypes.CDLL(str(REPO / 'bin' / 'VFM_MAIN_LIB.dll'))
    else:
        library = ctypes.CDLL(str(REPO / 'lib' / 'libvfm.so'))
    library.expandScript.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t]
    library.expandScript.restype = ctypes.c_char_p
    return library


def generate_model(library, config, compact):
    """Expand EnvModel.tpl for one expanded configuration with the location-state options switched together."""
    assignments, heaps = [], []
    for key, value in config.items():
        if key in ('COMPACT_LOCATION_STATE', 'FINITE_LANE_COORDINATE'):
            continue
        if isinstance(value, (bool, int, float)):
            assignments.append(f'@{key}={str(value).lower()};')
        elif key.startswith('FIXED_SECTION_') or key in HEAP_KEYS:
            if value:
                heaps.append(f'@{{{value}}}@***********.stringToHeap[{key}].nil')
    assignments.append(f'@COMPACT_LOCATION_STATE={str(compact).lower()};')
    assignments.append(f'@FINITE_LANE_COORDINATE={str(compact).lower()};')
    script = (f'@{{{REPO / "src/templates"}}}@***********.stringToHeap[MY_PATH].nil\n'
              + '@{' + ' '.join(assignments) + '}@***********.eval.nil\n' + '\n'.join(heaps)
              + '\n@{EnvModel.tpl}@********.include\n')
    buffer = ctypes.create_string_buffer(64 * 1024 * 1024)
    model = library.expandScript(script.encode(), buffer, len(buffer)).decode()
    if '@{' in model or '#error' in model or len(model) >= len(buffer) - 1:
        raise ValueError('Native template expansion failed or exceeded the output buffer')
    return model


def statements(model):
    text = re.sub(r'(?<![-\w])--[^\n]*', '', model)
    return [part.strip() for part in re.sub(r'\s+', ' ', text).split(';') if part.strip()]


def observation_block(path):
    text = path.read_text()
    begin, end = text.find(INIT_BEGIN), text.find(INIT_END)
    if begin == -1 or end < begin:
        raise ValueError(f'{path} contains no "{INIT_BEGIN}" block')
    return text[begin:end + len(INIT_END)]


def full_goal(nonegos):
    """Task 11: every car must be on its exit section (1 for even, 3 for odd cars) and past 5 model units."""
    terms = ' & '.join(f'env.veh___6{i}9___.is_on_sec_{1 + 2 * (i % 2)} = 1 & env.veh___6{i}9___.abs_pos > 5'
                       for i in range(nonegos))
    return f'INVARSPEC  !({terms}) ;'


def prepare_package(folder, source, model, block, nonegos):
    folder.mkdir(parents=True, exist_ok=True)
    for name in ('planner.cpp_combined.k2', 'planner.cpp_combined.k2.smv'):
        (folder / name).write_bytes((source / name).read_bytes())
    (folder / 'EnvModel.smv').write_text(model)
    main = (source / 'main.smv').read_text()
    main = re.sub(r'(?m)^[ \t]*INVARSPEC\b[^;]*;', lambda _: full_goal(nonegos), main, count=1)
    main = re.sub(INIT_BEGIN + '.*' + INIT_END, lambda _: block, main, flags=re.S)
    (folder / 'main.smv').write_text(main)
    return main


def read_trace(output, main):
    initial = {}
    for match in re.finditer(r'(?m)^INIT (!?)(env\.veh___6\d+9___\.[\w]+)(?: = (-?\d+))?;', main):
        initial[match[2]] = int(match[3]) if match[3] else not bool(match[1])
    states = []
    for line in output.splitlines():
        if re.search(r'-> State: \d+\.\d+ <-', line):
            states.append(dict(states[-1] if states else initial))
        elif states:
            match = re.fullmatch(r'\s*(env\.veh___6\d+9___\.[\w]+) = (-?\d+|TRUE|FALSE)\s*', line)
            if match:
                states[-1][match[1]] = match[2] == 'TRUE' if match[2] in ('TRUE', 'FALSE') else int(match[2])
    return states


def replay(pool, folder, main, states):
    """Pin the trace in the model of this folder; True if the model admits it with the same length."""
    (folder / 'main.smv').write_text(pin_trace(main, states))
    (folder / 'main_pre.smv').write_text(subprocess.run(pool.cpp + ['main.smv'], cwd=folder, capture_output=True,
                                                        text=True, env=pool.env, check=True).stdout)
    (folder / 'script.cmd').write_text('set on_failure_script_quits 1\ngo_msat\n'
                                       f'msat_check_invar_bmc -i -a falsification -k {len(states) - 1}\nquit\n')
    text = subprocess.run(pool.command + ['-int', '-source', 'script.cmd', 'main_pre.smv'], cwd=folder,
                          capture_output=True, text=True, env=pool.env).stdout
    return 'is false' in text and text.count('-> State: ') - 1 == len(states) - 1


def evaluate(args):
    library = load_library()
    config = json.loads(args.config.read_text())[args.config_name]
    models = {name: generate_model(library, config, compact) for name, compact in MODELS.items()}
    if args.output.exists():
        raise ValueError(f'{args.output} already exists; use a new output directory')
    sizes = {name: {'bytes': len(model), 'statements': len(statements(model))} for name, model in models.items()}
    print('MODELS', json.dumps(sizes), flush=True)
    pool = PersistentSolverPool(REPO / 'external', timeout=args.timeout)
    command = f'msat_check_invar_bmc -i -a falsification -k {args.bound or config["BMC_CNT"]}'
    results, mains, control_rejected = [], {}, None
    try:
        for index, query in enumerate(args.queries):
            block = observation_block(query)
            row = {'query': query.name}
            outputs = {}
            for name in (list(MODELS) if index % 2 == 0 else list(MODELS)[::-1]):
                folder = args.output / name
                mains[name] = prepare_package(folder, args.package, models[name], block, config['NONEGOS'])
                started = time.perf_counter()
                output = pool.check(folder, command)
                seconds = time.perf_counter() - started
                if output is None:
                    raise ValueError('The package is unsupported by the persistent backend')
                sat = 'is false' in output
                outputs[name] = output
                row[name] = {'seconds': seconds, 'sat': sat, 'depth': output.count('-> State: ') - 1 if sat else None}
            if args.replay and row['original']['sat'] and row['compact']['sat']:
                for source, destination in (('original', 'compact'), ('compact', 'original')):
                    states = read_trace(outputs[source], mains[source])
                    folder = args.output / f'replay_{source}_to_{destination}'
                    main = prepare_package(folder, args.package, models[destination], block, config['NONEGOS'])
                    row[f'replay_{source}_to_{destination}'] = replay(pool, folder, main, states)
                if control_rejected is None:
                    # Negative control: an impossible acceleration injected into a real witness must be rejected,
                    # otherwise accepted replays would prove nothing.
                    states = read_trace(outputs['original'], mains['original'])
                    states[min(3, len(states) - 1)]['env.veh___609___.v'] += 9
                    folder = args.output / 'replay_negative_control'
                    main = prepare_package(folder, args.package, models['compact'], block, config['NONEGOS'])
                    control_rejected = not replay(pool, folder, main, states)
            results.append(row)
            print('QUERY', json.dumps(row), flush=True)
    finally:
        pool.close()
    mismatches = [row['query'] for row in results
                  if (row['original']['sat'], row['original']['depth']) != (row['compact']['sat'], row['compact']['depth'])]
    failed_replays = [row['query'] for row in results for key, value in row.items()
                      if key.startswith('replay_') and not value]
    totals = {name: sum(row[name]['seconds'] for row in results) for name in MODELS}
    summary = {'models': sizes, 'queries': results, 'total_seconds': totals,
               'median_seconds': {name: statistics.median(row[name]['seconds'] for row in results) for name in MODELS},
               'speedup': totals['original'] / totals['compact'], 'mismatches': mismatches,
               'failed_replays': failed_replays, 'negative_control_rejected': control_rejected}
    (args.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print('SUMMARY', json.dumps({key: summary[key] for key in ('total_seconds', 'speedup', 'mismatches',
                                                               'failed_replays', 'negative_control_rejected')}),
          flush=True)
    if mismatches or failed_replays or control_rejected is False:
        raise AssertionError(f'Outcome or depth mismatch {mismatches}; failed replays {failed_replays}; '
                             f'negative control rejected: {control_rejected}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--package', type=Path, default=FIXTURE / 'package')
    parser.add_argument('--config', type=Path, default=FIXTURE / 'expanded_config.json')
    parser.add_argument('--config-name', default='_config_vehlen=9_vehwidth=9')
    parser.add_argument('--queries', type=Path, nargs='+', default=sorted((FIXTURE / 'queries').glob('*.txt')))
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--bound', type=int)
    parser.add_argument('--timeout', type=float, default=1800)
    parser.add_argument('--replay', action='store_true')
    args = parser.parse_args()
    if args.timeout <= 0 or (args.bound is not None and args.bound < 1):
        parser.error('timeout and bound must be positive')
    args.package, args.output = args.package.resolve(), args.output.resolve()
    evaluate(args)


if __name__ == '__main__':
    main()
