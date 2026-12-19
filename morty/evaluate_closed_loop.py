"""Closed-loop benchmark of the live loop (Windows only: it links external with `mklink /J` and copies bin\\; a Linux port
needs the symlinks of lib/libvfm.so and external/linux64 that prepare_trial of evaluate_mc_selection.py creates).

Parent mode prepares an isolated trial folder (merged standalone config of a task, copied templates and native
binaries, junction to ./external) and runs a child process. Child mode execs the repository's morty.py with per-cycle
and per-query instrumentation and writes metrics.json into the trial folder: for every cycle the model-checking
seconds, the queries (shortcut probe or full), the selected configuration, recycled cars, blind and crashed step counts,
positions, speeds, actions and the planned points; plus the observation block of every cycle (inits/cycle_NNN.txt) and
the selected plan (traces/trace_cycle_NNN.txt with the main_cycle_NNN.smv it ran on, which is the layout that
`python -m morty.junction_conflict_geometry witness <trace>` reads, so live plans can be checked against the real vehicle
boxes; pass --config-name if the selected configuration is not 9x9). summary.json aggregates a run (median and maximum
model-checking seconds per cycle, shortcut hits, blind and crashed steps).

This is the harness that produced the closed-loop numbers of LOCATION_STATE_EVALUATION.md (it was a scratch script
there). It is the tool to measure a turning live loop with: set the overrides with --set (JSON values) and compare the
blind and crashed step counts, and the per-cycle seconds, against runs of the same seeds without them.

Usage (from the repository root; results in tmp/closed_loop/runs/<tag>):
  python -m morty.evaluate_closed_loop --tag base_s110 --seed 110 --steps 40 [--set KEY=JSON ...] [--task task_11.tpl.json]
Two instances started in the same second race on the shared tmp/closed_loop/cfgsrc folder; start them at least 25 s
apart. The environment variable T11_OLD_START=1 starts the cars spread out instead of as one recycled wave.
"""
import argparse
import ast
import json
import os
import shutil
import statistics
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
BENCH = REPO / 'tmp' / 'closed_loop'
RUNS = BENCH / 'runs'


def merged_config(task):
    sys.path.insert(0, str(REPO))
    from morty.morty_helper import load_morty_config
    source = BENCH / 'cfgsrc' / 'morty'
    if source.exists():
        shutil.rmtree(source)
    source.mkdir(parents=True)
    shutil.copytree(REPO / 'morty' / 'master_templates', source / 'master_templates')
    central = json.loads((REPO / 'morty' / 'envmodel_config.tpl.json').read_text())
    template = central['#TEMPLATE']
    template['!UCD_TASK' if '!UCD_TASK' in template else 'UCD_TASK'] = task
    (source / 'envmodel_config.tpl.json').write_text(json.dumps(central, indent=3))
    config = load_morty_config(source / 'envmodel_config.tpl.json')
    config['#TEMPLATE']['UCD_TASK'] = ''
    return config


def remove_trial(folder):
    external = folder / 'external'
    if external.exists() or os.path.islink(external):
        os.rmdir(external)  # Junction: removes only the link.
    shutil.rmtree(folder)


def prepare_trial(folder, config, templates=None):
    if folder.exists():
        remove_trial(folder)
    (folder / 'morty').mkdir(parents=True)
    shutil.copytree(templates or REPO / 'src' / 'templates', folder / 'src' / 'templates')
    shutil.copytree(REPO / 'src' / 'examples' / 'ego_less', folder / 'src' / 'examples' / 'ego_less')
    shutil.copytree(REPO / 'bin', folder / 'bin', ignore=shutil.ignore_patterns('*.lib', '*.exp', 'fl*', 'fltk*'))
    subprocess.run(['cmd', '/c', 'mklink', '/J', str(folder / 'external'), str(REPO / 'external')],
                   check=True, capture_output=True)
    (folder / 'morty' / 'envmodel_config.tpl.json').write_text(json.dumps(config, indent=3))


def summarize(records, wall, exit_code):
    mc = [r['mc_seconds'] for r in records]
    queries = [q for r in records for q in r['queries']]
    shortcut = [q for q in queries if q['point'] is not None]
    full = [q for q in queries if q['point'] is None]
    return {
        'cycles': len(records),
        'exit_code': exit_code,
        'wall_seconds': wall,
        'cycle_seconds_total': sum(r['seconds'] for r in records),
        'mc_seconds_total': sum(mc),
        'mc_seconds_median': statistics.median(mc) if mc else None,
        'mc_seconds_p90': sorted(mc)[int(0.9 * (len(mc) - 1))] if mc else None,
        'mc_seconds_max': max(mc) if mc else None,
        'cycles_by_shortcut': sum(1 for r in records if r['shortcut']),
        'shortcut_queries': len(shortcut),
        'shortcut_hits': sum(q['success'] for q in shortcut),
        'shortcut_seconds': sum(q['seconds'] for q in shortcut),
        'shortcut_solver_seconds': sum(q.get('solver_seconds') or 0.0 for q in shortcut),
        'full_queries': len(full),
        'full_hits': sum(q['success'] for q in full),
        'full_seconds': sum(q['seconds'] for q in full),
        'full_solver_seconds': sum(q.get('solver_seconds') or 0.0 for q in full),
        'recycling_cycles': sum(1 for r in records if r['recycled']),
        'blind_steps': records[-1]['blind_steps'] if records else None,
        'crashed_steps': records[-1]['crashed_steps'] if records else None,
        'selected_priorities': sorted({r['selected'] for r in records if r['selected'] is not None}),
    }


def write_json(path, value):
    temporary = path.with_suffix('.tmp')
    for attempt in range(50):  # Readers can briefly lock files on Windows.
        try:
            temporary.write_text(json.dumps(value))
            temporary.replace(path)
            return
        except OSError:
            time.sleep(0.05)
    raise OSError(f'Could not write {path}')


def child(folder, deadline_seconds):
    sys.path.insert(0, str(REPO))
    from morty import morty_helper as helper
    namespace = {'__name__': 'morty.closed_loop_bench', '__package__': 'morty'}
    records = []
    cycle_queries = []
    cycle_recycled = []
    started = time.perf_counter()

    class RecordingSelector(helper.MCConfigSelector):
        def queries(self, *parameters, **keywords):
            for config_index, point_index in super().queries(*parameters, **keywords):
                self._last = point_index
                yield config_index, point_index

        def record(self, config_index, shortcut, success, seconds):
            cycle_queries.append({'config': config_index, 'point': getattr(self, '_last', None) if shortcut else None,
                                  'success': bool(success), 'seconds': float(seconds),
                                  'solver_seconds': solver_times[-1] if solver_times else None})
            solver_times.clear()
            super().record(config_index, shortcut, success, seconds)

    helper.MCConfigSelector = RecordingSelector
    original_recycle = helper.recycle_junction_vehicles

    def recording_recycle(*parameters, **keywords):
        recycled = original_recycle(*parameters, **keywords)
        cycle_recycled.extend(recycled)
        return recycled

    helper.recycle_junction_vehicles = recording_recycle
    if os.environ.get('T11_OLD_START'):
        helper.place_junction_wave = lambda *parameters, **keywords: False

    from morty import persistent_solver
    original_check = persistent_solver.PersistentSolverPool.check
    solver_times = []

    def timed_check(self, package, bmc_command):
        before = time.perf_counter()
        try:
            return original_check(self, package, bmc_command)
        finally:
            solver_times.append(time.perf_counter() - before)

    persistent_solver.PersistentSolverPool.check = timed_check

    def begin_cycle():
        if time.perf_counter() - started > deadline_seconds:
            raise SystemExit('benchmark deadline reached')
        cycle_queries.clear()
        cycle_recycled.clear()
        return time.perf_counter()

    def end_cycle(iteration, before):
        vehicles = namespace['env'].unwrapped.controlled_vehicles
        records.append({
            'iteration': iteration,
            'seconds': time.perf_counter() - before,
            'mc_seconds': sum(q['seconds'] for q in cycle_queries),
            'queries': list(cycle_queries),
            'selected': namespace.get('selected_cnt'),
            'shortcut': bool(namespace.get('found_shortcut', False)),
            'shortcut_index': namespace.get('shortcut_index') if namespace.get('found_shortcut') else None,
            'recycled': list(cycle_recycled),
            'blind_steps': namespace.get('nocex_count', 0),
            'crashed_steps': namespace.get('crashed_count', 0),
            'positions': [[round(float(v), 3) for v in vehicle.position] for vehicle in vehicles],
            'speeds': [round(float(vehicle.speed), 3) for vehicle in vehicles],
            'headings': [round(float(vehicle.heading), 4) for vehicle in vehicles],
            'crashed': [bool(vehicle.crashed) for vehicle in vehicles],
            'planned': [[[round(float(c), 3) for c in car] for car in step] for step in (namespace.get('positions') or [])[:12]],
            'pp_targets': [[round(float(c), 3) for c in target] for target in namespace.get('coords_for_pp', [])],
            'actions': [[round(float(a), 4) for a in action] for action in namespace.get('action', ())],
            'future_points': len(namespace.get('future_points_str') or []),
        })
        write_json(folder / 'metrics.json', records)
        main_smv = Path(namespace['generated_path_prefix'] + namespace['ucd_config_prios_str'][0]) / 'main.smv'
        if main_smv.exists():
            text = main_smv.read_text()
            begin, end = text.find('-- INIT CONSTRAINTS'), text.find('-- EO INIT CONSTRAINTS')
            if 0 <= begin < end:
                (folder / 'inits').mkdir(exist_ok=True)
                (folder / 'inits' / f'cycle_{iteration:03d}.txt').write_text(text[begin:end + len('-- EO INIT CONSTRAINTS')])
        selected_config = namespace.get('selected_config')
        if selected_config is not None:
            package = Path(namespace['generated_path_prefix'] + selected_config)
            if (package / 'debug_trace_array.txt').exists():
                (folder / 'traces').mkdir(exist_ok=True)
                shutil.copyfile(package / 'debug_trace_array.txt', folder / 'traces' / f'trace_cycle_{iteration:03d}.txt')
                shutil.copyfile(package / 'main.smv', folder / 'traces' / f'main_cycle_{iteration:03d}.smv')

    class InstrumentCycles(ast.NodeTransformer):
        def visit_For(self, node):
            self.generic_visit(node)
            if isinstance(node.target, ast.Name) and node.target.id == 'global_counter':
                before = ast.parse('__cycle_started = __begin_cycle()').body
                after = ast.parse('__end_cycle(global_counter, __cycle_started)').body
                node.body = before + [ast.Try(body=node.body, handlers=[], orelse=[], finalbody=after)]
            return node

    namespace.update(__begin_cycle=begin_cycle, __end_cycle=end_cycle)
    module = InstrumentCycles().visit(ast.parse((REPO / 'morty' / 'morty.py').read_text(encoding='utf-8')))
    ast.fix_missing_locations(module)
    sys.argv = ['morty', '--press', '--live', '--num_runs', '1']
    os.chdir(folder)
    exec(compile(module, str(REPO / 'morty' / 'morty.py'), 'exec'), namespace)


def parse_value(text):
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        return text


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--tag', required=True)
    parser.add_argument('--task', default='task_11.tpl.json')
    parser.add_argument('--seed', type=int, default=110)
    parser.add_argument('--steps', type=int, default=60)
    parser.add_argument('--deadline', type=float, default=1800.0)
    parser.add_argument('--set', action='append', default=[], metavar='KEY=JSON')
    parser.add_argument('--templates', type=Path, help='Alternative src/templates folder')
    parser.add_argument('--child', type=Path)
    args = parser.parse_args()
    if args.child is not None:
        child(args.child, args.deadline)
        return
    config = merged_config(args.task)
    template = config['#TEMPLATE']
    template.update(UCD_START_SEED=args.seed, UCD_STEPS_PER_RUN=args.steps, UCD_MIN_ITERATIONS=0)
    for assignment in args.set:
        key, value = assignment.split('=', 1)
        template[key] = parse_value(value)
    folder = RUNS / args.tag
    prepare_trial(folder, config, args.templates)
    started = time.perf_counter()
    with (folder / 'run.log').open('w') as log:
        process = subprocess.run([sys.executable, str(Path(__file__).resolve()), '--tag', args.tag,
                                  '--deadline', str(args.deadline), '--child', str(folder)],
                                 cwd=REPO, stdout=log, stderr=subprocess.STDOUT)
    wall = time.perf_counter() - started
    path = folder / 'metrics.json'
    records = json.loads(path.read_text()) if path.exists() else []
    summary = summarize(records, wall, process.returncode)
    summary.update(tag=args.tag, seed=args.seed, overrides=args.set)
    (folder / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
