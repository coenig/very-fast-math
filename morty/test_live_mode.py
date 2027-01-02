import ast
import contextlib
import glob
import io
import json
import math
import os
import re
import shutil
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, mock_open, patch

from . import morty_helper as helper


class LiveModeTests(unittest.TestCase):
    @unittest.skipUnless(Path('lib/libvfm.so').exists() and os.name != 'nt', 'native library not available')
    def test_success_condition_variable_mapping_is_extensible(self):
        values = ([10.0, 5.0], [1.0, 2.0], [3.0, 4.0])
        scalars = {'NONEGOS': 2, 'elapsed': 1e-7}
        vehicles = {'x': values[0], 'y': values[1], 'v': values[2], 'heading': [0.0, 1.5]}
        with patch.object(helper, 'success_condition_variables', return_value=(scalars, vehicles)):
            self.assertTrue(helper.evaluate_success_condition(
                'elapsed > 0 && veh_1.heading == 1.5 && veh_heading[1] == 1.5', *values, 2, live=True))
            self.assertFalse(helper.evaluate_success_condition(
                'veh_0.heading > veh_heading[1]', *values, 2, live=True))
        with patch.object(helper, 'success_condition_variables', return_value=({'NONEGOS': 2, 'elapsed': float('nan')}, vehicles)):
            with self.assertRaisesRegex(ValueError, 'out-of-range elapsed'):
                helper.evaluate_success_condition('true', *values, 2, live=True)
        with patch.object(helper, 'success_condition_variables', return_value=(scalars, dict(vehicles, heading=[0.0]))):
            with self.assertRaisesRegex(ValueError, 'match NONEGOS'):
                helper.evaluate_success_condition('true', *values, 2, live=True)

    @unittest.skipUnless(Path('lib/libvfm.so').exists() and os.name != 'nt', 'native library not available')
    def test_success_condition_exposes_fixed_section_frames(self):
        frames = helper.fixed_section_frames({
            'FIXED_SECTION_IDs': '@(0)@@(1)@@(7)@',
            'FIXED_SECTION_SOURCE_Xs': '@(0)@@(130)@@(115)@',
            'FIXED_SECTION_SOURCE_Ys': '@(0)@@(0)@@(-115)@',
            'FIXED_SECTION_ANGLEs': '@(0)@@(0)@@(90)@',
        })
        values = ([10.0, 5.0], [1.0, 2.0], [3.0, 4.0])
        self.assertTrue(helper.evaluate_success_condition(
            'fixed_section_7.source.x == 115 && fixed_section_7.source.y == -115 && fixed_section_7.angle > 1.5 && fixed_section_7.angle < 1.6',
            *values, 2, section_frames=frames, live=True))
        self.assertFalse(helper.evaluate_success_condition('fixed_section_1.source.x == 0',
                                                           *values, 2, section_frames=frames, live=True))
        with self.assertRaisesRegex(ValueError, 'fixed_section_7.source.x'):
            helper.evaluate_success_condition('fixed_section_7.source.x == 115', *values, 2, live=True)
        with self.assertRaisesRegex(ValueError, 'section_7.source.x'):
            helper.evaluate_success_condition('section_7.source.x == 115', *values, 2, section_frames=frames, live=True)

    def test_driver_passes_section_frames_to_success_condition(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        assignment = next(node for node in ast.walk(module) if isinstance(node, ast.Assign)
                          and any(isinstance(target, ast.Name) and target.id == 'successed' for target in node.targets))
        evaluate = Mock(return_value=True)
        frames = {2: (1.5, 115, -115)}
        scope = {'evaluate_success_condition': evaluate, 'success_condition': 'fixed_section_2.source.x > 0',
                 'egos_x': [1], 'egos_y': [2], 'egos_v': [3], 'nonegos': 1,
                 'section_frames': frames, 'args': SimpleNamespace(live=True)}
        exec(compile(ast.Module(body=[assignment], type_ignores=[]), '<success condition>', 'exec'), scope)
        evaluate.assert_called_once_with('fixed_section_2.source.x > 0', [1], [2], [3], 1, section_frames=frames, live=True)
        self.assertTrue(scope['successed'])

    @unittest.skipUnless(Path('lib/libvfm.so').exists() and os.name != 'nt', 'native library not available')
    def test_checked_success_condition_evaluates_and_reports_errors(self):
        values = ([10.0, 5.0], [1.0, 2.0], [1e-7, 3.0])
        self.assertTrue(helper.evaluate_success_condition('veh_0.v < veh_1.v && veh_v[0] > 0', *values, 2, live=True))
        self.assertFalse(helper.evaluate_success_condition('veh_0.x < veh_1.x', *values, 2, live=True))
        self.assertTrue(helper.evaluate_success_condition('@i = 0; @ok = 1; while(i < NONEGOS) { @ok = ok && veh_x[i] > 0; @i = i + 1 }; ok', *values, 2, live=True))
        for expression in ('veh_0.v <', 'veh_2.x > 0', 'veh_9.v > 0', '0 / 0', '2', '@{1}@.eval'):
            with self.subTest(expression=expression), self.assertRaises(ValueError):
                helper.evaluate_success_condition(expression, *values, 2, live=True)
        with self.assertRaisesRegex(ValueError, 'out-of-range'):
            helper.evaluate_success_condition('true', [float('inf'), 5.0], *values[1:], 2, live=True)
        with self.assertRaisesRegex(ValueError, 'match NONEGOS'):
            helper.evaluate_success_condition('true', [10.0, 5.0, 0.0], *values[1:], 2, live=True)

    @unittest.skipUnless(Path('lib/libvfm.so').exists() and os.name != 'nt', 'native library not available')
    def test_corrected_task_success_boundaries(self):
        source = Path(__file__).parent
        conditions = {task: json.loads((source / 'master_templates' / f'task_{task}.tpl.json').read_text())
                      ['!#TEMPLATE']['UCD_SUCCESS_CONDITION'] for task in (1, 4, 9)}
        cases = [(1, [1, 2, 3], [50, 50.5, 49.5], True),
                 (1, [1, 2, 3], [50, 51, 50], False),
                 (4, [-1, -2, -3], [0, 0, 0], True),
                 (4, [-1, -3, -2], [0, 0, 0], False),
                 (4, [-1], [0], True),
                 (9, [476, 500, 600], [0, 0, 0], True),
                 (9, [476, 475, 600], [0, 0, 0], False)]
        for task, positions, velocities, expected in cases:
            with self.subTest(task=task, positions=positions, velocities=velocities):
                self.assertEqual(helper.evaluate_success_condition(
                    conditions[task], positions, [0] * len(positions), velocities, len(positions), live=True), expected)

    @unittest.skipUnless(Path('lib/libvfm.so').exists() and os.name != 'nt', 'native library not available')
    def test_task_success_expressions_use_actual_vehicles(self):
        source = Path(__file__).parent
        cases = [([50, 40, 30, 20, 10], [1, 2, 3, 1, 2], [0, 0, 0, 0, 0]),
             ([480, 490, 500, 510, 520], [0, 4, 0, 0, 0], [50, 50, 50, 50, 50]),
             ([100, 110, 120, 130, 140], [1, 1, 1, 1, 1], [10, 10, 10, 10, 20]),
             ([-1, -2, -3, -4, -5], [1, 1, 1, 1, 1], [2, 3, 4, 5, 6])]
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'envmodel_config.tpl.json'
            shutil.copytree(source / 'master_templates', path.parent / 'master_templates')
            central = json.loads((source / 'envmodel_config.tpl.json').read_text())
            for task in range(12):
                central['#TEMPLATE']['!UCD_TASK'] = f'task_{task}.tpl.json'
                path.write_text(json.dumps(central))
                condition = helper.load_morty_config(path)['#TEMPLATE']['UCD_SUCCESS_CONDITION']
                for positions, laterals, velocities in cases:
                    expected = [all(value < 1 for value in velocities),
                                all(abs(value - 50) < 1 for value in velocities),
                                helper.maxDifferenceArray(laterals) < 4,
                                all(positions[index] >= positions[index + 1] - 20 for index in range(4))
                                and all(velocities[index] <= 10 for index in range(4)) and velocities[4] >= 20,
                                helper.inverseSortingArray(positions), True, True,
                                positions[0] >= positions[4] and positions[1] <= positions[2], False,
                                all(value > 475 for value in positions), False, False][task]
                    with self.subTest(task=task, positions=positions):
                        self.assertEqual(helper.evaluate_success_condition(condition, positions, laterals, velocities, 5, live=True), expected)

    @unittest.skipUnless(Path('lib/libvfm.so').exists() and os.name != 'nt', 'native library not available')
    def test_success_expression_handles_variable_vehicle_counts(self):
        source = Path(__file__).parent
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'envmodel_config.tpl.json'
            shutil.copytree(source / 'master_templates', path.parent / 'master_templates')
            central = json.loads((source / 'envmodel_config.tpl.json').read_text())
            for task in range(12):
                central['#TEMPLATE']['!UCD_TASK'] = f'task_{task}.tpl.json'
                path.write_text(json.dumps(central))
                condition = helper.load_morty_config(path)['#TEMPLATE']['UCD_SUCCESS_CONDITION']
                for count in (0, 1, 2, 4, 6, 10):
                    if (task == 3 and count < 5) or (task == 7 and count < 3):
                        continue
                    positions = [float(100 - 10 * index) for index in range(count)]
                    laterals = [float(index % 3) for index in range(count)]
                    velocities = [float(index % 2) for index in range(count)]
                    expected = [lambda: all(value < 1 for value in velocities),
                                lambda: all(abs(value - 50) < 1 for value in velocities),
                                lambda: helper.maxDifferenceArray(laterals) < 4,
                                lambda: all(positions[index] >= positions[index + 1] - 20 for index in range(4))
                                and all(velocities[index] <= 10 for index in range(4)) and velocities[4] >= 20,
                                lambda: helper.inverseSortingArray(positions), lambda: True, lambda: True,
                                lambda: positions[0] >= positions[count - 1] and positions[1] <= positions[2],
                                lambda: False, lambda: all(value > 475 for value in positions),
                                lambda: False, lambda: False][task]()
                    with self.subTest(task=task, count=count):
                        self.assertEqual(helper.evaluate_success_condition(condition, positions, laterals, velocities, count, live=True), expected)

    def test_shortcut_spec_preserves_property_kind(self):
        self.assertEqual(helper.shortcut_spec('INVARSPEC !(x = 1);', '& x = 2'),
                         'INVARSPEC !(TRUE & x = 2);')
        self.assertEqual(helper.shortcut_spec('LTLSPEC NAME goal := G !(x = 1);', '& x = 2'),
                         'LTLSPEC G !(TRUE & x = 2);')
        with self.assertRaisesRegex(ValueError, 'INVARSPEC or LTLSPEC'):
            helper.shortcut_spec('SPEC x;', '& x = 2')

    @staticmethod
    def mc_timeout_definitions(module):
        # The MC-timeout helpers and globals that run_planning_script and run_persistent_query use.
        return [node for node in module.body
                if isinstance(node, ast.FunctionDef) and node.name in (
                    'report_mc_timeout', 'clear_mc_timeout_markers', 'collect_mc_timeout_markers')
                or isinstance(node, ast.Assign) and ast.unparse(node.targets[0]) in (
                    'MC_TIMEOUT_MARKER', 'cycle_mc_timeouts')]

    @staticmethod
    def junction_waypoint(*cars):
        lines = []
        for car, (abs_pos, lane, section, origin, target) in enumerate(cars):
            prefix = f'env.veh___6{car}9___.'
            lines += [f'& {prefix}abs_pos={abs_pos}', f'& {prefix}on_normalized_lane={lane}',
                      f'& {prefix}on_straight_section={section}', f'& {prefix}traversion_from={origin}',
                      f'& {prefix}traversion_to={target}', f'& abs({prefix}v - (40)) <= 4']
        return '\n'.join(lines) + '\n'

    def test_shortcut_waypoints_are_placed_on_their_sections_and_connectors(self):
        frames = helper.fixed_section_frames({
            'FIXED_SECTION_IDs': '@(0)@@(1)@@(2)@@(3)@', 'FIXED_SECTION_SOURCE_Xs': '@(0)@@(130)@@(115)@@(115)@',
            'FIXED_SECTION_SOURCE_Ys': '@(0)@@(0)@@(-115)@@(15)@', 'FIXED_SECTION_ANGLEs': '@(0)@@(0)@@(90)@@(90)@'})
        lengths = {section: 100.0 for section in frames}
        # Distance scale 4, three lanes: normalized lane 2 is the road center, lane 0 lies 4 m to its left.
        waypoint = self.junction_waypoint((60, 2, -1, 0, 1), (200, 2, 2, -1, -1), (40, 0, -1, 2, 3), (20, 4, 0, -1, -1))
        coords = helper.future_point_world_coords(waypoint, 4, 4.0, 3, 3, 4.0,
                                                  section_frames=frames, section_lengths=lengths)
        expected = [[115.0, 4.0], [115.0, -61.0], [111.0, -1.0], [5.0, 0.0]]
        for car, (actual, wanted) in enumerate(zip(coords, expected)):
            with self.subTest(car=car):
                self.assertAlmostEqual(actual[0], wanted[0], places=3)
                self.assertAlmostEqual(actual[1], wanted[1], places=3)
        self.assertIsNone(helper.future_point_world_coords(waypoint, 4, 4.0, 3, 3, 4.0, section_frames={0: frames[0]},
                                                           section_lengths={0: 100.0}))

    def test_shortcut_waypoints_without_sections_keep_the_straight_road_mapping(self):
        waypoint = '& env.veh___609___.abs_pos=10\n& env.veh___609___.on_normalized_lane=1\n& abs(env.veh___609___.v - (8)) <= 0\n'
        self.assertEqual(helper.future_point_world_coords(waypoint, 1, 4.0, 2, 2, 4.0), [[2.5, 2.0]])
        self.assertIsNone(helper.future_point_world_coords(waypoint, 2, 4.0, 2, 2, 4.0))

    def test_shortcut_tail_continues_after_last_occurrence_of_reached_waypoint(self):
        reached = self.junction_waypoint((60, 2, -1, 0, 1))
        replayed = reached.replace('(40)) <= 4', '(38)) <= 3')
        on_other_seclet = self.junction_waypoint((60, 2, 1, -1, -1))
        later = self.junction_waypoint((70, 2, -1, 0, 1))
        self.assertEqual(helper.last_matching_future_point([reached, later, replayed, later], 0), 2)
        self.assertEqual(helper.last_matching_future_point([reached, later, on_other_seclet, later], 0), 0)

    @unittest.skipUnless(Path('external/win32/nuXmv.exe' if os.name == 'nt' else 'external/linux64/nuXmv').exists(),
                         'nuXmv not available')
    def test_ltl_shortcut_matches_invariant_reachability(self):
        from .persistent_solver import PersistentSolverPool

        pool = PersistentSolverPool('external')
        with TemporaryDirectory() as folder:
            package = Path(folder)
            model = ('MODULE main\nVAR x : 0..4;\n'
                     'ASSIGN init(x) := 0; next(x) := case x < 3 : x + 1; TRUE : x; esac;\n')
            for target in (2, 4):
                for kind, command in (('INVARSPEC', 'msat_check_invar_bmc -i -a falsification -k 4'),
                                      ('LTLSPEC', 'msat_check_ltlspec_bmc -k 4')):
                    with self.subTest(target=target, kind=kind):
                        spec = helper.shortcut_spec(kind + ' TRUE;', f'& x = {target}')
                        (package / 'main.smv').write_text(model + spec + '\n')
                        (package / 'script.cmd').write_text('go_msat\n' + command + '\nquit\n')
                        result = subprocess.run(pool.command + ['-source', 'script.cmd', 'main.smv'], cwd=package,
                                                env=pool.env, capture_output=True, text=True, timeout=30)
                        output = result.stdout + result.stderr
                        self.assertEqual(result.returncode, 0, output)
                        self.assertEqual('is false' in output, target == 2, output)
                        if target == 4:
                            self.assertIn('no counterexample found', output)

    def test_shortcut_bmc_bound_updates_ltl_and_invariant_commands(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        function = next(node for node in module.body if isinstance(node, ast.FunctionDef)
                        and node.name == 'write_bmc_bound')
        with TemporaryDirectory() as folder:
            namespace = {'Path': Path, 're': re, 'generated_path_prefix': str(Path(folder) / 'exp')}
            exec(compile(ast.Module(body=[function], type_ignores=[]), '<bmc bound>', 'exec'), namespace)
            package = Path(namespace['generated_path_prefix'] + '_config')
            package.mkdir()
            path = package / 'script.cmd'
            for command in ('msat_check_invar_bmc -i -a falsification -k 30',
                            'msat_check_ltlspec_bmc -N 2 -k 30'):
                path.write_text('go_msat\n' + command + '\nquit\n')
                namespace['write_bmc_bound']('_config', 7)
                self.assertIn(command.replace('-k 30', '-k 7'), path.read_text())
            path.write_text('check_ltlspec_ic3 -i\n')
            namespace['write_bmc_bound']('_config', 7)
            self.assertEqual(path.read_text(), 'check_ltlspec_ic3 -i\n')

    def test_persistent_ltl_query_falls_back_to_native_solver(self):
        from ctypes import create_string_buffer

        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        function = next(node for node in module.body if isinstance(node, ast.FunctionDef)
                        and node.name == 'run_persistent_query')
        with TemporaryDirectory() as folder:
            prefix = str(Path(folder) / 'generated')
            package = Path(prefix + '_config')
            package.mkdir()
            (package / 'script.cmd').write_text('msat_check_ltlspec_bmc -k 30\n')
            (package / 'debug_trace_array.txt').write_text('stale')
            pool = SimpleNamespace(check=Mock())
            fallback = Mock(return_value=b'native result')
            namespace = {'Path': Path, 'generated_path_prefix': prefix, 'ucd_config_prios_str': ['_config'],
                         'show_sim_status': Mock(), 'viz_state': helper.VizState(), 'global_counter': 0,
                         'persistent_pool': pool, 'run_planning_script': fallback}
            exec(compile(ast.Module(body=[function], type_ignores=[]), '<persistent ltl>', 'exec'), namespace)
            result = namespace['run_persistent_query']('solve', 'output', create_string_buffer(100), 'full', '_config')
            self.assertEqual(result, b'native result')
            pool.check.assert_not_called()
            fallback.assert_called_once()
            self.assertEqual((package / 'debug_trace_array.txt').read_text(), '')

    def test_goal_extraction_and_replacement_are_per_configuration(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        functions = [node for node in module.body if isinstance(node, ast.FunctionDef)
                     and node.name in {'collapse_empty_lines', 'read_spec_from_main_smv', 'write_spec_to_main_smv'}]
        namespace = {'Path': Path, 're': re}
        exec(compile(ast.Module(body=functions, type_ignores=[]), '<goal functions>', 'exec'), namespace)
        with TemporaryDirectory() as folder:
            namespace['generated_path_prefix'] = str(Path(folder) / 'exp')
            goals = {}
            for name, value, kind in [('_a', 1, 'INVARSPEC'), ('_b', 2, 'LTLSPEC')]:
                package = Path(namespace['generated_path_prefix'] + name)
                package.mkdir()
                (package / 'main.smv').write_text(f'-- INVARSPEC in a comment;\n{kind} !(x = {value});\n')
                goals[name] = namespace['read_spec_from_main_smv'](name)
                namespace['write_spec_to_main_smv'](name, 'INVARSPEC FALSE;')
                namespace['write_spec_to_main_smv'](name, goals[name])
                self.assertEqual(namespace['read_spec_from_main_smv'](name), f'{kind} !(x = {value});')
                self.assertIn('-- INVARSPEC in a comment;', (package / 'main.smv').read_text())
            (Path(namespace['generated_path_prefix'] + '_a') / 'main.smv').write_text('INVARSPEC incomplete')
            with self.assertRaisesRegex(ValueError, 'No complete INVARSPEC'):
                namespace['read_spec_from_main_smv']('_a')
            (Path(namespace['generated_path_prefix'] + '_a') / 'main.smv').write_text('INVARSPEC MORTY_PLACEHOLDER_SPEC;')
            with self.assertRaisesRegex(ValueError, 'set SPEC'):
                namespace['read_spec_from_main_smv']('_a')

    def test_evaluation_records_configuration_specific_goal(self):
        module = ast.parse(Path(__file__).with_name('evaluate_mc_selection.py').read_text())
        evaluate = next(node for node in module.body if isinstance(node, ast.FunctionDef) and node.name == 'evaluate_child')
        function = next(node for node in evaluate.body if isinstance(node, ast.FunctionDef) and node.name == 'observe_query')
        with TemporaryDirectory() as folder:
            records = []
            scope = {'namespace': {'global_counter': 1, 'ucd_config_prios_str': ['first', 'second'],
                                   'mcinput': 'input', 'spec_res': {'first': 'LTLSPEC G goal_1;', 'second': 'INVARSPEC goal_2;'},
                                   'future_points_str': ['point']},
                     'template': {}, 'folder': Path(folder), 'queries': records, 'json': json,
                     'shortcut_spec': helper.shortcut_spec}
            exec(compile(ast.Module(body=[function], type_ignores=[]), '<observe query>', 'exec'), scope)
            scope['observe_query']({'priority': 1, 'shortcut': False})
            scope['observe_query']({'priority': 0, 'shortcut': True, 'point_index': 0})
            self.assertEqual(records[0]['target'], 'INVARSPEC goal_2;')
            self.assertEqual(records[1]['target'], 'LTLSPEC G !(TRUE point);')

    def test_detailed_archive_merged_template_is_standalone(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            path = root / 'envmodel_config.tpl.json'
            tasks = root / 'master_templates'
            tasks.mkdir()
            path.write_text(json.dumps({'#TEMPLATE': {'!UCD': True, '!UCD_TASK': 'task_4.tpl.json',
                                                      'NUMLANES': 2, 'SCALE': '#{ 4 * x }#'}}))
            (tasks / 'task_4.tpl.json').write_text(json.dumps({
                'EXTENDS': 'task_0-4.tpl.json', '#TEMPLATE': {'!UCD_EXP_NUM': 4, 'NUMLANES': 4}}))
            (tasks / 'task_0-4.tpl.json').write_text(json.dumps({'#TEMPLATE': {'NONEGOS': 5}}))
            config = helper.load_morty_config(path)
            original = json.loads(json.dumps(config))
            helper._save_merged_config_to_archive(3, str(root / 'exp'), config)
            archive = root / 'exp/detailed_archive/run_3'
            merged_path = archive / 'merged_config.tpl.json'
            (archive / 'master_templates').mkdir()
            (archive / 'master_templates/task_4.tpl.json').write_text('{invalid')
            merged = helper.load_morty_config(merged_path)
            expected = json.loads(json.dumps(config))
            expected['#TEMPLATE']['UCD_TASK'] = ''
            self.assertEqual(merged, expected)
            self.assertEqual(merged['#TEMPLATE']['SCALE'], '#{ 4 * x }#')
            self.assertEqual(config, original)

    def test_empty_task_selector_uses_only_central_config(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'envmodel_config.tpl.json'
            tasks = path.parent / 'master_templates'
            tasks.mkdir()
            (tasks / 'task_4.tpl.json').write_text(json.dumps({
                '#TEMPLATE': {'UCD_EXP_NUM': 4, 'BMC_CNT': 50, 'NUMLANES': 8}}))
            (tasks / 'task_0-4.tpl.json').write_text('{invalid')
            central = {'#TEMPLATE': {'!UCD': True, '!UCD_TASK': '', '!UCD_EXP_NUM': 4,
                                     '!BMC_CNT': 30, 'NUMLANES': 2}}
            path.write_text(json.dumps(central))
            sources = {}
            config = helper.load_morty_config(path, source_files=sources)
            self.assertEqual(config['#TEMPLATE'], {'UCD': True, 'UCD_TASK': '', 'UCD_EXP_NUM': 4,
                                                   'BMC_CNT': 30, 'NUMLANES': 2})
            self.assertEqual(set(sources), {Path(path.name)})
            self.assertEqual(json.loads(path.read_text()), central)
            central['#TEMPLATE']['!UCD_EXP_NUM'] = -1
            path.write_text(json.dumps(central))
            with self.assertRaisesRegex(ValueError, 'UCD_EXP_NUM'):
                helper.load_morty_config(path)
            path.write_text(json.dumps({'#TEMPLATE': {'UCD_TASK': '', 'UCD_EXP_NUM': 4, 'NUMLANES': 2}}))
            self.assertEqual(helper.load_morty_config(path)['#TEMPLATE']['NUMLANES'], 2)

    def test_detailed_archive_preserves_only_used_config_sources(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            path = root / 'envmodel_config.tpl.json'
            tasks = root / 'master_templates'
            tasks.mkdir()
            path.write_text('{"#TEMPLATE":{"UCD":true,"UCD_TASK":"task_4.tpl.json"}}\n')
            (tasks / 'task_4.tpl.json').write_text('{"EXTENDS":"task_0-4.tpl.json","#TEMPLATE":{"UCD_EXP_NUM":4}}\n')
            (tasks / 'task_0-4.tpl.json').write_text('{"#TEMPLATE":{"NUMLANES":4}}\n')
            (tasks / 'task_7.tpl.json').write_text('{"#TEMPLATE":{"UCD_EXP_NUM":7}}\n')
            sources = {}
            config = helper.load_morty_config(path, source_files=sources)
            self.assertEqual(config['#TEMPLATE']['NUMLANES'], 4)
            (tasks / 'task_0-4.tpl.json').write_text('{"#TEMPLATE":{"NUMLANES":9}}\n')
            helper._save_source_configs_to_archive(3, str(root / 'exp'), sources)
            archive = root / 'exp/detailed_archive/run_3/source_config'
            self.assertEqual({item.relative_to(archive) for item in archive.rglob('*') if item.is_file()},
                             {Path('envmodel_config.tpl.json'), Path('master_templates/task_4.tpl.json'),
                              Path('master_templates/task_0-4.tpl.json')})
            self.assertEqual(helper.load_morty_config(archive / path.name), config)
            for relative_path, content in sources.items():
                self.assertEqual((archive / relative_path).read_bytes(), content)

    def test_source_capture_supports_legacy_range_and_no_task(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            path = root / 'envmodel_config.tpl.json'
            tasks = root / 'master_templates'
            tasks.mkdir()
            path.write_text(json.dumps({'#TEMPLATE': {'UCD_EXP_NUM': 4}}))
            (tasks / 'task_0-4.tpl.json').write_text(json.dumps({'#TEMPLATE': {'NUMLANES': 4}}))
            sources = {}
            helper.load_morty_config(path, source_files=sources)
            self.assertEqual(set(sources), {Path(path.name), Path('master_templates/task_0-4.tpl.json')})
            path.write_text(json.dumps({'#TEMPLATE': {'UCD_EXP_NUM': 6}}))
            helper.load_morty_config(path, source_files=sources)
            self.assertEqual(set(sources), {Path(path.name)})

    @unittest.skipUnless(Path('lib/libvfm.so').exists() and os.name != 'nt', 'native library not available')
    def test_real_task_leaves_and_standalone_evaluation_template(self):
        from .evaluate_mc_selection import prepare_trial

        source = Path(__file__).parent
        with TemporaryDirectory() as folder:
            root = Path(folder)
            path = root / 'envmodel_config.tpl.json'
            shutil.copytree(source / 'master_templates', root / 'master_templates')
            central = json.loads((source / 'envmodel_config.tpl.json').read_text())
            shared = json.loads((root / 'master_templates/task_0-4.tpl.json').read_text())
            self.assertIn('#TEMPLATE', shared)
            self.assertNotIn('!#TEMPLATE', shared)
            for task in range(12):
                leaf = json.loads((root / f'master_templates/task_{task}.tpl.json').read_text())
                self.assertIn('!#TEMPLATE', leaf)
                self.assertNotIn('#TEMPLATE', leaf)
                self.assertFalse(any(key.startswith('!') for key in leaf['!#TEMPLATE']))
                central['#TEMPLATE']['!UCD_TASK'] = f'task_{task}.tpl.json'
                path.write_text(json.dumps(central))
                template = helper.load_morty_config(path)['#TEMPLATE']
                self.assertEqual(template['UCD_EXP_NUM'], task)
                if task <= 4:
                    self.assertEqual(template['LATERAL_LC_GRANULARITY'], 10)
                if task in (7, 10, 11):
                    settings = helper.load_visualization_settings(template)
                    self.assertEqual((settings['zoom_to_roads'], settings['screen_width'], settings['screen_height']),
                                     {7: (-1, 1500, 200), 10: (-1, 900, 900), 11: (4, 900, 900)}[task])
                    self.assertEqual(settings, helper.load_visualization_settings(
                        {key: value for key, value in template.items() if key != 'UCD_EXP_NUM'}))
            central['#TEMPLATE']['!UCD_TASK'] = 'task_4.tpl.json'
            path.write_text(json.dumps(central))
            config = helper.load_morty_config(path)
            trial = root / 'trial'
            prepare_trial(trial, config)
            standalone = helper.load_morty_config(trial / 'morty/envmodel_config.tpl.json')['#TEMPLATE']
            self.assertNotIn('UCD_TASK', standalone)
            self.assertEqual(standalone['UCD_EXP_NUM'], 4)
            self.assertEqual(standalone['LATERAL_LC_GRANULARITY'], 10)
            self.assertIn('UCD_TASK', config['#TEMPLATE'])

    def test_central_only_evaluation_snapshot_preserves_opt_out(self):
        from .evaluate_mc_selection import prepare_trial

        with TemporaryDirectory() as folder:
            root = Path(folder)
            config = {'#TEMPLATE': {'UCD': True, 'UCD_TASK': '', 'UCD_EXP_NUM': 4, 'NUMLANES': 2}}
            trial = root / 'trial'
            prepare_trial(trial, config)
            tasks = trial / 'morty/master_templates'
            tasks.mkdir()
            (tasks / 'task_4.tpl.json').write_text(json.dumps({'#TEMPLATE': {'NUMLANES': 8}}))
            standalone = helper.load_morty_config(trial / 'morty/envmodel_config.tpl.json')['#TEMPLATE']
            self.assertEqual(standalone['UCD_TASK'], '')
            self.assertEqual(standalone['NUMLANES'], 2)

    def test_explicit_task_inheritance_and_final_fields(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'envmodel_config.tpl.json'
            tasks = path.parent / 'master_templates'
            tasks.mkdir()
            central = {'#TEMPLATE': {'!UCD': True, '!UCD_TASK': 'task_4.tpl.json', 'VALUE': 1}}
            path.write_text(json.dumps(central))
            parent = tasks / 'task_0-4.tpl.json'
            leaf = tasks / 'task_4.tpl.json'
            parent.write_text(json.dumps({'EXTENDS': '', '#TEMPLATE': {'VALUE': 2, '!LOCKED': 3}}))
            leaf.write_text(json.dumps({'EXTENDS': parent.name, '#TEMPLATE': {'VALUE': 4, 'UCD_EXP_NUM': 4}}))
            self.assertEqual(helper.load_morty_config(path)['#TEMPLATE'],
                             {'UCD': True, 'UCD_TASK': leaf.name, 'VALUE': 4, 'LOCKED': 3, 'UCD_EXP_NUM': 4})
            leaf.write_text(json.dumps({'EXTENDS': parent.name, '#TEMPLATE': {'LOCKED': 3}}))
            with self.assertRaisesRegex(ValueError, 'final parameter.*LOCKED'):
                helper.load_morty_config(path)
            parent.write_text(json.dumps({'EXTENDS': leaf.name, '#TEMPLATE': {}}))
            with self.assertRaisesRegex(ValueError, 'cycle'):
                helper.load_morty_config(path)
            parent.write_text(json.dumps({'EXTENDS': 'missing.tpl.json', '#TEMPLATE': {}}))
            with self.assertRaises(FileNotFoundError):
                helper.load_morty_config(path)
            parent.write_text(json.dumps({'EXTENDS': '../outside.tpl.json', '#TEMPLATE': {}}))
            with self.assertRaisesRegex(ValueError, 'EXTENDS'):
                helper.load_morty_config(path)
            parent.write_text(json.dumps({'EXTENDS': 4, '#TEMPLATE': {}}))
            with self.assertRaisesRegex(ValueError, 'EXTENDS'):
                helper.load_morty_config(path)
            parent.write_text(json.dumps({'#TEMPLATE': {}}))
            leaf.write_text(json.dumps({'EXTENDS': parent.name, '#TEMPLATE': {'UCD_TASK': leaf.name}}))
            with self.assertRaisesRegex(ValueError, 'UCD_TASK'):
                helper.load_morty_config(path)
            self.assertEqual(json.loads(path.read_text()), central)
            for selector in ('../task_4.tpl.json', 4):
                path.write_text(json.dumps({'#TEMPLATE': {'UCD': True, 'UCD_TASK': selector}}))
                with self.subTest(selector=selector), self.assertRaisesRegex(ValueError, 'UCD_TASK'):
                    helper.load_morty_config(path)

    def test_final_task_fields_reject_unselected_descendants(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'envmodel_config.tpl.json'
            tasks = path.parent / 'master_templates'
            tasks.mkdir()
            central = {'#TEMPLATE': {'UCD': True, 'UCD_TASK': 'task_7.tpl.json'}}
            path.write_text(json.dumps(central))
            (tasks / 'task_7.tpl.json').write_text(json.dumps({'#TEMPLATE': {}}))
            (tasks / 'base.tpl.json').write_text(json.dumps({'#TEMPLATE': {'!LOCKED': 30}}))
            (tasks / 'middle.tpl.json').write_text(json.dumps({'EXTENDS': 'base.tpl.json', '#TEMPLATE': {}}))
            leaf = tasks / 'leaf.tpl.json'
            for key in ('LOCKED', '!LOCKED'):
                leaf.write_text(json.dumps({'EXTENDS': 'middle.tpl.json', '#TEMPLATE': {key: 30}}))
                with self.subTest(key=key), self.assertRaisesRegex(
                        ValueError, r'leaf\.tpl\.json.*final parameter.*LOCKED.*base\.tpl\.json'):
                    helper.load_morty_config(path)
            central['#TEMPLATE']['UCD_TASK'] = ''
            path.write_text(json.dumps(central))
            self.assertEqual(helper.load_morty_config(path)['#TEMPLATE']['UCD_TASK'], '')

    @unittest.skipUnless(Path('lib/libvfm.so').exists() and os.name != 'nt', 'native library not available')
    def test_final_formula_variables_reject_semantic_changes(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'envmodel_config.tpl.json'
            tasks = path.parent / 'master_templates'
            tasks.mkdir()
            central = {'#TEMPLATE': {
                'UCD': True, 'UCD_TASK': 'task_7.tpl.json', '!#001': '@f(nan) { 0/0 }',
                '!#004': '@f(range, x, a, b) { x = array(b - a + 2); @i = get(x); '
                         'while(i - get(x) < b - a + 1) { i = a + i - get(x); @i = i + 1 }; i = nan() }',
                '!#017': 'range(@maxaccel, 3, 3);', '#023': 'range(@vehlen, 6, 9);'}}
            path.write_text(json.dumps(central))
            (tasks / 'task_7.tpl.json').write_text(json.dumps({'#TEMPLATE': {}}))
            (tasks / 'base.tpl.json').write_text(json.dumps({'#TEMPLATE': {
                '#023': 'range(@vehlen, 7, 7);', '!#030': 'range(@locked, 1, 1);'}}))
            leaf = tasks / 'leaf.tpl.json'
            for formulas, error in (({'#117': 'range(@maxaccel, 3, 4);'},
                                     r'leaf\.tpl\.json changes final formula variable\(s\) maxaccel: \[3\] -> \[3, 4\] '
                                     r'\(declared in .*envmodel_config\.tpl\.json\)'),
                                    ({'#117': 'range(@locked, 1, 2);'}, r'locked: \[1\] -> \[1, 2\].*base\.tpl\.json'),
                                    ({'#117': '@f(range, x, a, b) { 0 }'},
                                     r'cannot redefine final function\(s\) range declared in .*envmodel_config'),
                                    ({'#010': 'range(@maxaccel, 3, 4);'}, None),
                                    ({'#117': 'range(@maxaccel, 3, 3); range(@vehlen, 8, 8);'}, None)):
                leaf.write_text(json.dumps({'EXTENDS': 'base.tpl.json', '#TEMPLATE': formulas}))
                with self.subTest(formulas=formulas):
                    if error is None:
                        self.assertEqual(helper.load_morty_config(path)['#TEMPLATE']['UCD_TASK'], 'task_7.tpl.json')
                    else:
                        with self.assertRaisesRegex(ValueError, error):
                            helper.load_morty_config(path)
            leaf.write_text(json.dumps({'EXTENDS': 'base.tpl.json', '#TEMPLATE': {'#117': 'range(@maxaccel, 3, 4);'}}))
            central['#TEMPLATE']['UCD_TASK'] = ''
            path.write_text(json.dumps(central))
            self.assertEqual(helper.load_morty_config(path)['#TEMPLATE']['UCD_TASK'], '')

    def test_final_task_template_rejects_unselected_children(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'envmodel_config.tpl.json'
            tasks = path.parent / 'master_templates'
            tasks.mkdir()
            path.write_text(json.dumps({'#TEMPLATE': {'UCD': True, 'UCD_TASK': 'task_0.tpl.json'}}))
            (tasks / 'task_0.tpl.json').write_text(json.dumps({'!#TEMPLATE': {'UCD_EXP_NUM': 0}}))
            (tasks / 'task_1.tpl.json').write_text(json.dumps({'!#TEMPLATE': {'UCD_EXP_NUM': 1}}))
            self.assertEqual(helper.load_morty_config(path)['#TEMPLATE']['UCD_EXP_NUM'], 0)
            (tasks / 'task_2.tpl.json').write_text(json.dumps({
                'EXTENDS': 'task_1.tpl.json', '#TEMPLATE': {'UCD_EXP_NUM': 2}}))
            with self.assertRaisesRegex(ValueError, r'task_2\.tpl\.json.*final.*task_1\.tpl\.json'):
                helper.load_morty_config(path)
            (tasks / 'task_2.tpl.json').unlink()
            custom = tasks / 'custom.tpl.json'
            custom.write_text(json.dumps({'EXTENDS': 'task_1.tpl.json', '#TEMPLATE': {}}))
            with self.assertRaisesRegex(ValueError, r'custom\.tpl\.json.*final.*task_1\.tpl\.json'):
                helper.load_morty_config(path)
            custom.unlink()
            path.write_text(json.dumps({'!#TEMPLATE': {'UCD': True, 'UCD_TASK': 'task_0.tpl.json'}}))
            with self.assertRaisesRegex(ValueError, r'task_0\.tpl\.json.*final.*envmodel_config'):
                helper.load_morty_config(path)
            path.write_text(json.dumps({'!#TEMPLATE': {'UCD': True, 'UCD_TASK': '', 'UCD_EXP_NUM': 0}}))
            self.assertEqual(helper.load_morty_config(path)['#TEMPLATE']['UCD_EXP_NUM'], 0)
            path.write_text(json.dumps({'#TEMPLATE': {'UCD': True}, '!#TEMPLATE': {'UCD': True}}))
            with self.assertRaisesRegex(ValueError, 'duplicate #TEMPLATE'):
                helper.load_morty_config(path)
            path.write_text(json.dumps({'#TEMPLATE': {'UCD': True, 'UCD_TASK': 'task_0.tpl.json'}}))
            (tasks / 'task_0.tpl.json').write_text(json.dumps({'#TEMPLATE': {}, '!#TEMPLATE': {}}))
            with self.assertRaisesRegex(ValueError, 'duplicate #TEMPLATE'):
                helper.load_morty_config(path)

    def test_task_config_overlays_are_optional_and_do_not_modify_sources(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'envmodel_config.tpl.json'
            central = {'#TEMPLATE': {'UCD_EXP_NUM': 11, 'BMC_CNT': 30,
                                     'UCD_START_SEED': 115, 'FIXED_SECTION_IDs': '@(0)@'}}
            path.write_text(json.dumps(central))
            self.assertEqual(helper.load_morty_config(path), central)
            tasks = path.parent / 'master_templates'
            tasks.mkdir()
            task_path = tasks / 'task_11.tpl.json'
            overrides = {'#TEMPLATE': {'BMC_CNT': 50, 'FIXED_SECTION_IDs': '@(0)@@(1)@',
                                       'UCD_VISU_SCREEN_WIDTH': 700}}
            task_path.write_text(json.dumps(overrides))
            config = helper.load_morty_config(path)
            self.assertEqual(config['#TEMPLATE'], dict(central['#TEMPLATE'], **overrides['#TEMPLATE']))
            self.assertEqual(json.loads(path.read_text()), central)
            self.assertEqual(json.loads(task_path.read_text()), overrides)
            for bad in ({}, {'#TEMPLATE': []}, {'#TEMPLATE': {'UCD_EXP_NUM': 7}},
                        {'#TEMPLATE': {'UCD_EXP_NUM': True}}):
                task_path.write_text(json.dumps(bad))
                with self.subTest(bad=bad), self.assertRaises(ValueError):
                    helper.load_morty_config(path)
            task_path.write_text('{invalid')
            with self.assertRaises(ValueError):
                helper.load_morty_config(path)
            for task in (None, -1, True, '11', 11.5):
                path.write_text(json.dumps({'#TEMPLATE': {'UCD_EXP_NUM': task}}))
                with self.subTest(task=task), self.assertRaisesRegex(ValueError, 'UCD_EXP_NUM'):
                    helper.load_morty_config(path)

    def test_task_config_ranges_and_exact_precedence(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'envmodel_config.tpl.json'
            tasks = path.parent / 'master_templates'
            tasks.mkdir()
            shared = {'#TEMPLATE': {'BMC_CNT': 100}}
            range_path = tasks / 'task_0-4.tpl.json'
            range_path.write_text(json.dumps(shared))
            for task in range(6):
                central = {'#TEMPLATE': {'UCD_EXP_NUM': task, 'BMC_CNT': 30}}
                path.write_text(json.dumps(central))
                config = helper.load_morty_config(path)['#TEMPLATE']
                self.assertEqual(config['UCD_EXP_NUM'], task)
                self.assertEqual(config['BMC_CNT'], 100 if task <= 4 else 30)
                self.assertEqual(json.loads(path.read_text()), central)
            path.write_text(json.dumps({'#TEMPLATE': {'UCD_EXP_NUM': 2, 'BMC_CNT': 30}}))
            overlap = tasks / 'task_2-6.tpl.json'
            overlap.write_text(json.dumps({'#TEMPLATE': {'BMC_CNT': 200}}))
            with self.assertRaisesRegex(ValueError, 'Overlapping'):
                helper.load_morty_config(path)
            exact = tasks / 'task_2.tpl.json'
            exact.write_text(json.dumps({'#TEMPLATE': {'NUMLANES': 8}}))
            self.assertEqual(helper.load_morty_config(path)['#TEMPLATE'],
                             {'UCD_EXP_NUM': 2, 'BMC_CNT': 30, 'NUMLANES': 8})
            exact.unlink()
            overlap.unlink()
            range_path.write_text(json.dumps({'#TEMPLATE': {'UCD_EXP_NUM': 4}}))
            with self.assertRaisesRegex(ValueError, 'cannot change UCD_EXP_NUM'):
                helper.load_morty_config(path)
            range_path.unlink()
            (tasks / 'task_4-0.tpl.json').write_text(json.dumps(shared))
            with self.assertRaisesRegex(ValueError, 'reversed'):
                helper.load_morty_config(path)

    def test_ucd_final_parameters_are_normalized_and_protected(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'envmodel_config.tpl.json'
            central = {'#TEMPLATE': {'!UCD': True, '!UCD_EXP_NUM': 2,
                                     '!BMC_CNT': 30, 'NUMLANES': 2, 'TEXT': '!literal'}}
            path.write_text(json.dumps(central))
            expected = {'UCD': True, 'UCD_EXP_NUM': 2, 'BMC_CNT': 30,
                        'NUMLANES': 2, 'TEXT': '!literal'}
            self.assertEqual(helper.load_morty_config(path)['#TEMPLATE'], expected)
            tasks = path.parent / 'master_templates'
            tasks.mkdir()
            task_path = tasks / 'task_0-4.tpl.json'
            task_path.write_text(json.dumps({'#TEMPLATE': {'NUMLANES': 4, '!EXTRA': 7}}))
            self.assertEqual(helper.load_morty_config(path)['#TEMPLATE'], dict(expected, NUMLANES=4, EXTRA=7))
            for override in ({'BMC_CNT': 50}, {'BMC_CNT': 30}, {'!BMC_CNT': 50},
                             {'UCD_EXP_NUM': 2}, {'UCD': False}):
                task_path.write_text(json.dumps({'#TEMPLATE': override}))
                with self.subTest(override=override), self.assertRaisesRegex(ValueError, 'final parameter'):
                    helper.load_morty_config(path)
            exact = tasks / 'task_2.tpl.json'
            exact.write_text(json.dumps({'#TEMPLATE': {'NUMLANES': 8}}))
            with self.assertRaisesRegex(ValueError, r'task_0-4\.tpl\.json cannot override final parameter\(s\) UCD '):
                helper.load_morty_config(path)
            task_path.write_text(json.dumps({'#TEMPLATE': {'NUMLANES': 4}}))
            self.assertEqual(helper.load_morty_config(path)['#TEMPLATE'], dict(expected, NUMLANES=8))
            exact.write_text(json.dumps({'#TEMPLATE': {'BMC_CNT': 50}}))
            with self.assertRaisesRegex(ValueError, 'BMC_CNT'):
                helper.load_morty_config(path)
            self.assertEqual(json.loads(path.read_text()), central)
            for fields in ({'!BMC_CNT': 30, 'BMC_CNT': 30}, {'!': 1}, {'!!BMC_CNT': 30}):
                path.write_text(json.dumps({'#TEMPLATE': {'UCD': True, **fields}}))
                with self.subTest(fields=fields), self.assertRaises(ValueError):
                    helper.load_morty_config(path)
            path.write_text(json.dumps({'#TEMPLATE': {'UCD': False, '!BMC_CNT': 30}}))
            self.assertEqual(helper.load_morty_config(path)['#TEMPLATE'], {'UCD': False, '!BMC_CNT': 30})
            path.write_text(json.dumps({'#TEMPLATE': {'UCD': True, '!BMC_CNT': 30}}))
            with self.assertRaisesRegex(ValueError, r'task_2\.tpl\.json cannot override'):
                helper.load_morty_config(path)
            exact.unlink()
            self.assertEqual(helper.load_morty_config(path)['#TEMPLATE'], {'UCD': True, 'BMC_CNT': 30})

    def test_stitching_uses_task_priorities(self):
        from . import stitch_gifs, stitch_pngs

        with TemporaryDirectory() as folder:
            path = Path(folder) / 'envmodel_config.tpl.json'
            path.write_text(json.dumps({'#TEMPLATE': {'UCD_EXP_NUM': 10, 'UCD_CONFIG_PRIOS': 'central;'}}))
            tasks = path.parent / 'master_templates'
            tasks.mkdir()
            (tasks / 'task_10.tpl.json').write_text(json.dumps({'#TEMPLATE': {'UCD_CONFIG_PRIOS': 'task;other;'}}))
            for module in (stitch_gifs, stitch_pngs):
                with patch.object(module, '_TPL_JSON', path):
                    self.assertEqual(module.load_config_prios_from_template(), ['task', 'other'])

    @unittest.skipUnless(Path('lib/libvfm.so').exists() and os.name != 'nt', 'native library not available')
    def test_addons_expand_per_configuration_during_input_preparation(self):
        import ctypes

        library = ctypes.CDLL(str(Path('lib/libvfm.so').resolve()))
        library.expandScript.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t]
        library.expandScript.restype = ctypes.c_char_p
        library.setMortyLiveMode.argtypes = [ctypes.c_bool]
        library.setMortyLiveMode(True)
        previous_directory = os.getcwd()
        try:
            with TemporaryDirectory() as folder:
                os.chdir(folder)
                Path('morty').mkdir()
                Path('morty/master_templates').mkdir()
                template = {'UCD': True, 'UCD_TASK': 'task_custom.tpl.json',
                            '_GENERATED_PATH': './exp', '_ENVMODEL_PATH': './templates',
                            'UCD_CONFIG_PRIOS': '_config_a;_config_b', 'UCD_EXP_NUM': 4}
                Path('morty/envmodel_config.tpl.json').write_text(json.dumps({'#TEMPLATE': template}))
                task_path = Path('morty/master_templates/task_custom.tpl.json')
                task_path.write_text(json.dumps({'#TEMPLATE': {
                    'UCD_ADDONS': 'INVAR x > @{UCD_JUNCTION_MIN_SPEED}@.eval[0];\n'
                                  'INVAR y = @{EXAMPLE_VALUE * 2}@.eval[0];\n'}}))
                Path('morty/envmodel_config.json').write_text(json.dumps({
                    '_config_a': {'EXAMPLE_VALUE': 0, 'UCD_JUNCTION_MIN_SPEED': 0},
                    '_config_b': {'EXAMPLE_VALUE': 3, 'UCD_JUNCTION_MIN_SPEED': 4},
                }))
                for name in ['a', 'b']:
                    package = Path('exp_config_' + name)
                    package.mkdir()
                    (package / 'scaling_info.txt').write_text(
                        '-- TIMESCALING((((1))))GNILACSEMIT\n'
                        '-- DISTANCESCALING((((1))))GNILACSECNATSID\n'
                        '-- GEOMETRYSCALING((((1))))GNILACSYRTEMOEG\n')
                    (package / 'main.smv').write_text(
                        '--SPEC-STUFF\n--ADDONS\n'
                        '-- UCD addons --\nINVAR stale = 1;\n-- EO UCD addons --\n'
                        '--EO-ADDONS\nINVARSPEC TRUE;\n--EO-SPEC-STUFF\n')
                buffer = ctypes.create_string_buffer(1000)
                script = b'@{0,1,1,1,0,0;}@.prepareInputForMortyUCD[0,2,2,AUTO]'
                for _ in range(2):
                    library.expandScript(script, buffer, ctypes.sizeof(buffer))
                    for name, speed, example in [('a', 0, 0), ('b', 4, 6)]:
                        main = Path('exp_config_' + name, 'main.smv').read_text()
                        self.assertIn(f'INVAR x > {speed};', main)
                        self.assertIn(f'INVAR y = {example};', main)
                        self.assertNotIn('INVAR stale', main)
                        self.assertNotIn('@{', main)
                        self.assertEqual(main.count('-- INIT CONSTRAINTS'), 1)
                for values in ({'UCD_ADDONS': ''}, {}):
                    task_path.write_text(json.dumps({'#TEMPLATE': values}))
                    library.expandScript(script, buffer, ctypes.sizeof(buffer))
                    for name in ('a', 'b'):
                        main = Path('exp_config_' + name, 'main.smv').read_text()
                        self.assertNotIn('INVAR x >', main)
                        self.assertNotIn('INVAR y =', main)
                        self.assertEqual(main.count('-- UCD addons --'), 1)
        finally:
            os.chdir(previous_directory)
            library.setMortyLiveMode(False)

    @unittest.skipUnless(Path('lib/libvfm.so').exists() and os.name != 'nt', 'native library not available')
    def test_task_addons_expand_and_replace_cached_constraints(self):
        import ctypes

        task_addons = {task: json.loads(Path(f'morty/master_templates/task_{task}.tpl.json').read_text())
                       ['!#TEMPLATE']['UCD_ADDONS'] for task in range(7, 12)}
        library = ctypes.CDLL(str(Path('lib/libvfm.so').resolve()))
        library.expandScript.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t]
        library.expandScript.restype = ctypes.c_char_p
        library.setMortyLiveMode.argtypes = [ctypes.c_bool]
        library.setMortyLiveMode(True)
        previous_directory = os.getcwd()
        try:
            with TemporaryDirectory() as folder:
                os.chdir(folder)
                Path('morty').mkdir()
                package = Path('exp_config_a')
                package.mkdir()
                (package / 'scaling_info.txt').write_text(
                    '-- TIMESCALING((((2))))GNILACSEMIT\n'
                    '-- DISTANCESCALING((((4))))GNILACSECNATSID\n'
                    '-- GEOMETRYSCALING((((1))))GNILACSYRTEMOEG\n')
                generated = {'NONEGOS': 4, 'DISTANCESCALING': 4000, 'TIMESCALING': 2000,
                             'UCD_JUNCTION_MIN_SPEED': 3}
                Path('morty/envmodel_config.json').write_text(json.dumps({'_config_a': generated}))
                script = (b'@{0,10,0,1,0,0;0,20,0,1,0,0;0,30,0,0,0,0;0,40,0,0,0,0;}'
                          b'@.prepareInputForMortyUCD[0,2,2,AUTO]')
                for task, addons in task_addons.items():
                    with self.subTest(task=task):
                        template = {'UCD': True, 'UCD_TASK': '', 'UCD_EXP_NUM': task,
                                    '_GENERATED_PATH': './exp', '_ENVMODEL_PATH': './templates',
                                    'UCD_CONFIG_PRIOS': '_config_a;', 'UCD_ADDONS': addons}
                        Path('morty/envmodel_config.tpl.json').write_text(json.dumps({'#TEMPLATE': template}))
                        (package / 'main.smv').write_text(
                            '-- TASK7 INPUT CONSTANTS\n-- EO TASK7 INPUT CONSTANTS\n'
                            '--SPEC-STUFF\n--ADDONS\n-- UCD addons --\nINVAR stale = 1;\n'
                            '-- EO UCD addons --\n--EO-ADDONS\nINVARSPEC TRUE;\n--EO-SPEC-STUFF\n')
                        buffer = ctypes.create_string_buffer(1000)
                        library.expandScript(script, buffer, ctypes.sizeof(buffer))
                        main = (package / 'main.smv').read_text()
                        self.assertNotIn('INVAR stale', main)
                        self.assertNotIn('@{', main)
                        self.assertEqual(main.count('-- UCD addons --'), 1)
                        if task == 7:
                            self.assertIn('TRANS (((env.veh___619___.abs_pos', main)
                            for index in (2, 3):
                                self.assertIn(f'INVAR env.veh___6{index}9___.v = 0;', main)
                                self.assertIn(f'#define VFM_TASK7_PARKED_POS_{index}', main)
                            self.assertNotIn('INVAR env.veh___619___.v = 0;', main)
                        elif task == 8:
                            self.assertIn('INVAR env.veh___609___.v >= 20;', main)
                            for index in (1, 2, 3):
                                self.assertIn(f'INVAR env.veh___6{index}9___.v = 0;', main)
                        elif task == 9:
                            for index, position in enumerate((0, 1000, 1140, 1240, 1360)):
                                self.assertRegex(main, rf'INIT env\.section_0_segment_{index}_pos_begin = {position}(?:\.0+)?;')
                        elif task == 10:
                            self.assertIn('INIT env.section_1.source.x = 165;', main)
                            self.assertIn('INIT env.outgoing_connection_0_of_section_0 = 1;', main)
                            for index in range(4):
                                self.assertIn(f'INVAR env.cnt > 3 -> !env.veh___6{index}9___.lane_b0;', main)
                        else:
                            for index in range(4):
                                self.assertIn(f'INVAR env.veh___6{index}9___.v >= 3;', main)
                            self.assertNotIn('is_traversing_from_sec_', main)
        finally:
            os.chdir(previous_directory)
            library.setMortyLiveMode(False)

    @unittest.skipUnless(Path('lib/libvfm.so').exists() and os.name != 'nt', 'native library not available')
    def test_generated_and_cached_models_contain_current_addons(self):
        import sys
        from .evaluate_mc_selection import prepare_trial

        root = Path(__file__).resolve().parent.parent
        config = helper.load_morty_config(root / 'morty/envmodel_config.tpl.json')
        template = config['#TEMPLATE']
        template.update({'UCD_TASK': '', '#023': 'range(@vehlen, 9, 9);',
                         '#024': 'range(@vehwidth, 9, 9);', 'UCD_CONFIG_PRIOS': '_config;',
                         'UCD_MC_SELECTION': 'priority', 'UCD_SUCCESS_CONDITION': 'false'})
        with TemporaryDirectory() as folder:
            trial = Path(folder) / 'trial'
            prepare_trial(trial, config)
            path = trial / 'morty/envmodel_config.tpl.json'
            isolated = json.loads(path.read_text())
            for value in (7, 8):
                isolated['#TEMPLATE']['UCD_ADDONS'] = f'INVAR env.veh___609___.v >= {value};'
                path.write_text(json.dumps(isolated))
                result = subprocess.run([sys.executable, '-m', 'morty.morty', '--headless', '--press', '-n', '0'],
                                        cwd=trial, env=dict(os.environ, PYTHONPATH=str(root)),
                                        capture_output=True, text=True, timeout=120)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                if value == 8:
                    self.assertIn('Using cached EnvModel', result.stdout + result.stderr)
                main = (trial / 'generated_config/main.smv').read_text()
                self.assertIn(f'INVAR env.veh___609___.v >= {value};', main)
                self.assertEqual(main.count('-- UCD addons --'), 1)
                if value == 8:
                    self.assertNotIn('INVAR env.veh___609___.v >= 7;', main)

    def test_recorded_cycle_frame_uses_post_recycling_state(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        function = next(node for node in module.body if isinstance(node, ast.FunctionDef)
                        and node.name == '_update_recorded_cycle_frame')
        namespace = {}
        exec(compile(ast.Module(body=[function], type_ignores=[]), '<recorded cycle>', 'exec'), namespace)
        update = namespace['_update_recorded_cycle_frame']
        for legacy in [False, True]:
            with self.subTest(legacy=legacy):
                frames = ['intermediate', 'before recycling']
                renderer = SimpleNamespace(render=Mock(return_value='after recycling'))
                env = SimpleNamespace(recording=True, env=renderer,
                                      recorded_frames=2 if legacy else frames,
                                      video_recorder=SimpleNamespace(recorded_frames=frames))
                update(env)
                self.assertEqual(frames, ['intermediate', 'after recycling'])
                renderer.render.assert_called_once()
                env.recording = False
                update(env)
                renderer.render.assert_called_once()

    def test_recorded_cycle_frame_updates_real_video_buffer(self):
        import gymnasium
        import imageio.v2 as imageio
        import numpy as np
        from gymnasium.wrappers import RecordVideo

        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        functions = [node for node in module.body if isinstance(node, ast.FunctionDef)
                     and node.name in ('_start_recording', '_stop_recording', '_update_recorded_cycle_frame')]
        namespace = {'RecordVideo': RecordVideo}
        exec(compile(ast.Module(body=functions, type_ignores=[]), '<recording>', 'exec'), namespace)

        class FrameEnv(gymnasium.Env):
            metadata = {'render_fps': 2}
            render_mode = 'rgb_array'

            def __init__(self):
                self.value = 0

            def render(self):
                return np.full((16, 16, 3), self.value, dtype=np.uint8)

        with TemporaryDirectory() as folder:
            base = FrameEnv()
            env = RecordVideo(base, video_folder=folder, episode_trigger=lambda episode: True)
            try:
                namespace['_start_recording'](env, 'cycle')
                frames = env.recorded_frames if isinstance(env.recorded_frames, list) else env.video_recorder.recorded_frames
                self.assertEqual(len(frames), 1)
                base.value = 127
                namespace['_update_recorded_cycle_frame'](env)
                self.assertEqual(len(frames), 1)
                np.testing.assert_array_equal(frames[0], np.full((16, 16, 3), 127, dtype=np.uint8))
            finally:
                namespace['_stop_recording'](env)
                env.close()
            video = next(Path(folder).glob('*.mp4'))
            reader = imageio.get_reader(str(video))
            try:
                self.assertAlmostEqual(float(np.mean(reader.get_data(0))), 127, delta=3)
            finally:
                reader.close()

    def test_video_recording_preserves_twenty_cycle_simulation(self):
        import gymnasium
        import highway_env
        import numpy as np
        from gymnasium.wrappers import RecordVideo

        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        functions = [node for node in module.body if isinstance(node, ast.FunctionDef)
                     and node.name in ('_start_recording', '_stop_recording', '_update_recorded_cycle_frame')]
        namespace = {'RecordVideo': RecordVideo}
        exec(compile(ast.Module(body=functions, type_ignores=[]), '<recording>', 'exec'), namespace)
        config = {
            'controlled_vehicles': 2, 'vehicles_count': 0, 'lanes_count': 2,
            'simulation_frequency': 60, 'policy_frequency': 2,
            'screen_width': 160, 'screen_height': 100, 'real_time_rendering': False,
            'offscreen_rendering': True,
            'action': {'type': 'MultiAgentAction', 'action_config': {'type': 'ContinuousAction'}},
        }
        with TemporaryDirectory() as folder, patch.dict('os.environ', {'SDL_VIDEODRIVER': 'dummy'}):
            plain = gymnasium.make('highway-v0', render_mode=None, config=config)
            visual = gymnasium.make('highway-v0', render_mode='rgb_array', config=config)
            plain.reset(seed=12010)
            visual.reset(seed=12010)
            visual.render()
            visual.unwrapped.viewer.enabled = True
            recording = RecordVideo(visual, video_folder=folder, episode_trigger=lambda episode: True)
            recording.unwrapped.set_record_video_wrapper(recording)
            try:
                namespace['_start_recording'](recording, 'cycle')
                for cycle in range(20):
                    action = ([0.05, 0.02], [-0.05, -0.02])
                    plain.step(action)
                    recording.step(action)
                    if cycle in (0, 5, 10, 15):
                        for env in (plain, recording):
                            env.unwrapped.controlled_vehicles[0].position[0] += 5
                    namespace['_update_recorded_cycle_frame'](recording)
                    for expected, actual in zip(plain.unwrapped.controlled_vehicles,
                                                recording.unwrapped.controlled_vehicles):
                        np.testing.assert_array_equal(expected.position, actual.position)
                        self.assertEqual(expected.speed, actual.speed)
                        self.assertEqual(expected.heading, actual.heading)
                frames = (recording.recorded_frames if isinstance(recording.recorded_frames, list)
                          else recording.video_recorder.recorded_frames)
                np.testing.assert_array_equal(frames[-1], visual.render())
            finally:
                namespace['_stop_recording'](recording)
                recording.close()
                plain.close()

    def test_junction_recycling_uses_model_scale_and_avoids_occupied_spawn(self):
        import numpy as np
        from highway_env.vehicle.kinematics import Vehicle

        frames = {0: (0, 0, 0), 1: (0, 108, 0),
                  2: (np.pi / 2, 104, -104), 3: (np.pi / 2, 104, 4)}
        lengths = {0: 100, 2: 100}
        car = Vehicle(None, [111.0, 0.0])
        blocker = Vehicle(None, [80.0, 0.0])
        self.assertEqual(helper.recycle_junction_vehicles([car, blocker], frames, lengths, 2, 4), [0])
        # The preferred spot 80 overlaps the blocker's 5 m clearance circle (radius sum ~12.2 m).
        np.testing.assert_allclose(car.position, [67, 0], atol=1e-8)
        car.position[:] = [111, 0]
        blocker.position[:] = [30, 0]
        self.assertEqual(helper.recycle_junction_vehicles([car, blocker], frames, lengths, 2, 4), [0])
        np.testing.assert_allclose(car.position, [80, 0], atol=1e-8)
        car.position[:] = [110, 0]
        self.assertEqual(helper.recycle_junction_vehicles([car, blocker], frames, lengths, 2, 4), [])

    def test_junction_recycling_handles_both_routes(self):
        import numpy as np
        from highway_env.vehicle.kinematics import Vehicle

        frames = {0: (0, 0, 0), 1: (0, 108, 0),
                  2: (np.pi / 2, 104, -104), 3: (np.pi / 2, 104, 4)}
        lengths = helper.fixed_section_lengths({"FIXED_SECTION_IDs": "@(0)@@(2)@",
                             "FIXED_SECTION_LENGTHs": "@(100)@@(90)@"})
        west = Vehicle(None, [112.0, 4.0])
        north = Vehicle(None, helper.frame_to_world(frames[3], 3, 0, 2), heading=np.pi / 2)
        self.assertEqual(helper.recycle_junction_vehicles([west, north], frames, lengths, 2, 4), [0, 1])
        np.testing.assert_allclose(west.position, [80, 4], atol=1e-8)
        np.testing.assert_allclose(north.position, helper.frame_to_world(frames[2], 70, 0, 2), atol=1e-8)

        west.position[:] = [112, 4]
        west.heading = np.pi
        west.speed = -3
        self.assertEqual(helper.recycle_junction_vehicles([west], frames, lengths, 2, 4), [0])
        self.assertEqual(west.heading, 0)
        self.assertEqual(west.speed, 3)

    def test_junction_recycling_short_source_starts_at_zero(self):
        import numpy as np
        from highway_env.vehicle.kinematics import Vehicle

        frames = {0: (0, 0, 0), 1: (0, 108, 0)}
        car = Vehicle(None, [112.0, 0.0])
        self.assertEqual(helper.recycle_junction_vehicles([car], frames, {0: 10}, 2, 4), [0])
        np.testing.assert_allclose(car.position, [0, 0], atol=1e-8)

        car.position[:] = [112, 0]
        blocker = Vehicle(None, [0.0, 0.0])
        frames[2] = (np.pi / 2, 104, -104)
        frames[3] = (np.pi / 2, 104, 4)
        self.assertEqual(helper.recycle_junction_vehicles([car, blocker], frames, {0: 10, 2: 10}, 2, 4), [])
        np.testing.assert_allclose(car.position, [112, 0], atol=1e-8)

    def test_junction_recycling_avoids_crowded_preferred_position(self):
        import numpy as np
        from highway_env import utils
        from highway_env.vehicle.kinematics import Vehicle

        frames = {0: (0, 0, 0), 1: (0, 118, 0),
                  2: (np.pi / 2, 109, -109), 3: (np.pi / 2, 109, 9)}
        states = [(0, 132, 4), (2, 172, 4), (0, 341, 6), (2, 244, 2),
                  (1, 44, 6), (2, 391, 0), (1, 85, 0), (3, 127, 4)]
        vehicles = [Vehicle(None, helper.frame_to_world(frames[section], pos / 4, lat, 4),
                    heading=frames[section][0]) for section, pos, lat in states]
        recycled = helper.recycle_junction_vehicles(vehicles, frames, {0: 100, 2: 100}, 4, 4)
        self.assertIn(7, recycled)
        long_pos, lat_pos = helper.world_to_frame(frames[2], *vehicles[7].position, 4)
        self.assertEqual(long_pos, 80)
        self.assertAlmostEqual(lat_pos, 4)
        self.assertFalse(any(utils.are_polygons_intersecting(vehicles[7].polygon(), other.polygon(),
                                     np.zeros(2), np.zeros(2))[0]
                     for other in vehicles[:7]))

    def test_junction_recycling_keeps_safety_margin_to_other_vehicles(self):
        import numpy as np
        from highway_env.vehicle.kinematics import Vehicle

        frames = {0: (0, 0, 0), 1: (0, 108, 0)}
        car = Vehicle(None, [112, 0])
        other = Vehicle(None, [80, 4])
        self.assertEqual(helper.recycle_junction_vehicles([car], frames, {0: 100}, 2, 4,
                                                          collision_vehicles=[car, other]), [0])
        # Default 5 m clearance: the centers must be more than ~12.2 m apart, i.e. x < 80 - 11.5.
        np.testing.assert_allclose(car.position, [68, 0], atol=1e-8)

    def test_junction_runs_start_as_one_recycled_wave(self):
        import numpy as np
        from highway_env.vehicle.kinematics import Vehicle

        frames = helper.fixed_section_frames({
            'FIXED_SECTION_IDs': '@(0)@@(1)@@(2)@@(3)@', 'FIXED_SECTION_SOURCE_Xs': '@(0)@@(130)@@(115)@@(115)@',
            'FIXED_SECTION_SOURCE_Ys': '@(0)@@(0)@@(-115)@@(15)@', 'FIXED_SECTION_ANGLEs': '@(0)@@(0)@@(90)@@(90)@'})
        lengths = {section: 100.0 for section in frames}
        lanes = [0, 4, 4, 8, 0, 4]
        vehicles = [Vehicle(None, [0.0, 0.0]) for _ in lanes]
        spawn = {'speed_range': (10, 15), 'rng': np.random.default_rng(0), 'reaction_time': 0.5, 'clearance': 1.0}
        self.assertTrue(helper.place_junction_wave(vehicles, frames, lengths, 4, 4, lanes, **spawn))
        for index, (vehicle, lane) in enumerate(zip(vehicles, lanes)):
            source = frames[helper.junction_route(index)[0]]
            long_pos, lat_pos = helper.world_to_frame(source, *vehicle.position, 4)
            latest_stop = 95 - vehicle.speed ** 2 / 6
            self.assertAlmostEqual(lat_pos, lane)
            self.assertEqual(vehicle.heading, source[0])
            self.assertTrue(10 <= vehicle.speed <= 15)
            self.assertTrue(0 <= long_pos <= latest_stop + 1e-9)
            if index < 2:  # The first vehicle of each route is as close to the junction as possible.
                self.assertAlmostEqual(long_pos, min(80, latest_stop))

        placed = [vehicle.position.copy() for vehicle in vehicles]
        self.assertFalse(helper.place_junction_wave(vehicles, frames, {**lengths, 0: 10.0, 2: 10.0}, 4, 4, lanes,
                                                    **spawn))
        for vehicle, position in zip(vehicles, placed):
            np.testing.assert_array_equal(vehicle.position, position)

    def test_junction_recycling_spawn_margins_are_configurable(self):
        from highway_env.vehicle.kinematics import Vehicle

        frames = {0: (0, 0, 0), 1: (0, 108, 0)}

        def spawn(other, **margins):
            car = Vehicle(None, [112, 0], speed=10)
            self.assertEqual(helper.recycle_junction_vehicles([car], frames, {0: 100}, 2, 4,
                                                              collision_vehicles=[car, other], **margins), [0])
            return car.position[0]

        # Spawning starts at 78.33 m, where a 10 m/s car can still stop 5 m before the junction.
        # Neighboring lane: boxes enlarged by 5 m need 12.2 m between centers, by 1 m 6.7 m.
        self.assertAlmostEqual(spawn(Vehicle(None, [80, 4])), 100 / 3 + 35)
        self.assertAlmostEqual(spawn(Vehicle(None, [80, 4]), clearance=1), 100 / 3 + 41)
        # Same lane, equal speed: bumper gap of 10 m/s times the reaction time.
        self.assertAlmostEqual(spawn(Vehicle(None, [85, 0], speed=10), clearance=1), 100 / 3 + 36)
        self.assertAlmostEqual(spawn(Vehicle(None, [85, 0], speed=10), clearance=1, reaction_time=0.5),
                               100 / 3 + 41)

    def test_junction_recycling_configurable_position_and_junction_margin(self):
        from highway_env.vehicle.kinematics import Vehicle

        frames = {0: (0, 0, 0), 1: (0, 108, 0)}
        car = Vehicle(None, [112, 0], speed=0)
        self.assertEqual(helper.recycle_junction_vehicles([car], frames, {0: 100}, 2, 4,
                                                          preferred_offset=20), [0])
        self.assertAlmostEqual(car.position[0], 80)
        car.position[:] = [112, 0]
        car.speed = 10
        self.assertEqual(helper.recycle_junction_vehicles([car], frames, {0: 100}, 2, 4,
                                                          junction_margin=5), [0])
        self.assertAlmostEqual(car.position[0], 95 - 100 / 6)

    def test_junction_initial_wave_uses_configurable_position(self):
        from highway_env.vehicle.kinematics import Vehicle

        frames = {0: (0, 0, 0), 1: (0, 108, 0)}
        car = Vehicle(None, [0, 0], speed=10)
        self.assertTrue(helper.place_junction_wave([car], frames, {0: 100}, 2, 4, [0],
                                                   junction_margin=5, preferred_offset=30))
        self.assertAlmostEqual(car.position[0], 70)

    def test_task_11_exposes_junction_position_settings(self):
        task = json.loads((Path(__file__).parent / 'master_templates' / 'task_11.tpl.json').read_text())
        self.assertIn('UCD_JUNCTION_RECYCLE_JUNCTION_MARGIN', task['!#TEMPLATE'])
        self.assertIn('UCD_JUNCTION_RECYCLE_PREFERRED_OFFSET', task['!#TEMPLATE'])
        settings = helper.load_run_settings(task['!#TEMPLATE'])
        self.assertEqual(settings['junction_recycle_junction_margin'], -12.0)
        self.assertEqual(settings['junction_recycle_preferred_offset'], -5.0)

    def test_driver_passes_junction_position_settings_to_initial_wave(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        wave_call = next(node for node in ast.walk(module) if isinstance(node, ast.Call)
                         and isinstance(node.func, ast.Name) and node.func.id == 'place_junction_wave')
        wave = Mock()
        args = SimpleNamespace(junction_recycle_reaction_time=0, junction_recycle_clearance=0,
                               junction_recycle_junction_margin=-3, junction_recycle_preferred_offset=20)
        env = SimpleNamespace(unwrapped=SimpleNamespace(controlled_vehicles=[], road=SimpleNamespace(vehicles=[])))
        scope = {'place_junction_wave': wave, 'args': args, 'env': env, 'section_frames': {},
                 'section_lengths': {}, 'lat_center': 0, 'dist_scale': 4, 'base_positions': [],
                 'recycle_brake_decel': 3, 'min_start_speed': 10, 'max_start_speed': 15, 'rng': Mock(),
                 'junction_exit_sections': [(3,)]}
        eval(compile(ast.Expression(wave_call), '<initial wave>', 'eval'), scope)
        self.assertEqual(wave.call_args.kwargs['junction_margin'], -3)
        self.assertEqual(wave.call_args.kwargs['preferred_offset'], 20)
        self.assertEqual(wave.call_args.kwargs['exits'], [(3,)])

    def test_junction_recycling_leaves_braking_gap_to_slower_car_ahead(self):
        import numpy as np
        from highway_env.vehicle.kinematics import Vehicle

        frames = {0: (0, 0, 0), 1: (0, 108, 0)}
        car = Vehicle(None, [112, 0], speed=15)
        slow = Vehicle(None, [60, 1], speed=0)
        self.assertEqual(helper.recycle_junction_vehicles([car], frames, {0: 100}, 2, 4,
                                                          collision_vehicles=[car, slow]), [0])
        # 15 m/s * 1 s reaction + 15^2 / (2 * 3) braking + half lengths of both cars.
        self.assertLessEqual(car.position[0], 60 - 15 - 37.5 - car.LENGTH)
        self.assertEqual(car.speed, 15)

    def test_junction_recycling_keeps_gap_to_faster_follower_and_crossing_traffic(self):
        import numpy as np
        from highway_env.vehicle.kinematics import Vehicle

        frames = {0: (0, 0, 0), 1: (0, 108, 0)}
        car = Vehicle(None, [112, 0], speed=10)
        fast = Vehicle(None, [0, 0], speed=20)
        crossing = Vehicle(None, [60, 0], heading=np.pi / 2, speed=20)
        self.assertEqual(helper.recycle_junction_vehicles([car], frames, {0: 100}, 2, 4,
                                                          collision_vehicles=[car, fast, crossing]), [0])
        self.assertGreaterEqual(car.position[0] - car.LENGTH, 20 + (400 - 100) / 6)
        self.assertLessEqual(car.position[0] + 100 / 6, 95)

    def test_junction_recycling_caps_speed_to_stop_before_junction(self):
        from highway_env.vehicle.kinematics import Vehicle

        frames = {0: (0, 0, 0), 1: (0, 108, 0)}
        car = Vehicle(None, [112, 0], speed=40)
        self.assertEqual(helper.recycle_junction_vehicles([car], frames, {0: 100}, 2, 4), [0])
        self.assertAlmostEqual(car.speed, (2 * 3 * 95) ** 0.5)
        self.assertAlmostEqual(car.position[0], 0)

    def test_junction_recycling_randomizes_speed_with_safety_limit(self):
        from highway_env.vehicle.kinematics import Vehicle

        frames = {0: (0, 0, 0), 1: (0, 108, 0)}
        car = Vehicle(None, [112, 0], speed=2)
        rng = Mock()
        rng.uniform.return_value = 20
        self.assertEqual(helper.recycle_junction_vehicles([car], frames, {0: 100}, 2, 4,
                         speed_range=(10, 70), rng=rng), [0])
        rng.uniform.assert_called_once_with(10, 70)
        self.assertEqual(car.speed, 20)

        car.position[:] = [112, 0]
        rng.uniform.return_value = 70
        self.assertEqual(helper.recycle_junction_vehicles([car], frames, {0: 100}, 2, 4,
                         speed_range=(10, 70), rng=rng), [0])
        self.assertAlmostEqual(car.speed, (2 * 3 * 95) ** 0.5)

        car.position[:] = [112, 0]
        rng.reset_mock()
        self.assertEqual(helper.recycle_junction_vehicles([car], frames, {0: 10}, 2, 4,
                         speed_range=(10, 70), rng=rng), [])
        rng.uniform.assert_not_called()
        self.assertAlmostEqual(car.speed, (2 * 3 * 95) ** 0.5)

    def test_junction_recycling_uses_randomized_speed_for_following_gap(self):
        from highway_env.vehicle.kinematics import Vehicle

        frames = {0: (0, 0, 0), 1: (0, 108, 0)}
        car = Vehicle(None, [112, 0], speed=2)
        slow = Vehicle(None, [60, 1], speed=0)
        rng = Mock()
        rng.uniform.return_value = 15
        self.assertEqual(helper.recycle_junction_vehicles([car], frames, {0: 100}, 2, 4,
                         collision_vehicles=[car, slow], speed_range=(10, 70), rng=rng), [0])
        self.assertEqual(car.speed, 15)
        self.assertLessEqual(car.position[0], 60 - 15 - 37.5 - car.LENGTH)

    def test_junction_recycling_refreshes_live_window(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        block = next(node for node in ast.walk(module) if isinstance(node, ast.If)
                     and ast.unparse(node.test).startswith('exp_num == 11 and all('))
        code = compile(ast.fix_missing_locations(ast.Module(body=[block], type_ignores=[])),
                       '<junction recycling>', 'exec')
        vehicle = SimpleNamespace(crashed=False, position=[100, 0])
        unwrapped = SimpleNamespace(road=SimpleNamespace(vehicles=[vehicle]),
                                    controlled_vehicles=[vehicle],
                                    observation_type=SimpleNamespace(observe=Mock(return_value='observed')))
        env = SimpleNamespace(unwrapped=unwrapped, render=Mock())

        def recycle(*args, **kwargs):
            vehicle.position[0] = 0
            return [0]

        env.render.side_effect = lambda: self.assertEqual(vehicle.position[0], 0)
        recycle_mock = Mock(side_effect=recycle)
        rng = Mock()
        namespace = {'exp_num': 11, 'env': env,
                     'args': SimpleNamespace(force_head=True, junction_batch_recycling=False,
                                             junction_recycle_reaction_time=0.5, junction_recycle_clearance=1.0,
                                             junction_recycle_junction_margin=-3.0,
                                             junction_recycle_preferred_offset=20.0),
                     'junction_recycling_due': helper.junction_recycling_due, 'POLICY_FREQUENCY': 2,
                     'recycle_junction_vehicles': recycle_mock, 'section_frames': {}, 'section_lengths': {}, 'lat_center': 0,
                     'dist_scale': 4, 'recycle_brake_decel': 3.0, 'min_start_speed': 10, 'max_start_speed': 15,
                     'max_speed': 70, 'np': SimpleNamespace(random=rng), 'junction_exit_sections': [(3,)],
                     'viz_state': SimpleNamespace(trajectories={}), 'print': Mock()}
        exec(code, namespace)
        self.assertEqual(recycle_mock.call_args.kwargs['speed_range'], (10, 15))
        self.assertEqual(recycle_mock.call_args.kwargs['threshold'], 10)
        self.assertEqual(recycle_mock.call_args.kwargs['exits'], [(3,)])
        self.assertEqual(recycle_mock.call_args.kwargs['reaction_time'], 0.5)
        self.assertEqual(recycle_mock.call_args.kwargs['clearance'], 1.0)
        self.assertEqual(recycle_mock.call_args.kwargs['junction_margin'], -3.0)
        self.assertEqual(recycle_mock.call_args.kwargs['preferred_offset'], 20.0)
        self.assertIs(recycle_mock.call_args.kwargs['rng'], rng)
        env.render.assert_called_once_with()
        self.assertEqual(namespace['obs'], 'observed')
        self.assertTrue(namespace['recycled_last_step'])

    def test_junction_batch_recycling_waits_for_replan_goal_or_exit_end(self):
        from highway_env.vehicle.kinematics import Vehicle

        frames = helper.fixed_section_frames({
            'FIXED_SECTION_IDs': '@(0)@@(1)@@(2)@@(3)@', 'FIXED_SECTION_SOURCE_Xs': '@(0)@@(130)@@(115)@@(115)@',
            'FIXED_SECTION_SOURCE_Ys': '@(0)@@(0)@@(-115)@@(15)@', 'FIXED_SECTION_ANGLEs': '@(0)@@(0)@@(90)@@(90)@'})
        lengths = {section: 100.0 for section in frames}

        def car(section, long_pos, speed=15):
            return Vehicle(None, helper.frame_to_world(frames[section], long_pos, 4, 4), frames[section][0], speed)

        def due(*vehicles, plan_continues=True):
            return helper.junction_recycling_due(list(vehicles), frames, lengths, 4, 4, plan_continues=plan_continues)

        approaching = car(2, 50)
        self.assertTrue(due(car(1, 20), approaching, plan_continues=False))
        self.assertFalse(due(car(1, 20), approaching))
        # 15 m/s: 7.5 m during the next step + 37.5 m braking distance + 5 m margin before the 100 m exit end.
        self.assertFalse(due(car(1, 49), approaching))
        self.assertTrue(due(car(1, 51), approaching))
        self.assertTrue(due(car(1, 20), car(3, 1)))

    def test_junction_exits_follow_the_allowed_sections(self):
        template = json.loads((Path(__file__).parent / 'master_templates' / 'task_11.tpl.json').read_text())['!#TEMPLATE']
        self.assertEqual(helper.junction_exits(template, template['NONEGOS']), [(3,), (1,)] + [(1,), (3,)] * 3)
        # Car 0 may only turn, car 1 may take either exit (straight first), car 2 has no entry and may use every section.
        config = {'COMPACT_LOCATION_STATE': True,
                  'NONEGO_ALLOWED_SECTIONS': '@(@(0)@@(@(0)@@(3)@)@)@@(@(1)@@(@(2)@@(1)@@(3)@)@)@'}
        self.assertEqual(helper.junction_exits(config, 3), [(3,), (3, 1), (1, 3)])
        # The model ignores the allowed sections without the compact location state.
        self.assertEqual(helper.junction_exits(dict(config, COMPACT_LOCATION_STATE=False), 2), [(1, 3), (3, 1)])
        for sections in ('@(0)@', '@(1)@@(3)@'):  # no exit, no source section
            with self.subTest(sections=sections), self.assertRaisesRegex(ValueError, 'junction vehicle 0'):
                helper.junction_exits(dict(config, NONEGO_ALLOWED_SECTIONS=f'@(@(0)@@({sections})@)@'), 1)

    def test_junction_recycling_detects_cars_that_turned(self):
        from highway_env.vehicle.kinematics import Vehicle

        frames = helper.fixed_section_frames({
            'FIXED_SECTION_IDs': '@(0)@@(1)@@(2)@@(3)@', 'FIXED_SECTION_SOURCE_Xs': '@(0)@@(130)@@(115)@@(115)@',
            'FIXED_SECTION_SOURCE_Ys': '@(0)@@(0)@@(-115)@@(15)@', 'FIXED_SECTION_ANGLEs': '@(0)@@(0)@@(90)@@(90)@'})
        lengths = {section: 100.0 for section in frames}

        def car(section, long_pos):
            return Vehicle(None, helper.frame_to_world(frames[section], long_pos, 4, 4), frames[section][0], 10)

        # Car 0 turned right onto section 3 and car 1 drove straight on to it: both are on their exits.
        turned, straight = car(3, 20), car(3, 50)
        due = lambda exits: helper.junction_recycling_due([turned, straight], frames, lengths, 4, 4, plan_continues=True,
                                                          exits=exits)
        self.assertFalse(due(None))  # the straight exit of car 0 is section 1, which it never reaches
        self.assertTrue(due([(3,), (3,)]))
        self.assertTrue(due([(1, 3), (3, 1)]))
        self.assertEqual(helper.recycle_junction_vehicles([turned], frames, lengths, 4, 4), [])
        self.assertEqual(helper.recycle_junction_vehicles([turned], frames, lengths, 4, 4, exits=[(3,)]), [0])
        long_pos, lat_pos = helper.world_to_frame(frames[0], *turned.position, 4)
        self.assertTrue(0 <= long_pos <= 100)
        self.assertAlmostEqual(lat_pos, 4)  # back on its source section, on the lane it left the turn on
        self.assertEqual(turned.heading, frames[0][0])

    def test_junction_recycling_waits_while_stored_plan_continues(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        block = next(node for node in ast.walk(module) if isinstance(node, ast.If)
                     and ast.unparse(node.test).startswith('exp_num == 11 and all('))
        code = compile(ast.fix_missing_locations(ast.Module(body=[block], type_ignores=[])),
                       '<junction recycling>', 'exec')
        vehicle = SimpleNamespace(crashed=False, position=[100, 0])
        env = SimpleNamespace(unwrapped=SimpleNamespace(road=SimpleNamespace(vehicles=[vehicle]),
                                                        controlled_vehicles=[vehicle]))
        with TemporaryDirectory() as folder:
            prefix = str(Path(folder) / 'exp')
            Path(prefix + '_config').mkdir()
            (Path(prefix + '_config') / 'future_point_2.txt').write_text('waypoint')
            for batching, waypoint, expected in ((True, True, True), (True, False, False), (False, True, False)):
                with self.subTest(batching=batching, waypoint=waypoint):
                    due, recycle = Mock(return_value=False), Mock()
                    namespace = {'exp_num': 11, 'env': env, 'args': SimpleNamespace(junction_batch_recycling=batching),
                                 'use_shortcut': True, 'selected_config': '_config' if waypoint else '_other',
                                 'generated_path_prefix': prefix, 'os': os, 'POLICY_FREQUENCY': 2,
                                 'junction_recycling_due': due, 'recycle_junction_vehicles': recycle,
                                 'section_frames': {}, 'section_lengths': {}, 'lat_center': 0, 'dist_scale': 4,
                                 'recycle_brake_decel': 3.0, 'recycled_last_step': False,
                                 'junction_exit_sections': [(1,)]}
                    exec(code, namespace)
                    self.assertIs(due.call_args.kwargs['plan_continues'], expected)
                    self.assertEqual(due.call_args.kwargs['step_seconds'], 0.5)
                    self.assertEqual(due.call_args.kwargs['threshold'], 0 if batching else 10)
                    self.assertEqual(due.call_args.kwargs['exits'], [(1,)])
                    recycle.assert_not_called()
                    self.assertFalse(namespace['recycled_last_step'])

    def test_camera_framing_hysteresis_delays_vehicle_appearances_and_disappearances(self):
        framing = helper.CameraFramingState(
            padding=10, transition_hold_frames=2, transition_alpha=0.15)
        initial = framing.update({"xmin": 0, "ymin": 0, "xmax": 100, "ymax": 20})
        self.assertEqual(initial, {"xmin": -10, "ymin": -10, "xmax": 110, "ymax": 30})

        within_padding = framing.update(
            {"xmin": -9, "ymin": -9, "xmax": 109, "ymax": 29})
        self.assertEqual(within_padding, initial)

        expanded = framing.update(
            {"xmin": -11, "ymin": -11, "xmax": 111, "ymax": 31})
        self.assertEqual(expanded, initial)
        self.assertEqual(framing.update(
            {"xmin": -11, "ymin": -11, "xmax": 111, "ymax": 31}), initial)
        expanded = framing.update(
            {"xmin": -11, "ymin": -11, "xmax": 111, "ymax": 31})
        self.assertLess(expanded["xmin"], initial["xmin"])
        self.assertGreater(expanded["xmin"], -21)
        self.assertGreater(expanded["xmax"], initial["xmax"])
        self.assertLess(expanded["xmax"], 121)
        continued = framing.update(
            {"xmin": -11, "ymin": -11, "xmax": 111, "ymax": 31})
        self.assertLess(continued["xmin"], expanded["xmin"])
        self.assertGreater(continued["xmax"], expanded["xmax"])

        contracted = {"xmin": 20, "ymin": 2, "xmax": 80, "ymax": 18}
        self.assertEqual(framing.update(contracted), continued)
        self.assertEqual(framing.hold_current(), continued)
        self.assertEqual(framing.update(contracted), continued)
        self.assertEqual(framing.update(contracted), continued)
        eased = framing.update(contracted)
        self.assertLess(eased["xmin"], 10)
        self.assertGreater(eased["xmin"], continued["xmin"])
        self.assertGreater(eased["xmax"], 90)
        self.assertLess(eased["xmax"], continued["xmax"])
        self.assertTrue(eased["xmin"] <= contracted["xmin"] - 10)
        self.assertTrue(eased["xmax"] >= contracted["xmax"] + 10)

    def test_json_visualization_settings(self):
        for task in (1, 7, 11):
            settings = helper.load_visualization_settings({'UCD_EXP_NUM': task})
            self.assertEqual((settings['screen_width'], settings['screen_height']), (1500, 200))
            self.assertEqual(settings['zoom_to_roads'], -1)
        settings = helper.load_visualization_settings({
            'UCD_VISU_ZOOM_TO_ROADS': -2, 'UCD_VISU_SCREEN_WIDTH': 900,
            'UCD_VISU_SCREEN_HEIGHT': 300, 'UCD_VISU_CAMERA_PADDING_M': 5,
            'UCD_VISU_CAMERA_TRANSITION_HOLD_FRAMES': 0, 'UCD_VISU_CAMERA_TRANSITION_ALPHA': 1})
        self.assertEqual(settings, dict(zoom_to_roads=-2, screen_width=900, screen_height=300,
                                        camera_padding=5, camera_hold_frames=0, camera_alpha=1))
        for key, values in {
            'UCD_VISU_ZOOM_TO_ROADS': (0, True, None, '2', float('nan'), float('inf')),
            'UCD_VISU_SCREEN_WIDTH': (0, -1, 1.5, True),
            'UCD_VISU_SCREEN_HEIGHT': (0, -1, 1.5, True),
            'UCD_VISU_CAMERA_PADDING_M': (-1, False, float('inf')),
            'UCD_VISU_CAMERA_TRANSITION_HOLD_FRAMES': (-1, 1.5, False),
            'UCD_VISU_CAMERA_TRANSITION_ALPHA': (0, -1, 1.1, True, float('nan')),
        }.items():
            for value in values:
                with self.subTest(key=key, value=value), self.assertRaisesRegex(ValueError, key):
                    helper.load_visualization_settings({key: value})

    def test_smv_parked_specialization_requires_stationary_lane_hold(self):
        from .evaluate_smv_encodings import freeze_parked

        main = 'INVAR env.veh___609___.v = 0;\nINIT env.veh___609___.abs_pos = 42;\n'
        with self.assertRaisesRegex(ValueError, 'stationary lane-hold'):
            freeze_parked('', main, 1)
        source = 'original boundary-sensitive model'
        self.assertEqual(freeze_parked(source, main.replace('= 42;', '= -1;'), 1), (source, []))
        lanes = 'INIT env.veh___609___.lane_b0;\n' + ''.join(
            f'INIT !env.veh___609___.lane_b{bit};\n' for bit in range(1, 12))
        declarations = ''.join(f'veh___609___.{name} : integer;\n' for name in ('v', 'a', 'abs_pos', 'prev_abs_pos'))
        declarations += ''.join(f'veh___609___.lane_b{bit} : boolean;\n' for bit in range(12))
        lane_hold = ('TRANS veh___609___.time_since_last_lc < min_time_between_lcs | abs(veh___609___.v) < 2 '
                     '& (veh___609___.lane_single | abs(next(veh___609___.v)) < 2) -> veh___609___.lane_unchanged;\n')
        self.assertEqual(freeze_parked(declarations + lane_hold, main + lanes, 1)[1], [0])

    def test_smv_transformation_cache_tracks_parked_inputs_only(self):
        from .evaluate_smv_encodings import transformation_key

        main = ('INVAR env.veh___629___.v = 0;\n'
                'INIT env.veh___629___.abs_pos = 42;\n'
                'INIT env.veh___629___.lane_b2;\n'
                'INIT env.veh___609___.abs_pos = 10;\n')
        self.assertEqual(transformation_key(main), transformation_key(main.replace('= 10;', '= 11;')))
        self.assertNotEqual(transformation_key(main), transformation_key(main.replace('= 42;', '= 43;')))
        self.assertNotEqual(transformation_key(main), transformation_key(main.replace('.lane_b2;', '.lane_b3;')))
        self.assertNotEqual(transformation_key(main), transformation_key(main.replace('.v = 0;', '.v = 1;')))

    def test_smv_declaration_rewrite_preserves_case_labels(self):
        from .evaluate_smv_encodings import remove_declaration

        source = 'VAR lane : boolean;\nDEFINE position := case\n lane : 1;\n TRUE : 0;\nesac;\n'
        rewritten = remove_declaration(source, 'lane')
        self.assertNotIn('lane : boolean;', rewritten)
        self.assertIn('lane : 1;', rewritten)

    def test_smv_trace_projection_recovers_lane_bits(self):
        from .evaluate_smv_encodings import pin_trace, read_trace

        main = 'INIT env.veh___609___.abs_pos = 10;\nINIT env.veh___609___.v = 0;\n'
        output = ('-> State: 1.1 <-\n env.veh___609___.lane_coordinate = 9\n'
                  '-> State: 1.2 <-\n env.veh___609___.lane_coordinate = 10\n'
                  ' env.veh___609___.abs_pos = 12\n')
        states = read_trace(output, main)
        self.assertTrue(states[0]['env.veh___609___.lane_b4'])
        self.assertTrue(states[0]['env.veh___609___.lane_b5'])
        self.assertFalse(states[1]['env.veh___609___.lane_b4'])
        self.assertTrue(states[1]['env.veh___609___.lane_b5'])
        pinned = pin_trace(main, states)
        self.assertIn('env.cnt != 1', pinned)
        self.assertIn('env.veh___609___.abs_pos = 12', pinned)
        self.assertNotIn('lane_coordinate', pinned)

    def test_location_state_evaluator_reads_queries_traces_and_goals(self):
        from .evaluate_location_state import full_goal, observation_block, read_trace, statements

        self.assertEqual(statements('VAR a : 0..1; -- hidden; comment\nDEFINE b := a;'), ['VAR a : 0..1', 'DEFINE b := a'])
        goal = full_goal(3)
        self.assertIn('env.veh___609___.is_on_sec_1 = 1', goal)
        self.assertIn('env.veh___619___.is_on_sec_3 = 1', goal)
        self.assertIn('env.veh___629___.is_on_sec_1 = 1', goal)
        main = 'INIT env.veh___609___.abs_pos = 10;\nINIT env.veh___609___.lane_b1;\nINIT !env.veh___619___.lane_b0;\n'
        output = ('-> State: 1.1 <-\n env.veh___609___.abs_pos = 12\n env.veh___619___.lane_b0 = TRUE\n'
                  '-> State: 1.2 <-\n env.veh___609___.lane_b1 = FALSE\n')
        first, second = read_trace(output, main)
        self.assertEqual((first['env.veh___609___.abs_pos'], first['env.veh___609___.lane_b1']), (12, True))
        self.assertTrue(first['env.veh___619___.lane_b0'])
        self.assertEqual(second['env.veh___609___.abs_pos'], 12)
        self.assertFalse(second['env.veh___609___.lane_b1'])
        with TemporaryDirectory() as folder:
            query = Path(folder) / 'cycle.txt'
            query.write_text('a\n-- INIT CONSTRAINTS\nINIT x;\n-- EO INIT CONSTRAINTS\nb\n')
            self.assertEqual(observation_block(query), '-- INIT CONSTRAINTS\nINIT x;\n-- EO INIT CONSTRAINTS')
            query.write_text('INIT x;\n')
            with self.assertRaisesRegex(ValueError, 'INIT CONSTRAINTS'):
                observation_block(query)

    def junction_geometry_config(self):
        template = json.loads((Path(__file__).parent / 'master_templates' / 'task_11.tpl.json').read_text())['!#TEMPLATE']
        config = {key: template[key] for key in ('FIXED_SECTION_IDs', 'FIXED_SECTION_SOURCE_Xs', 'FIXED_SECTION_SOURCE_Ys',
                                                 'FIXED_SECTION_ANGLEs', 'FIXED_SECTION_LENGTHs', 'NUMLANES')}
        config.update({'DISTANCESCALING': 4000, 'VEHICLE_LENGTH': 16, 'VEHICLE_WIDTH': 358, 'LANE_WIDTH': 400,
                       'LATERAL_LC_GRANULARITY': 0})
        return config

    def junction_geometry(self):
        from .junction_conflict_geometry import Junction

        return Junction(self.junction_geometry_config())

    def test_junction_geometry_connector_lengths_match_the_templates_lane_order(self):
        from .junction_conflict_geometry import template_connector_units

        junction = self.junction_geometry()
        simulation = {name: [round(junction.connector_units(name, lane)) for lane in range(3)]
                      for name in ('c01', 'c03', 'c23', 'c21')}
        self.assertEqual(simulation, {'c01': [120] * 3, 'c23': [120] * 3, 'c03': [68, 92, 117], 'c21': [117, 92, 68]})
        # arclength_from_sec_0_to_sec_3_on_lane_k of the generated task-11 model is 68, 92, 116 (116, 92, 68 for
        # 2 to 1): the length of the same lane, rounded to whole metres.
        for name, generated in (('c03', [68, 92, 116]), ('c21', [116, 92, 68])):
            for lane, constant in enumerate(generated):
                self.assertEqual(template_connector_units(junction, name, lane), constant)
                self.assertEqual(junction.model_length_units(name, lane), constant)

    def test_junction_geometry_spacing_rule_is_exact_on_straight_lanes_and_leaks_on_tight_curves(self):
        from .junction_conflict_geometry import spacing_gaps

        junction = self.junction_geometry()
        limit = junction.veh_length_units
        gaps = spacing_gaps(junction)
        self.assertEqual(limit, 64)
        for seclet in ('s0', 's1', 's2', 's3', 'c01', 'c23'):
            self.assertLessEqual(max(gap for (name, _), gap in gaps.items() if name == seclet), limit)
        # The end edges of two boxes on a curve fan out, so their corners overlap up to two units beyond the rule.
        self.assertGreater(gaps[('c03', 4)], limit)
        self.assertGreater(gaps[('c21', 0)], limit)
        self.assertLessEqual(max(gaps.values()), limit + 3)

    def test_junction_geometry_boxes_overlap_like_the_collision_rules_expect(self):
        from .junction_conflict_geometry import box_depth

        junction = self.junction_geometry()

        def depth(first, lane_first, position_first, second, lane_second, position_second):
            centres_a, headings_a = junction.pose_along(first, lane_first, [position_first])
            centres_b, headings_b = junction.pose_along(second, lane_second, [position_second])
            return float(box_depth(junction.corners(centres_a, headings_a), headings_a,
                                   junction.corners(centres_b, headings_b), headings_b)[0, 0])

        # Boxes of 16 m (64 units) on the same lane overlap exactly when the positions are closer than 64 units. The
        # depth is the smallest overlap over the separating axes, so it is capped by the box width of 3.58 m.
        self.assertAlmostEqual(depth('s0', 2, 300, 's0', 2, 356), 2.0, places=3)
        self.assertAlmostEqual(depth('s0', 2, 300, 's0', 2, 340), 3.58, places=3)
        self.assertAlmostEqual(depth('s0', 2, 300, 's0', 2, 364), 0.0, places=3)
        self.assertAlmostEqual(depth('s0', 2, 300, 's0', 2, 380), -4.0, places=3)
        # Neighbouring half lanes are 2 m apart (box width 3.58 m), lanes one full lane apart 4 m.
        self.assertAlmostEqual(depth('s0', 2, 300, 's0', 3, 300), 1.58, places=3)
        self.assertLess(depth('s0', 2, 300, 's0', 4, 300), 0.0)
        # The straight and the turning connector leave section 0 together, so they overlap at their start only.
        self.assertGreater(depth('c01', 2, 10, 'c03', 2, 10), 3.0)
        self.assertLess(depth('c01', 2, 110, 'c03', 2, 10), 0.0)

    def test_junction_zone_boxes_close_the_turn_conflicts_the_straight_rules_miss(self):
        from .junction_conflict_geometry import rule_coverage

        junction = self.junction_geometry()
        rules = {'same', 'route_straight'}
        coverage = lambda zones, pair: rule_coverage(junction, rules, zones, 1, 4, 8.0, 0.05, only=[pair])[0]
        _, _, overlap, flagged, _ = coverage(set(), 'c01:c03')
        self.assertGreater(overlap, 0)
        self.assertEqual(flagged, 0)  # no rule relates the diverging straight and turn connectors
        _, _, overlap, flagged, extra = coverage({('c01', 'c03')}, 'c01:c03')
        self.assertEqual(flagged, overlap)  # one box per lane pair covers every overlapping position pair
        self.assertLess(extra, overlap)  # at the price of at most the overlap area again
        _, _, overlap, flagged, _ = coverage(set(), 's0:c01')
        self.assertEqual(flagged, overlap)  # the straight route rule is exact for straight pairs

    def test_junction_zones_of_the_largest_vehicle_cover_smaller_vehicles_but_not_the_reverse(self):
        from .junction_conflict_geometry import Junction, size_coverage

        large = self.junction_geometry()
        small = Junction(dict(self.junction_geometry_config(), VEHICLE_LENGTH=9, VEHICLE_WIDTH=232))
        uncovered, needed, zone_cells = size_coverage(large, small, 1, 4, 8.0, 0.05, only=['c01:c03', 'c03:c03'])
        self.assertEqual(uncovered, 0)
        self.assertGreater(zone_cells, needed)  # the zones of the large vehicle are conservative for the small one
        uncovered, _, _ = size_coverage(small, large, 1, 4, 8.0, 0.05, only=['c01:c03', 'c03:c03'])
        self.assertGreater(uncovered, 0)

    def test_junction_witness_check_reports_overlapping_vehicle_boxes(self):
        from .junction_conflict_geometry import substep_overlaps, witness_overlaps

        junction = self.junction_geometry()

        def state(positions, connectors=()):
            """Even cars on section 0 and odd cars on section 2 (lane coordinate 2), except for the connector cars."""
            result = {}
            for car, position in enumerate(positions):
                prefix = f'env.veh___6{car}9___.'
                origin, target = dict(connectors).get(car, (-1, -1))
                result.update({prefix + 'abs_pos': position, prefix + 'lane_coordinate': 2,
                               prefix + 'on_straight_section': -1 if origin >= 0 else 2 * (car % 2),
                               prefix + 'traversion_from': origin, prefix + 'traversion_to': target})
            return result

        apart = state([300, 300, 200, 200, 100, 100, 0, 0])
        close = state([300, 300, 330, 200, 100, 100, 0, 0])
        found = witness_overlaps(junction, [close, apart, close], 8, 0.3)  # state 0 is the exempt observation
        self.assertEqual([entry[:5] for entry in found], [(2, 0, 2, 's0', 's0')])
        self.assertAlmostEqual(found[0][5], 3.58, places=2)
        diverging = state([10, 300, 10, 200, 100, 100, 0, 0], connectors={0: (0, 1), 2: (0, 3)})
        found = witness_overlaps(junction, [apart, diverging], 8, 0.3)
        self.assertEqual([entry[:5] for entry in found], [(1, 0, 2, 'c01', 'c03')])

        # The straight connectors cross in the middle (station 60 of both): two cars that drive through the crossing in
        # one step are far from it at both ends of the step, but their boxes meet halfway through.
        before = state([10, 10], connectors={0: (0, 1), 1: (2, 3)})
        after = state([110, 110], connectors={0: (0, 1), 1: (2, 3)})
        self.assertEqual(witness_overlaps(junction, [before, after], 2, 0.001), [])
        inside = substep_overlaps(junction, [before, after], 2, (0.25, 0.5, 0.75), 0.001)
        # Boxes are 16 m long, so the cars overlap at a quarter, half and three quarters of the step alike.
        self.assertEqual([entry[:6] for entry in inside],
                         [(0, fraction, 0, 1, 'c01', 'c23') for fraction in (0.25, 0.5, 0.75)])
        self.assertGreater(inside[1][6], 3.0)
        self.assertEqual(substep_overlaps(junction, [before, state([60, 20], connectors={0: (0, 1), 1: (2, 3)})], 2,
                                          (0.25, 0.5, 0.75), 0.001), [])  # the second car is far behind the first

    def test_junction_geometry_command_line_prints_connector_lengths(self):
        from . import junction_conflict_geometry as geometry

        with TemporaryDirectory() as folder:
            path = Path(folder) / 'envmodel_config.json'
            path.write_text(json.dumps({geometry.DEFAULT_CONFIG_NAME: self.junction_geometry_config()}))
            output = io.StringIO()
            with patch('sys.argv', ['junction_conflict_geometry', 'lengths', '--config', str(path)]), \
                    contextlib.redirect_stdout(output):
                geometry.main()
        self.assertIn('c03: simulation [67.6, 92.2, 116.8]  template constants [68.0, 92.0, 116.0]', output.getvalue())

    def test_junction_geometry_mapping_errors_show_the_centre_line_arclength_off_on_outer_lanes(self):
        from . import junction_conflict_geometry as geometry

        errors = geometry.mapping_errors(self.junction_geometry(), 2.0)
        for connector in ('c03', 'c21'):
            self.assertLess(errors[connector, 1][0], 0.1)  # the centre lane is the centre line
            for lane in (0, 2):
                centre_line, scaled, _ = errors[connector, lane]
                self.assertGreater(centre_line, 20.0)  # 23 to 24 units, almost 6 m, as the native mapping does it
                self.assertLess(scaled, 2.0)  # best_rel x the car's own lane length is off by 1.4 units at most
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'envmodel_config.json'
            path.write_text(json.dumps({geometry.DEFAULT_CONFIG_NAME: self.junction_geometry_config()}))
            output = io.StringIO()
            with patch('sys.argv', ['junction_conflict_geometry', 'mapping', '--config', str(path), '--step', '2']), \
                    contextlib.redirect_stdout(output):
                geometry.main()
        self.assertRegex(output.getvalue(), r'c03 lane 0 \(length +67\.6 units\): centre-line arclength is off by up to +2\d\.\d units')

    def test_turn_control_constants_mirror_the_live_loop(self):
        try:
            from . import evaluate_turn_control as control
        except ImportError as error:
            self.skipTest(f'highway_env is not installed: {error}')
        source = (Path(__file__).parent / 'morty.py').read_text()
        constant = lambda name: float(re.search(rf'^{name}\s*=\s*([\d.]+)', source, re.M).group(1))
        for name in ('ACCEL_RANGE', 'POLICY_FREQUENCY', 'MIN_LOOKAHEAD', 'PP_WHEELBASE', 'FRAME_STEERING_MIN_AHEAD'):
            self.assertEqual(getattr(control, name), constant(name), name)
        self.assertEqual(control.SIMULATION_FREQUENCY, int(re.search(r'"simulation_frequency":\s*(\d+)', source).group(1)))
        self.assertIn('"speed_range": [0, maxspeed]', source)
        task = json.loads((Path(__file__).parent / 'master_templates' / 'task_11.tpl.json').read_text())['!#TEMPLATE']
        self.assertEqual(control.SPEED_RANGE, (0.0, float(task['MAXSPEEDNONEGO'])))
        self.assertIn('section_frames[0 if cnt % 2 == 0 else 2]', source)  # SOURCE_SECTION: the start section per parity
        self.assertEqual(control.SOURCE_SECTION, {0: 0, 1: 2})
        self.assertIn('own_control_state(el[0]) if exp_num == 11', source)  # the 'vehicle' controller is task 11's
        # The 'frame' controller is morty.py's per-frame steering, installed only with UCD_STEER_EVERY_FRAME.
        self.assertIn('FrameSteering(vehicle, PP_WHEELBASE, MIN_LOOKAHEAD, FRAME_STEERING_MIN_AHEAD)\n'
                      '                      if args.steer_every_frame and egos_backward[index] == 1 else None', source)

    def test_frame_steering_aims_at_the_next_plan_point_at_every_frame(self):
        try:
            from highway_env.vehicle.kinematics import Vehicle
        except ImportError as error:
            self.skipTest(f'highway_env is not installed: {error}')
        import numpy as np

        car = (0.0, 0.0, 0.0)  # heading, x, y: at the origin, heading along x
        self.assertEqual(helper.frame_steering_target(car, [(3.0, 1.0), (6.0, 2.0)], 0.25), (3.0, 1.0))
        # The next point is only 0.1 m ahead: aim 0.25 m ahead on the way to the point after it.
        x, y = helper.frame_steering_target(car, [(0.1, 0.0), (2.1, 1.0)], 0.25)
        self.assertAlmostEqual(x, 0.25)
        self.assertAlmostEqual(y, 0.075)
        self.assertEqual(helper.frame_steering_target(car, [(-1.0, 0.0), (0.1, 0.0)], 0.25), (0.1, 0.0))

        vehicle = Vehicle(None, np.array([0.0, 0.0]), 0.0, 8.0)
        steering = helper.FrameSteering(vehicle, 5.0, 1.0, 0.25)
        vehicle.act({'acceleration': 1.0, 'steering': -0.2})
        self.assertEqual(vehicle.action, {'acceleration': 1.0, 'steering': -0.2})  # no plan points: the policy action
        steering.points = [(4.0, 1.0), (8.0, 3.0)]
        vehicle.act()  # what highway-env calls before every frame
        self.assertEqual(vehicle.action['acceleration'], 1.0)
        self.assertAlmostEqual(vehicle.action['steering'], helper.pure_pursuit_steering(1.0, 0.0, 0.0, 4.0, 5.0, 1.0))
        for _ in range(30):  # one policy step: the car homes in on the point
            vehicle.act()
            vehicle.step(1.0 / 60.0)
        self.assertLess(float(np.hypot(vehicle.position[0] - 4.0, vehicle.position[1] - 1.0)), 0.15)

    @unittest.skipUnless(Path('bin/VFM_MAIN_LIB.dll' if os.name == 'nt' else 'lib/libvfm.so').exists()
                         and Path('external/win32/nuXmv.exe' if os.name == 'nt' else 'external/linux64/nuXmv').exists(),
                         'native library or nuXmv not available')
    def test_straight_cars_may_not_cross_within_a_step(self):
        from .evaluate_location_state import generate_model, load_library
        from .evaluate_turn_encodings import FIXTURE, allowed_sections_heap
        from .persistent_solver import PersistentSolverPool

        config = json.loads((FIXTURE / 'expanded_config.json').read_text())['_config_vehlen=9_vehwidth=9']
        config = dict(config, NONEGOS=2, NONEGO_ALLOWED_SECTIONS=allowed_sections_heap({0: [0, 1], 1: [2, 3]}), VEHICLE_LENGTH=7)
        generated = generate_model(load_library(), config, compact=True)
        begin = generated.index('DEFINE veh_0_crossing_0_1_2_3_lane_0_first')
        rules = generated[begin:generated.index(';', generated.rindex('_second_at_2_of_3)')) + 1]
        model = 'MODULE EnvModel\nVAR cnt : integer;\nINIT cnt = 0;\nTRANS next(cnt) = cnt + 1;\n'
        for car, own, other in ((0, '0_to_1', '2_to_3'), (1, '2_to_3', '0_to_1')):
            prefix = f'veh___6{car}9___.'
            model += (f'DEFINE {prefix}on_straight_route_{own} := TRUE;\nDEFINE {prefix}on_straight_route_{other} := FALSE;\n'
                      f'VAR {prefix}station_on_straight_route_{own} : integer;\n'
                      f'DEFINE {prefix}station_on_straight_route_{other} := 0;\nVAR {prefix}on_normalized_lane : 0..4;\n')
        with TemporaryDirectory() as folder:
            package = Path(folder)
            (package / 'EnvModel.smv').write_text(model + rules)
            pool = PersistentSolverPool('external')
            self.addCleanup(pool.close)

            def possible(first, second):
                value = lambda car, position, lane, route: (
                    f'env.veh___6{car}9___.station_on_straight_route_{route} = {position} & env.veh___6{car}9___.on_normalized_lane = {lane}')
                both = lambda step: value(0, first[step], 0, '0_to_1') + ' & ' + value(1, second[step], 2, '2_to_3')
                (package / 'main.smv').write_text(
                    '#include "EnvModel.smv"\nMODULE main\nVAR env : EnvModel;\n'
                    '-- INIT CONSTRAINTS\n' + ''.join(f'INIT {term};\n' for term in both(0).split(' & ')) + '-- EO INIT CONSTRAINTS\n'
                    f'INVARSPEC !(env.cnt = 1 & {both(1)});\n')
                output = pool.check(package, 'msat_check_invar_bmc -i -a falsification -k 1')
                self.assertTrue('is false' in output or 'no counterexample found' in output, output)
                return 'is false' in output

            self.assertFalse(possible((34, 57), (67, 98)))  # Cars 4 and 7 of seed 113: clear at both ends, not in between.
            self.assertTrue(possible((0, 20), (67, 98)))  # The first car is still far enough away.
            self.assertTrue(possible((55, 90), (60, 99)))  # Already overlapping when observed: they may separate.

    def test_slow_angled_car_still_advances_during_a_lane_change(self):
        junction = self.junction_geometry()
        measure = lambda x, y, heading, point: helper.distance_to_plan_point(
            [1, x, y, 0, 0, heading], point, junction.frames, junction.section_lengths, junction.lat_center, 6.0)
        # Car 3 of seed 114 on section 2 (driving along +y): it points away from its target lane and got stuck there.
        x, y, heading, target = 116.9, -27.38, 1.27, (115.0, -26.75)
        own_heading = (target[0] - x) * helper.math.cos(heading) + (target[1] - y) * helper.math.sin(heading)
        self.assertLess(own_heading, 0.1)
        self.assertAlmostEqual(measure(x, y, heading, target), 0.63 / helper.math.cos(helper.math.pi / 2 - heading))
        # Without an angle only the progress along the road counts; inside a turn the car's own heading does.
        self.assertAlmostEqual(measure(117.0, -30.0, helper.math.pi / 2, (115.0, -26.0)), 4.0)
        self.assertAlmostEqual(measure(110.0, 5.0, 0.5, (110.0 + 2 * helper.math.cos(0.5), 5.0 + 2 * helper.math.sin(0.5))), 2.0)

    def test_own_control_state_follows_a_car_through_its_turn(self):
        # An even car after its right turn: on section 3, heading +90 degrees, 6 m/s; its next plan point 3 m ahead.
        observation = (1.0, 111.0, 30.0, 0.0, 6.0, math.pi / 2)
        own = helper.own_control_state(observation)
        self.assertEqual((own.x, own.y, own.heading), (0.0, 0.0, 0.0))
        self.assertAlmostEqual(own.v, 6.0)
        ahead = helper.world_to_frame(own.frame, 111.0, 33.0, own.lat_center)
        self.assertAlmostEqual(ahead[0], 3.0)
        self.assertAlmostEqual(ahead[1], 0.0)
        # The frame of its start section (0) sees no speed and no progress along its axis, so the car would brake.
        section = helper.control_state((0.0, 0.0, 0.0), 4.0, observation)
        self.assertAlmostEqual(section.v, 0.0)
        self.assertAlmostEqual(helper.world_to_frame(section.frame, 111.0, 33.0, section.lat_center)[0] - section.x, 0.0)
        self.assertAlmostEqual(section.heading, math.pi / 2)

    def test_turn_control_vehicle_frame_follows_the_turns_the_section_frame_loses(self):
        try:
            from . import evaluate_turn_control as control
        except ImportError as error:
            self.skipTest(f'highway_env is not installed: {error}')
        import numpy as np

        junction = self.junction_geometry()
        plan, source = control.synthetic_plan(junction, 'c03')
        self.assertEqual((plan[0][3], plan[-1][3], source), ('s0', 's3', 0))
        self.assertEqual(control.synthetic_plan(junction, 'c21')[1], 2)
        labels = control.phases(plan)
        self.assertEqual(labels[:4], ['straight'] * 4)  # the approach, up to one step before the connector
        self.assertEqual(set(labels[4:]), {'turn'})  # the connector and the exit road
        frame = junction.frames[source]

        def errors(rows, phase):
            return [entry['error'] for entry, label in zip(rows, labels) if label == phase]

        for mode in (control.step_rows, control.follow_rows):
            rows = {controller: mode(plan, controller, frame, junction.lat_center) for controller in control.CONTROLLERS}
            # The two frames coincide on the straight approach, so switching task 11 to the vehicle frame keeps it.
            self.assertAlmostEqual(max(errors(rows['section'], 'straight')), max(errors(rows['vehicle'], 'straight')), delta=0.1)
        step = {controller: control.step_rows(plan, controller, frame, junction.lat_center) for controller in control.CONTROLLERS}
        self.assertLess(max(errors(step['section'], 'straight')), 0.01)
        self.assertGreater(max(errors(step['section'], 'turn')), 1.5)  # 1.85 m measured
        self.assertLess(max(errors(step['vehicle'], 'turn')), 1.0)  # 0.84 m measured
        self.assertGreater(np.mean(errors(step['section'], 'turn')), 1.5 * np.mean(errors(step['vehicle'], 'turn')))
        follow = {controller: control.follow_rows(plan, controller, frame, junction.lat_center)
                  for controller in control.CONTROLLERS}
        self.assertGreater(max(errors(follow['section'], 'turn')), 3.0)  # 4.28 m measured: the car leaves the plan
        self.assertLess(max(errors(follow['vehicle'], 'turn')), 2.0)  # 1.49 m measured
        # Steering at every frame towards the next plan point (UCD_STEER_EVERY_FRAME) tracks the turn far closer.
        self.assertLess(max(errors(step['frame'], 'turn')), 0.4)  # 0.26 m measured (vehicle: 0.84 m)
        self.assertLess(max(errors(follow['frame'], 'turn')), 0.5)  # 0.31 m measured (vehicle: 1.49 m)
        straight_plan, _ = control.synthetic_plan(junction, 'c01')
        self.assertEqual(set(control.phases(straight_plan)), {'straight'})

    @staticmethod
    def turn_observation(cars):
        """Observation block for [(on_straight_section, traversion_from, traversion_to)] per car."""
        lines = []
        for car, (section, origin, target) in enumerate(cars):
            prefix = f'env.veh___6{car}9___.'
            lines += [f'INIT {prefix}on_straight_section = {section};', f'INIT {prefix}traversion_from = {origin};',
                      f'INIT {prefix}traversion_to = {target};']
        return '-- INIT CONSTRAINTS\n' + '\n'.join(lines) + '\n-- EO INIT CONSTRAINTS'

    def test_turn_evaluator_assigns_routes_only_to_cars_on_their_approach_section(self):
        from .evaluate_turn_encodings import (allowed_sections_heap, assign_routes, parse_variant, route_pins,
                                              route_sections)

        # Cars 0 and 1 and 4 and 5 approach, car 2 is on its straight connector, car 3 left on its exit section.
        block = self.turn_observation([(0, -1, -1), (2, -1, -1), (-1, 0, 1), (3, -1, -1), (0, -1, -1), (2, -1, -1)])
        self.assertEqual(assign_routes(block, {0, 1, 2, 3}, 6), [3, 1, 1, 3, 1, 3])
        self.assertEqual(assign_routes(block, set(), 6), [1, 3, 1, 3, 1, 3])
        self.assertEqual(route_pins([3, 1, 1, 3, 1, 3], {0, 1, 2, 3}), ''.join(
            f'INIT env.veh___6{car}9___.route_turn = {turn};\n' for car, turn in enumerate([1, 1, 0, 0])))
        # A fixed exit gives the car its source section and the exit, free cars also the turn exit.
        self.assertEqual(route_sections(4, exits=[3, 3, 1, 1]), {0: [0, 3], 1: [2, 3], 2: [0, 1], 3: [2, 1]})
        self.assertEqual(route_sections(3, turners={1}), {0: [0, 1], 1: [2, 3, 1], 2: [0, 1]})
        self.assertEqual(allowed_sections_heap({0: [0, 3], 1: [2, 3, 1]}),
                         '@(@(0)@@(@(0)@@(3)@)@)@@(@(1)@@(@(2)@@(3)@@(1)@)@)@')
        name, options = parse_variant('x=mode=frozen,turners=0+1,zones=2')
        self.assertEqual((name, options['mode'], options['turners'], options['zones'], options['lanes']),
                         ('x', 'frozen', '0+1', '2', 'fixed'))
        for invalid in ('x=mode=sideways', 'x=colour=red', 'x=zones=0'):
            with self.assertRaises(ValueError):
                parse_variant(invalid)

    def test_turn_evaluator_turns_only_cars_that_can_still_slow_down_to_the_turn_speed(self):
        from .evaluate_turn_encodings import assign_routes, can_slow_down, parse_variant

        # Braking from 29 to at most 12 units per step (14.5 to 6 m/s) by 3 per step covers 26 + 23 + 20 + 17 + 14 = 100
        # units before the speed is low enough: from 300 the car reaches the end of the section (400) just in time.
        self.assertTrue(can_slow_down(300, 29, 400, 12, 3))
        self.assertFalse(can_slow_down(301, 29, 400, 12, 3))
        self.assertTrue(can_slow_down(399, 12, 400, 12, 3))
        block = self.turn_observation([(0, -1, -1), (2, -1, -1)]).replace('-- EO INIT', ''.join(
            f'INIT env.veh___6{car}9___.abs_pos = {position};\nINIT env.veh___6{car}9___.v = 29;\n'
            for car, position in ((0, 300), (1, 301))) + '-- EO INIT')
        can_turn = lambda car, position, speed: can_slow_down(position, speed, 400, 12, 3)
        self.assertEqual(assign_routes(block, {0, 1}, 2), [3, 1])
        self.assertEqual(assign_routes(block, {0, 1}, 2, can_turn), [3, 3])  # car 1 is too fast to turn: straight
        self.assertEqual((parse_variant('x=zones=1')[1]['turn_speed'], parse_variant('x=turn_speed=6')[1]['turn_speed']),
                         ('none', '6'))
        with self.assertRaises(ValueError):
            parse_variant('x=turn_speed=0')

    @unittest.skipUnless(Path('lib/libvfm.so').exists() and os.name != 'nt', 'native library not available')
    def test_junction_turn_speed_limits_only_the_turn_connectors(self):
        from .evaluate_location_state import generate_model, load_library
        from .evaluate_turn_encodings import FIXTURE, allowed_sections_heap

        config = json.loads((FIXTURE / 'expanded_config.json').read_text())['_config_vehlen=9_vehwidth=9']
        # Car 0 may only turn right (0 -> 3), car 1 only drive straight (2 -> 3). 6 m/s are 12 model units per step.
        config = dict(config, NONEGOS=2, NONEGO_ALLOWED_SECTIONS=allowed_sections_heap({0: [0, 3], 1: [2, 3]}))
        library = load_library()
        limits = lambda model: dict(re.findall(r'next\((veh___6\d9___)\.v\) <= (\d+)', model))
        self.assertEqual(limits(generate_model(library, config, compact=True)), {'veh___609___': '40', 'veh___619___': '40'})
        slow = generate_model(library, dict(config, UCD_JUNCTION_TURN_MAX_SPEED=6), compact=True)
        self.assertEqual(limits(slow), {'veh___609___': '12', 'veh___619___': '40'})
        # An observed overspeed on the turn must decrease towards the same limit.
        self.assertIn('veh___609___.v > 12 & next(veh___609___.v) < veh___609___.v', ' '.join(slow.split()))

    @unittest.skipUnless(Path('bin/VFM_MAIN_LIB.dll' if os.name == 'nt' else 'lib/libvfm.so').exists()
                         and Path('external/win32/nuXmv.exe' if os.name == 'nt' else 'external/linux64/nuXmv').exists(),
                         'native library or nuXmv not available')
    def test_junction_turn_entry_tolerates_only_unavoidable_overspeed(self):
        from .evaluate_location_state import generate_model, load_library
        from .evaluate_turn_encodings import FIXTURE, allowed_sections_heap
        from .persistent_solver import PersistentSolverPool

        config = json.loads((FIXTURE / 'expanded_config.json').read_text())['_config_vehlen=9_vehwidth=9']
        config = dict(config, NONEGOS=2, NONEGO_ALLOWED_SECTIONS=allowed_sections_heap({0: [0, 3], 1: [2, 3]}),
                      UCD_JUNCTION_TURN_MAX_SPEED=6)
        generated = generate_model(load_library(), config, compact=True)
        rule = re.search(r'VAR veh___609___\.only_full_braking_0_to_3 : boolean;.*?TRANS .*?;', generated, re.S).group()
        connector = 'veh___609___.is_traversing_from_sec_0_to_sec_3'
        model = ('MODULE EnvModel\nVAR cnt : integer;\nINIT cnt = 0;\nTRANS next(cnt) = cnt + 1;\nDEFINE a_min := -3;\n'
                 f'VAR veh___609___.v : integer;\nVAR {connector} : 0..1;\nINIT {connector} = 0;\n'
                 'TRANS next(veh___609___.v) >= veh___609___.v - 3 & next(veh___609___.v) <= veh___609___.v + 3;\n' + rule)
        with TemporaryDirectory() as folder:
            package = Path(folder)
            (package / 'EnvModel.smv').write_text(model)
            pool = PersistentSolverPool('external')
            self.addCleanup(pool.close)

            def can_enter(start, step, speed):
                (package / 'main.smv').write_text(
                    '#include "EnvModel.smv"\nMODULE main\nVAR env : EnvModel;\n'
                    f'-- INIT CONSTRAINTS\nINIT env.veh___609___.v = {start};\n-- EO INIT CONSTRAINTS\n'
                    f'VAR before : 0..1;\nASSIGN next(before) := env.{connector};\n'
                    f'INVARSPEC !(env.cnt = {step} & before = 0 & env.{connector} = 1 & env.veh___609___.v = {speed});\n')
                output = pool.check(package, f'msat_check_invar_bmc -i -a falsification -k {step}')
                self.assertTrue('is false' in output or 'no counterexample found' in output, output)
                return 'is false' in output

            # The limit is 12 units per step, full braking is 3 per step.
            self.assertTrue(can_enter(20, 2, 14))
            self.assertFalse(can_enter(20, 2, 15))
            self.assertFalse(can_enter(17, 3, 14))  # only reachable by accelerating first
            self.assertTrue(can_enter(17, 3, 12))

    @unittest.skipUnless(Path('lib/libvfm.so').exists() and os.name != 'nt', 'native library not available')
    def test_junction_model_connector_lengths_follow_the_simulations_lanes(self):
        from .evaluate_location_state import generate_model, load_library
        from .evaluate_turn_encodings import FIXTURE

        config = json.loads((FIXTURE / 'expanded_config.json').read_text())['_config_vehlen=9_vehwidth=9']
        model = generate_model(load_library(), config, compact=True)
        constants = {(int(a), int(b), int(lane)): int(value) for a, b, lane, value in
                     re.findall(r'arclength_from_sec_(\d)_to_sec_(\d)_on_lane_(\d) := (\d+);', model)}
        junction = self.junction_geometry()
        for name, (origin, target) in (('c01', (0, 1)), ('c03', (0, 3)), ('c23', (2, 3)), ('c21', (2, 1))):
            self.assertEqual([constants[origin, target, lane] for lane in range(3)],
                             [junction.model_length_units(name, lane) for lane in range(3)], name)

    def test_junction_zone_overlay_shows_the_zones_of_the_planned_positions(self):
        from .evaluate_turn_encodings import allowed_sections_heap
        from .junction_zone_overlay import ZoneOverlay
        from .junction_zones import zone_block

        routes = {0: (0, 1), 1: (2, 1)}
        config = dict(self.junction_geometry_config(), NONEGOS=2, NONEGO_ALLOWED_SECTIONS=allowed_sections_heap(routes))
        model = ''.join(f'VAR veh___6{i}9___.{flag} : 0..1;\n' for i, (a, b) in routes.items()
                        for flag in (f'is_on_sec_{a}', f'is_on_sec_{b}', f'is_traversing_from_sec_{a}_to_sec_{b}'))
        junction = self.junction_geometry()
        zones = zone_block(model, junction, 4)[0]
        overlay = ZoneOverlay(config, model + zones)
        at = lambda seclet, lane, position: tuple(junction.pose_along(seclet, lane, [position])[0][0])

        seclet, lane, position, heading, distance = overlay.locate(1, at('c21', 2, 40))
        self.assertEqual((seclet, lane, position), ('c21', 2, 40))
        self.assertLess(distance, 1e-6)
        direction = junction.pose_along('c21', 2, [40])[1][0]
        self.assertAlmostEqual(heading, helper.math.atan2(direction[1], direction[0]))

        # Merging cars close each other's lanes; a car far from the junction closes nothing.
        self.assertEqual({car for car, _ in overlay.blocked_areas([at('c01', 2, 110), at('c21', 2, 85)])}, {0, 1})
        self.assertEqual({car for car, _ in overlay.blocked_areas([at('s0', 2, 10), at('c21', 2, 85)])}, {1})
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'EnvModel.smv'
            self.assertIsNone(ZoneOverlay.load(config, path))
            path.write_text(model)
            self.assertIsNone(ZoneOverlay.load(config, path))

    def test_overlapping_collision_zones_of_different_cars_blend(self):
        import pygame
        from highway_env.road.graphics import WorldSurface
        from highway_env.vehicle.graphics import VehicleGraphics

        args = self.parse_driver_options('--legacy_car_boxes', '--hide_trajectories', '--hide_pure_pursuit')
        state = helper.VizState()
        square = lambda low, high: [(low, 0), (high, 0), (high, 10), (low, 10)]
        red, blue = (200, 0, 0), (0, 0, 255)
        state.zones_to_draw = [(square(0, 20), red), (square(5, 20), red), (square(10, 30), blue)]
        vehicle = SimpleNamespace(position=[500, 500], speed=0)
        vehicle.road = SimpleNamespace(vehicles=[vehicle])
        surface = WorldSurface((400, 200), 0, pygame.Surface((400, 200)))
        surface.scaling, surface.origin = 10, [0, 0]
        surface.fill((100, 100, 100))
        with patch.object(VehicleGraphics, 'display', classmethod(Mock())), patch.object(VehicleGraphics, 'get_color'):
            helper.install_vehicle_graphics_patches(args, state)
            VehicleGraphics.display(vehicle, surface, offscreen=True)
        once, twice, both, other = (tuple(surface.get_at((x * 10, 50)))[:3] for x in (2, 7, 15, 25))
        self.assertEqual(once, twice)
        self.assertEqual(tuple(surface.get_at((350, 50)))[:3], (100, 100, 100))
        self.assertGreater(both[0], other[0])  # more red than the blue zone alone
        self.assertGreater(both[2], once[2])   # more blue than the red zone alone

    def test_unwritable_debug_plot_does_not_stop_the_run(self):
        from . import morty_debug_plots as plots

        with TemporaryDirectory() as folder, patch('builtins.print') as output:
            (Path(folder) / 'locked.pdf').mkdir()  # Opening a directory for writing fails on every platform.
            plots.plot_cex_lengths_cumulative({0: [3, 2]}, str(Path(folder) / 'locked.pdf'))
            self.assertIn('could not write debug plot', output.call_args.args[0])
            plots.plot_cex_lengths_cumulative({0: [3, 2]}, str(Path(folder) / 'free.pdf'))
            self.assertGreater((Path(folder) / 'free.pdf').stat().st_size, 0)

    def test_junction_zone_installation_uses_the_generated_routes_and_vehicle_size(self):
        from . import junction_zones as zones
        from .evaluate_turn_encodings import allowed_sections_heap

        def model(routes):
            return ''.join(f'VAR veh___6{i}9___.{flag} : 0..1;\n' for i, (a, b) in routes.items()
                           for flag in (f'is_on_sec_{a}', f'is_on_sec_{b}', f'is_traversing_from_sec_{a}_to_sec_{b}'))

        with TemporaryDirectory() as folder:
            path = Path(folder) / 'EnvModel.smv'
            routes = {0: (0, 1), 1: (2, 3)}
            config = dict(self.junction_geometry_config(), NONEGOS=2, COMPACT_LOCATION_STATE=True,
                          NONEGO_ALLOWED_SECTIONS=allowed_sections_heap(routes), _CACHED_PATH=folder)
            path.write_text(model(routes))
            zones.install_junction_zones(path, config)
            self.assertEqual(path.read_text(), model(routes))

            routes[1] = (2, 1)
            config['NONEGO_ALLOWED_SECTIONS'] = allowed_sections_heap(routes)
            with self.assertRaisesRegex(ValueError, 'vehicle 1'):
                zones.install_junction_zones(path, config)
            path.write_text(model(routes))
            zones.install_junction_zones(path, config)
            large = path.read_text()
            self.assertIn('INVAR cnt = 0 | !veh_0_and_veh_1_zone_c01_c21;', large)
            self.assertIn('INVAR cnt = 0 | !veh_0_and_veh_1_zone_s1_c21;', large)
            with patch.object(zones, 'zone_block', side_effect=AssertionError('unexpected regeneration')):
                zones.install_junction_zones(path, config)
                self.assertEqual(path.read_text(), large)
                path.write_text(model(routes))
                zones.install_junction_zones(path, config)
                self.assertEqual(path.read_text(), large)
            zones.install_junction_zones(path, dict(config, VEHICLE_LENGTH=5, VEHICLE_WIDTH=232))
            small = path.read_text()
            self.assertNotEqual(small, large)
            self.assertEqual(small.count(zones.ZONE_HEADER), 1)

    @unittest.skipUnless(Path('external/win32/nuXmv.exe' if os.name == 'nt' else 'external/linux64/nuXmv').exists(),
                         'nuXmv not available')
    def test_junction_zones_exclude_a_merge_in_the_solver_not_the_observation(self):
        from .junction_zones import install_junction_zones
        from .persistent_solver import PersistentSolverPool

        # Two cars on c01 and c21 at the merge. Start in conflict; try to stay there or move apart.
        model = 'MODULE EnvModel\nVAR cnt : integer;\nINIT cnt = 0;\nTRANS next(cnt) = cnt + 1;\n'
        for car, source, position in ((0, 0, 110), (1, 2, 85)):
            prefix = f'veh___6{car}9___.'
            model += (f'VAR {prefix}is_on_sec_{source} : 0..1;\nVAR {prefix}is_on_sec_1 : 0..1;\n'
                      f'VAR {prefix}is_traversing_from_sec_{source}_to_sec_1 : 0..1;\n'
                      f'INVAR {prefix}is_traversing_from_sec_{source}_to_sec_1 = 1;\n'
                      f'DEFINE {prefix}lane_coordinate := 2;\nVAR {prefix}abs_pos : integer;\n'
                      f'INIT {prefix}abs_pos = {position};\n')
        config = dict(self.junction_geometry_config(), NONEGOS=2, COMPACT_LOCATION_STATE=True,
                      NONEGO_ALLOWED_SECTIONS='@(@(0)@@(@(0)@@(1)@)@)@@(@(1)@@(@(2)@@(1)@)@)@')
        with TemporaryDirectory() as folder:
            package = Path(folder)
            path = package / 'EnvModel.smv'
            path.write_text(model)
            pool = PersistentSolverPool('external')
            self.addCleanup(pool.close)

            def check(position):
                (package / 'main.smv').write_text(
                    '#include "EnvModel.smv"\nMODULE main\nVAR env : EnvModel;\n'
                    '-- INIT CONSTRAINTS\nINIT env.veh___619___.abs_pos = 85;\n-- EO INIT CONSTRAINTS\n'
                    f'INVARSPEC !(env.cnt = 1 & env.veh___609___.abs_pos = {position} & env.veh___619___.abs_pos = 85);\n')
                return pool.check(package, 'msat_check_invar_bmc -i -a falsification -k 1')

            self.assertIn('is false', check(110))
            install_junction_zones(path, config)
            self.assertIn('no counterexample found', check(110))
            self.assertIn('is false', check(0))

    def test_turn_evaluator_mirrors_lanes_and_emits_zones_only_for_alive_flags(self):
        from .evaluate_turn_encodings import (mirror_connector_lanes, remove_turn_ban, route_variable_block,
                                              summarise_results, zone_block)

        # lanes=raw: the constants of the template before its lane fix.
        constants = ''.join(f'arclength_from_sec_{a}_to_sec_{b}_on_lane_{lane} := {value};\n'
                            for (a, b), values in {(0, 1): [120, 120, 120], (0, 3): [68, 92, 116]}.items()
                            for lane, value in enumerate(values))
        mirrored = mirror_connector_lanes(constants)
        self.assertIn('arclength_from_sec_0_to_sec_3_on_lane_0 := 116;', mirrored)
        self.assertIn('arclength_from_sec_0_to_sec_3_on_lane_2 := 68;', mirrored)
        self.assertIn('arclength_from_sec_0_to_sec_1_on_lane_1 := 120;', mirrored)

        # Car 0 may use both exits, car 1 only its straight road, car 2 only the turn road of car 0.
        model = '\n'.join(f'VAR veh___6{car}9___.{flag} : 0..1;' for car, flags in {
            0: ['is_on_sec_0', 'is_on_sec_1', 'is_on_sec_3', 'is_traversing_from_sec_0_to_sec_1',
                'is_traversing_from_sec_0_to_sec_3'],
            1: ['is_on_sec_2', 'is_on_sec_3', 'is_traversing_from_sec_2_to_sec_3'],
            2: ['is_on_sec_0', 'is_on_sec_3', 'is_traversing_from_sec_0_to_sec_3']}.items() for flag in flags)
        text, stats = zone_block(model, self.junction_geometry(), 1, 'conn')
        pairs = set(re.findall(r'DEFINE veh_(\d)_and_veh_(\d)_zone_(\w+?)_(c\d\d) :=', text))
        # c01 x c03 for the cars on them, c03 x c23 for the turn and the straight road of the other parity, and
        # c03 x c03 for the two cars on the tight turn (neighbouring lanes overlap although their centres are apart).
        self.assertEqual(pairs, {('0', '2', 'c01', 'c03'), ('0', '1', 'c03', 'c23'), ('2', '1', 'c03', 'c23'),
                                 ('0', '2', 'c03', 'c03')})
        self.assertIn('INVAR cnt = 0 | !veh_0_and_veh_2_zone_c03_c03;', text)
        self.assertEqual(stats['pairs'], len(pairs))
        # Cars 0 and 2 can both be on the tight turn: the same-lane spacing band covers the corners that stick out
        # beyond the model's one-vehicle-length spacing rule; car 1 has no flag for that connector.
        self.assertEqual(stats['spacing'], 1)
        band = re.search(r'DEFINE veh_0_and_veh_2_spacing_c03 := (.*);', text).group(1)
        self.assertIn('veh___609___.is_traversing_from_sec_0_to_sec_3 = 1', band)
        self.assertIn('veh___629___.lane_coordinate = 4 & abs(veh___609___.abs_pos - veh___629___.abs_pos) <= 6', band)
        self.assertIn('INVAR cnt = 0 | !veh_0_and_veh_2_spacing_c03;', text)
        self.assertNotIn('spacing_c01', text)  # the straight connectors need no band
        self.assertTrue(re.search(r'DEFINE veh_0_zone_c01_l0_\d+_\d+ := veh___609___\.is_traversing_from_sec_0_to_sec_1 = 1 '
                                  r'& veh___609___\.lane_coordinate = 0 & veh___609___\.abs_pos > \d+ '
                                  r'& veh___609___\.abs_pos < \d+;', text))
        flags = route_variable_block(model)
        self.assertIn('FROZENVAR veh___609___.route_turn : 0 .. 1;', flags)
        self.assertNotIn('veh___619___.route_turn', flags)
        self.assertEqual(remove_turn_ban('a\nINVAR env.veh___609___.is_traversing_from_sec_0_to_sec_3 = 0 & '
                                         'env.veh___609___.is_traversing_from_sec_2_to_sec_1 = 0;\nb\n'), 'a\nb\n')
        results = [{'base': {'seconds': 10.0}, 'z': {'seconds': 20.0, 'overlaps': 0}, 'n': {'seconds': 30.0, 'overlaps': 5}},
                   {'base': {'seconds': 10.0}, 'z': {'seconds': 10.0, 'overlaps': 0}, 'n': {'note': 'same as base'}}]
        summary = summarise_results(results, ['z', 'n'], ['a', 'b'], zone_variants=['z'])
        self.assertAlmostEqual(summary['ratios']['z'], 1.5)
        self.assertAlmostEqual(summary['ratios']['n'], 3.0)
        self.assertEqual((summary['overlaps']['n'], summary['overlap_violations']), (5, []))
        results[0]['z']['overlaps'] = 2
        self.assertEqual(summarise_results(results, ['z'], [], zone_variants=['z'])['overlap_violations'], ['z'])

    def test_turn_evaluator_gives_the_two_turn_pair_its_own_box_count(self):
        from .evaluate_turn_encodings import SLIVER_PAIR, parse_variant, zone_block

        # Car 0 may take the right turn 0 -> 3 and car 1 the left turn 2 -> 1; their boxes touch in a thin diagonal.
        model = '\n'.join(f'VAR veh___6{car}9___.{flag} : 0..1;' for car, flags in {
            0: ['is_on_sec_0', 'is_on_sec_3', 'is_traversing_from_sec_0_to_sec_3'],
            1: ['is_on_sec_2', 'is_on_sec_1', 'is_traversing_from_sec_2_to_sec_1']}.items() for flag in flags)
        junction = self.junction_geometry()

        def boxes(**options):
            text = zone_block(model, junction, 1, 'conn', **options)[0]
            return re.search(r'DEFINE veh_0_and_veh_1_zone_c03_c21 := (.*);', text).group(1).count(' | ') + 1

        self.assertEqual(boxes(), 1)
        self.assertGreater(boxes(pair_parts={SLIVER_PAIR: 8}), 1)
        self.assertEqual(parse_variant('x=zones=1,sliver=16')[1]['sliver'], '16')
        with self.assertRaises(ValueError):
            parse_variant('x=zones=1,sliver=0')

    def test_junction_witness_traces_use_their_own_main_file(self):
        from .junction_conflict_geometry import trace_main

        with TemporaryDirectory() as folder:
            folder = Path(folder)
            self.assertEqual(trace_main(folder / 'trace_q1.txt'), folder / 'main.smv')
            (folder / 'main_q1.smv').write_text('INIT x;')
            self.assertEqual(trace_main(folder / 'trace_q1.txt'), folder / 'main_q1.smv')
            self.assertEqual(trace_main(folder / 'trace_q2.txt'), folder / 'main.smv')

    def test_json_run_settings_preserve_legacy_defaults(self):
        self.assertEqual(helper.load_run_settings({}), {
            'start_seed': 0, 'steps_per_run': 300, 'heading_adaptation': -0.5,
            'allow_blind_steps': 1, 'allow_crashed_steps': 1, 'min_iterations': 2,
            'mc_selection': 'all', 'shortcut_bmc_slack': None, 'shortcut_probe_points': 0,
            'persistent_solver': False, 'steer_every_frame': False, 'junction_batch_recycling': False,
            'junction_recycle_reaction_time': 1.0, 'junction_recycle_clearance': 5.0,
            'junction_recycle_junction_margin': 5.0, 'junction_recycle_preferred_offset': 20.0,
        })
        settings = helper.load_run_settings({'UCD_MC_SELECTION': 'priority', 'UCD_START_SEED': 7,
                                             'UCD_ALLOW_BLIND_STEPS': 0, 'UCD_MIN_ITERATIONS': 0})
        self.assertEqual(settings['mc_selection'], 'priority')
        self.assertEqual(settings['start_seed'], 7)
        self.assertEqual(settings['allow_blind_steps'], 0)
        self.assertEqual(settings['min_iterations'], 0)
        settings = helper.load_run_settings({'UCD_JUNCTION_RECYCLE_JUNCTION_MARGIN': -3.0,
                             'UCD_JUNCTION_RECYCLE_PREFERRED_OFFSET': -5.0})
        self.assertEqual(settings['junction_recycle_junction_margin'], -3.0)
        self.assertEqual(settings['junction_recycle_preferred_offset'], -5.0)

    def test_json_run_settings_reject_invalid_values(self):
        for key, value in [('UCD_MC_SELECTION', 'unknown'), ('UCD_MC_SELECTION', None),
                           ('UCD_START_SEED', True), ('UCD_START_SEED', -1),
                           ('UCD_START_SEED', 1.5), ('UCD_START_SEED', '7'),
                           ('UCD_STEPS_PER_RUN', -1),
                           ('UCD_ALLOW_BLIND_STEPS', 1.5), ('UCD_MIN_ITERATIONS', '0'),
                           ('UCD_HEADING_ADAPTATION', float('nan')),
                           ('UCD_HEADING_ADAPTATION', float('inf')),
                           ('UCD_HEADING_ADAPTATION', False),
                           ('UCD_JUNCTION_BATCH_RECYCLING', 1),
                           ('UCD_STEER_EVERY_FRAME', 1),
                           ('UCD_JUNCTION_RECYCLE_REACTION_TIME', -0.5),
                           ('UCD_JUNCTION_RECYCLE_CLEARANCE', float('nan')),
                           ('UCD_JUNCTION_RECYCLE_CLEARANCE', True),
                           ('UCD_JUNCTION_RECYCLE_JUNCTION_MARGIN', float('inf')),
                           ('UCD_JUNCTION_RECYCLE_JUNCTION_MARGIN', True),
                           ('UCD_JUNCTION_RECYCLE_PREFERRED_OFFSET', float('nan'))]:
            with self.subTest(key=key, value=value), self.assertRaisesRegex(ValueError, key):
                helper.load_run_settings({key: value})

    def test_priority_selector_prefers_larger_boxes_despite_cost_history(self):
        selector = helper.MCConfigSelector(16, policy='priority')
        selector.record(0, False, False, 100)
        selector.record(15, False, True, 0.01)
        self.assertEqual(list(selector.queries(0, None)), [(index, None) for index in range(16)])
        queries = list(selector.queries(4, 5))
        self.assertEqual(set(queries), {(index, None) for index in range(16)}
                         | {(index, point) for index in range(6) for point in range(4)})

    def parse_driver_options(self, *options, template=None):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        plotting_start = next(index for index, node in enumerate(module.body)
                              if isinstance(node, ast.If) and ast.unparse(node.test) == 'not args.live')
        namespace = {'__package__': 'morty',
                     'open': mock_open(read_data=json.dumps({'#TEMPLATE': template or {}}))}
        with (
            patch('sys.argv', ['morty', *options]),
            patch('shutil.which', return_value='/usr/bin/timeout'),
            patch.object(helper, 'load_morty_config', return_value={'#TEMPLATE': template or {}}),
        ):
            exec(compile(ast.Module(body=module.body[:plotting_start], type_ignores=[]),
                         '<driver options>', 'exec'), namespace)
        return namespace['args']

    def test_plain_live_mode_remains_headless(self):
        for options in [('--live',), ('--live', '--headless')]:
            with self.subTest(options=options):
                args = self.parse_driver_options(*options)
                self.assertTrue(args.headless)
                self.assertFalse(args.force_head)
                self.assertFalse(args.force_snapshots)
                self.assertEqual(args.mc_selection, 'all')

    def test_road_zoom_options(self):
        self.assertEqual(self.parse_driver_options().zoom_to_roads, -1)
        for value in (-2.0, -0.5, 0.5, 1.0, 2.0):
            self.assertEqual(self.parse_driver_options(
                template={'UCD_VISU_ZOOM_TO_ROADS': value}).zoom_to_roads, value)
        for option in ('--fit_roads', '--fit-roads', '--zoom_to_roads=2', '--zoom-to-roads=2'):
            with self.subTest(option=option), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                self.parse_driver_options(option)

    def test_camera_padding_options(self):
        self.assertEqual(self.parse_driver_options().camera_padding, helper.CAMERA_PADDING_M)
        for value in (0, 2, 2.5):
            self.assertEqual(self.parse_driver_options(
                template={'UCD_VISU_CAMERA_PADDING_M': value}).camera_padding, value)
        for value in ('-1', 'nan', 'inf', '-inf', 'invalid'):
            with self.subTest(value=value), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                self.parse_driver_options(f'--camera_padding={value}')
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            self.parse_driver_options('--camera_padding=2')

    def test_road_zoom_preserves_center_and_scales_fit(self):
        import numpy as np

        surface = SimpleNamespace(get_width=lambda: 400, get_height=lambda: 200)
        bounds = {'xmin': 10, 'ymin': 20, 'xmax': 110, 'ymax': 70}
        for zoom in (0.5, 1.0, 2.0):
            helper.set_world_surface_camera(surface, bounds, zoom)
            self.assertAlmostEqual(surface.scaling, 4 * zoom)
            np.testing.assert_allclose(surface.origin + np.array([400, 200]) / (2 * surface.scaling), [60, 45])

    def test_road_zoom_applies_only_to_loaded_background(self):
        import highway_env
        import numpy as np
        import pygame
        from highway_env.road.graphics import RoadGraphics, WorldSurface

        image = pygame.Surface((10, 10))
        bg_state = {'image': image, 'converted': False}
        road = SimpleNamespace(vehicles=[object()])
        env = SimpleNamespace(unwrapped=SimpleNamespace(road=road))
        scene = {'xmin': 10, 'ymin': 20, 'xmax': 110, 'ymax': 70}
        with patch.object(WorldSurface, 'move_display_window_to', WorldSurface.move_display_window_to), \
             patch.object(WorldSurface, '_morty_camera_patched', False, create=True), \
             patch.object(RoadGraphics, '_morty_bg_patched', True, create=True), \
             patch.object(highway_env, '_display_env', None, create=True), \
             patch.object(highway_env, '_morty_bg_state', None, create=True), \
             patch.object(highway_env, '_morty_bg_num_lanes', None, create=True), \
             patch.object(highway_env, '_morty_bg_zoom', None, create=True), \
             patch.object(highway_env, '_morty_camera_settings', {}, create=True), \
             patch.object(helper, 'get_road_world_rect', return_value=(0, 0, 100, 50)), \
             patch.object(helper, 'get_background_content_pixel_bbox', return_value=(0, 0, 10, 10)), \
             patch.object(helper, 'get_background_content_world_rect', return_value=(0, 0, 100, 50)), \
             patch.object(helper, 'get_scene_bounding_box', return_value=scene):
            for zoom in (0.5, 1.0, 2.0):
                helper.install_world_surface_patches(bg_state, 2, road_zoom=zoom)
                highway_env._display_env = env
                surface = WorldSurface((400, 200), 0, pygame.Surface((400, 200)))
                surface.move_display_window_to([0, 0])
                self.assertAlmostEqual(surface.scaling, 200 / 110 * zoom)
                np.testing.assert_allclose(surface.origin + np.array([400, 200]) / (2 * surface.scaling), [50, 25])
                road.vehicles = []
                surface.move_display_window_to([0, 0])
                self.assertAlmostEqual(surface.scaling, 200 / 110 * zoom)
                road.vehicles = [object()]

            bg_state['image'] = None
            surface = WorldSurface((400, 200), 0, pygame.Surface((400, 200)))
            surface.move_display_window_to([0, 0])
            self.assertAlmostEqual(surface.scaling, 200 / 110)
            np.testing.assert_allclose(surface.origin + np.array([400, 200]) / (2 * surface.scaling), [60, 45])
            bg_state['image'] = image
            surface.move_display_window_to([0, 0])
            self.assertAlmostEqual(surface.scaling, 2 * 200 / 110)
            np.testing.assert_allclose(surface.origin + np.array([400, 200]) / (2 * surface.scaling), [50, 25])

            for zoom in (-0.5, -2.0):
                helper.install_world_surface_patches(bg_state, 2, road_zoom=zoom, camera_settings={
                    'padding': 5, 'transition_hold_frames': 0, 'transition_alpha': 0.5})
                highway_env._display_env = env
                surface = WorldSurface((400, 200), 0, pygame.Surface((400, 200)))
                surface.move_display_window_to([0, 0])
                self.assertAlmostEqual(surface.scaling, 200 / 60 * abs(zoom))
                np.testing.assert_allclose(surface.origin + np.array([400, 200]) / (2 * surface.scaling), [60, 45])
                self.assertEqual(surface._morty_camera_framing.transition_hold_frames, 0)
                self.assertEqual(surface._morty_camera_framing.transition_alpha, 0.5)
                road.vehicles = []
                surface.move_display_window_to([0, 0])
                self.assertAlmostEqual(surface.scaling, 200 / 60 * abs(zoom))
                road.vehicles = [object()]

    def test_selective_planning_is_available_in_both_modes(self):
        for policy in ['adaptive', 'priority']:
            for options in [(), ('--live',), ('--record_video',)]:
                template = {'UCD_MC_SELECTION': policy, 'UCD_PERSISTENT_SOLVER': True}
                with self.subTest(policy=policy, options=options):
                    args = self.parse_driver_options(*options, template=template)
                    self.assertEqual(args.mc_selection, policy)
                    self.assertTrue(args.persistent_solver)
            with self.subTest(policy=policy, options='dryrun'), contextlib.redirect_stderr(io.StringIO()), \
                 self.assertRaises(SystemExit):
                self.parse_driver_options('--dryrun', template=template)

    def test_behavior_settings_cannot_be_overridden_by_cli(self):
        for option, value in [('--mc_selection', 'adaptive'), ('--start_seed', '7'),
                              ('--steps_per_run', '3'), ('--heading_adaptation', '0'),
                              ('--allow_blind_steps', '0'), ('--allow_crashed_steps', '0'),
                              ('--min_iterations', '0'), ('-s', '3'),
                              ('-a', '0'), ('-b', '0'), ('-c', '0')]:
            with self.subTest(option=option), contextlib.redirect_stderr(io.StringIO()), \
                 self.assertRaises(SystemExit):
                self.parse_driver_options('--live', option, value)

    def test_driver_applies_json_run_settings(self):
        template = {'UCD_START_SEED': 7, 'UCD_STEPS_PER_RUN': 17, 'UCD_HEADING_ADAPTATION': 1.25,
                    'UCD_ALLOW_BLIND_STEPS': 0, 'UCD_ALLOW_CRASHED_STEPS': 0,
                    'UCD_MIN_ITERATIONS': 0, 'UCD_MC_SELECTION': 'priority'}
        args = self.parse_driver_options('--live', template=template)
        for name, value in helper.load_run_settings(template).items():
            self.assertEqual(getattr(args, name), value)

    def test_run_count_is_cli_only(self):
        template = {'UCD_NUM_RUNS': 3, 'UCD_START_SEED': 7}
        self.assertEqual(self.parse_driver_options('--live', template=template).num_runs, 100)
        for option in ['--num_runs', '-n']:
            with self.subTest(option=option):
                args = self.parse_driver_options('--live', option, '2', template=template)
                self.assertEqual(args.num_runs, 2)
                self.assertEqual(args.start_seed, 7)
        self.assertEqual(self.parse_driver_options('--live', '-n', '0').num_runs, 0)
        for value in ['-1', '1.5', 'invalid']:
            with self.subTest(value=value), contextlib.redirect_stderr(io.StringIO()), \
                 self.assertRaises(SystemExit):
                self.parse_driver_options('--live', '--num_runs', value)

    def test_scheduler_start_seed_preserves_run_ids_and_skips(self):
        scheduler = helper.RunScheduler('', 2, False, persist=False, start_seed=7)
        self.assertEqual(next(scheduler), (0, 7))
        self.assertEqual(next(scheduler), (0, 8))
        scheduler.commit()
        self.assertEqual(next(scheduler), (1, 9))
        scheduler.commit()
        with self.assertRaises(StopIteration):
            next(scheduler)
        self.assertEqual(next(helper.RunScheduler('', 1, False, persist=False)), (0, 0))

    def test_scheduler_replay_prefers_recorded_seeds(self):
        with TemporaryDirectory() as folder:
            scheduler = helper.RunScheduler(folder, 1, False, start_seed=7)
            self.assertEqual(next(scheduler), (0, 7))
            scheduler.commit()
            replay = helper.RunScheduler(folder, 1, True, start_seed=20)
            self.assertEqual(list(replay), [(0, 7)])
        with patch.object(helper, 'load_run_seed_pairs', return_value=[]):
            replay = helper.RunScheduler('', 2, True, start_seed=7)
            self.assertEqual(list(replay), [(0, 7), (1, 8)])

    def test_mc_cycle_timing_sums_queries_and_excludes_gaps(self):
        state = helper.VizState()
        self.assertIsNone(state.last_mc_ms)
        state.begin_mc_cycle()
        with patch.object(helper, 'perf_counter', side_effect=[1.0, 1.025, 5.0, 5.075]):
            with state.measure_mc_query(config_name='first'):
                pass
            with state.measure_mc_query(config_name='second'):
                pass
        state.finish_mc_cycle()
        self.assertAlmostEqual(state.last_mc_ms, 100.0)
        self.assertAlmostEqual(state.mc_config_seconds['first'], 0.025)
        self.assertAlmostEqual(state.mc_config_seconds['second'], 0.075)
        state.begin_mc_cycle()
        self.assertEqual(state.mc_config_seconds, {})
        self.assertAlmostEqual(state.last_mc_ms, 100.0)
        with patch.object(helper, 'perf_counter', side_effect=[10.0, 10.04]):
            with state.measure_mc_query():
                pass
        state.finish_mc_cycle()
        self.assertAlmostEqual(state.last_mc_ms, 40.0)
        state.begin_mc_cycle()
        state.finish_mc_cycle()
        self.assertEqual(state.last_mc_ms, 0.0)

    def test_status_is_inactive_without_a_visible_viewer(self):
        for viewer in [None, SimpleNamespace(offscreen=True),
                       SimpleNamespace(offscreen=False, enabled=False)]:
            with self.subTest(viewer=viewer), patch.dict('sys.modules', {'pygame': None}):
                state = helper.VizState()
                env = SimpleNamespace(unwrapped=SimpleNamespace(viewer=viewer))
                state.attach_status(env)
                state.set_status(env, 'MC pipeline running', mc_running=True)
                self.assertEqual(state.status, '')
                self.assertFalse(state.mc_running)

    def test_status_shows_run_and_seed_on_redraw_and_snapshot(self):
        import pygame

        pygame.font.init()
        try:
            state = helper.VizState()
            viewer = SimpleNamespace(screen=pygame.Surface((800, 180)))
            state._status_viewer = viewer
            state._status_font = Mock(wraps=pygame.font.Font(None, 22))
            state.run_id, state.seed = 0, 7
            state.status = 'Cycle 1 | Preparing inputs'
            state._draw_status(viewer, refresh=False)
            state._status_font.render.assert_called_with(
                'Run 0 | Seed 7 | Cycle 1 | Preparing inputs', True, (25, 30, 35))

            state.run_id, state.seed = 0, 8
            state.status = ''
            state._draw_status(viewer, refresh=False, surface=pygame.Surface((800, 180)))
            state._status_font.render.assert_called_with('Run 0 | Seed 8', True, (25, 30, 35))
        finally:
            pygame.font.quit()

    def test_run_banner_context_updates_on_retry(self):
        tree = ast.parse(Path('morty/morty.py').read_text())
        run_loop = next(node for node in tree.body
                        if isinstance(node, ast.For) and ast.unparse(node.target) == '(run_id, seedo)')
        setup = compile(ast.Module(body=run_loop.body[:4], type_ignores=[]), '<run banner setup>', 'exec')
        state = helper.VizState()
        for seed in (7, 8):
            state.status = 'Previous phase'
            state.mc_running = True
            exec(setup, {'viz_state': state, 'run_id': 0, 'seedo': seed,
                        'persistent_pool': None})
            self.assertEqual((state.run_id, state.seed, state.status, state.mc_running), (0, seed, '', False))

    def test_status_is_painted_immediately_and_survives_redrawing(self):
        import pygame

        with patch.dict('os.environ', {'SDL_VIDEODRIVER': 'dummy'}):
            pygame.display.init()
            pygame.font.init()
            try:
                screen = pygame.display.set_mode((400, 180))
                viewer = SimpleNamespace(screen=screen, offscreen=False, enabled=True,
                                         display=Mock(side_effect=lambda: screen.fill((0, 0, 0))))
                env = SimpleNamespace(unwrapped=SimpleNamespace(viewer=viewer))
                state = helper.VizState()
                state.attach_status(env)
                with patch.object(pygame.display, 'update') as update:
                    state.set_status(env, 'Cycle 1 | MC pipeline running', mc_running=True)
                    update.assert_called_once()
                    self.assertEqual(tuple(screen.get_at((0, 0)))[:3], (255, 221, 92))
                    viewer.display()
                    self.assertEqual(tuple(screen.get_at((0, 0)))[:3], (255, 221, 92))
                    self.assertEqual(tuple(screen.get_at((0, 40)))[:3], (0, 0, 0))
                    state.set_status(env, 'Cycle 1 | Rendering road')
                    self.assertFalse(state.mc_running)
                    self.assertEqual(tuple(screen.get_at((0, 0)))[:3], (229, 235, 239))
                    state.last_mc_ms = 123.4
                    state.set_status(env, 'Cycle 1 | Rendering road background with a very long description')
                    timing = state._status_font.render('MC time: 123.4 ms', True, (25, 30, 35))
                    expected = pygame.Surface(timing.get_size())
                    expected.fill((229, 235, 239))
                    expected.blit(timing, (0, 0))
                    area = pygame.Rect(screen.get_width() - timing.get_width() - 8,
                                       (30 - timing.get_height()) // 2, *timing.get_size())
                    self.assertEqual(pygame.image.tobytes(screen.subsurface(area), 'RGB'),
                                     pygame.image.tobytes(expected, 'RGB'))
            finally:
                pygame.quit()

    def test_status_recreates_invalid_font_after_viewer_or_font_restart(self):
        import pygame

        with patch.dict('os.environ', {'SDL_VIDEODRIVER': 'dummy'}):
            pygame.init()
            try:
                state = helper.VizState()
                state.last_mc_ms = 123.4
                viewer = SimpleNamespace(screen=pygame.Surface((400, 160)))
                state._draw_status(viewer, refresh=False)
                font = state._status_font
                state._draw_status(viewer, refresh=False)
                self.assertIs(state._status_font, font)

                for new_viewer in [False, True]:
                    with self.subTest(new_viewer=new_viewer):
                        invalid_font = Mock()
                        invalid_font.render.side_effect = pygame.error('Invalid Font')
                        state._status_font = invalid_font
                        pygame.font.quit()
                        if new_viewer:
                            pygame.font.init()
                            viewer = SimpleNamespace(screen=pygame.Surface((400, 160)))
                        state._draw_status(viewer, refresh=False)
                        invalid_font.render.assert_not_called()
                        self.assertIsNot(state._status_font, invalid_font)
                        self.assertIs(state._status_viewer, viewer)
            finally:
                pygame.quit()

    def test_force_head_enables_only_the_live_window(self):
        args = self.parse_driver_options('--live', '--force_head')
        self.assertTrue(args.live)
        self.assertFalse(args.headless)
        self.assertTrue(args.hide_trajectories)
        self.assertTrue(args.hide_pure_pursuit)
        self.assertTrue(args.hide_planned_positions)
        self.assertFalse(args.record_video)
        self.assertFalse(args.detailed_archive)

    def test_mc_status_brackets_the_native_call_and_preserves_output(self):
        from ctypes import create_string_buffer, sizeof

        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        functions = [node for node in module.body if isinstance(node, ast.FunctionDef)
                     and node.name in ('show_sim_status', 'run_planning_script')] + self.mc_timeout_definitions(module)
        for dryrun, headless, description in [(False, False, 'full plan'),
                                              (False, False, 'shortcut 3'),
                                              (True, False, 'full plan'),
                                              (False, True, 'full plan')]:
            with self.subTest(dryrun=dryrun, headless=headless, description=description):
                state = helper.VizState()
                state.set_status = Mock()
                env = object()
                phase = 'Replaying trace' if dryrun else 'MC pipeline running'

                def native_call(script, result, size):
                    if headless:
                        state.set_status.assert_not_called()
                    else:
                        state.set_status.assert_called_once_with(
                            env, f'Cycle 5 | {phase} ({description})', mc_running=not dryrun)
                    self.assertEqual(script, b'original script')
                    return b'original output'

                library = SimpleNamespace(expandScript=Mock(side_effect=native_call))
                context = Mock(side_effect=lambda **kwargs: contextlib.nullcontext(library))
                namespace = {'args': SimpleNamespace(live=True, dryrun=dryrun, headless=headless),
                             'viz_state': state, 'env': env, 'global_counter': 4,
                             'morty_script_context': context, 'sizeof': sizeof,
                             'Path': Path, 'ucd_config_prios_str': [], 'generated_path_prefix': ''}
                exec(compile(ast.Module(body=functions, type_ignores=[]), '<planning status>', 'exec'), namespace)
                with patch.object(helper, 'perf_counter', side_effect=[1.0, 1.025]):
                    result = namespace['run_planning_script']('original script', create_string_buffer(100), description)
                self.assertEqual(result, b'original output')
                self.assertAlmostEqual(state.mc_cycle_seconds, 0.0 if dryrun else 0.025)
                context.assert_called_once_with(live=True)
                library.expandScript.assert_called_once()
                if headless:
                    state.set_status.assert_not_called()
                else:
                    state.set_status.assert_called_with(env, 'Cycle 5 | Processing results', mc_running=False)
                    self.assertEqual(state.set_status.call_count, 2)

    def test_mc_status_is_cleared_on_failure(self):
        from ctypes import create_string_buffer, sizeof

        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        function = next(node for node in module.body if isinstance(node, ast.FunctionDef)
                        and node.name == 'run_planning_script')
        library = SimpleNamespace(expandScript=Mock(side_effect=RuntimeError('solver failed')))
        status = Mock()
        namespace = {'args': SimpleNamespace(live=True, dryrun=False), 'global_counter': 0,
                     'show_sim_status': status, 'sizeof': sizeof,
                     'viz_state': helper.VizState(),
                     'morty_script_context': lambda **kwargs: contextlib.nullcontext(library),
                     'Path': Path, 'ucd_config_prios_str': [], 'generated_path_prefix': ''}
        exec(compile(ast.Module(body=[function] + self.mc_timeout_definitions(module), type_ignores=[]),
                     '<planning failure>', 'exec'), namespace)
        with self.assertRaisesRegex(RuntimeError, 'solver failed'):
            namespace['run_planning_script']('script', create_string_buffer(100), 'full plan')
        status.assert_called_with('Cycle 1 | Planning interrupted or failed')

    def test_persistent_mc_timing_excludes_output_and_does_not_double_count_fallback(self):
        from ctypes import create_string_buffer, sizeof

        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        functions = [node for node in module.body if isinstance(node, ast.FunctionDef)
                     and node.name in ('run_planning_script', 'run_persistent_query')] + self.mc_timeout_definitions(module)
        for trace in ['persistent trace', None]:
            with self.subTest(trace=trace), TemporaryDirectory() as folder:
                prefix = str(Path(folder) / 'generated')
                package = Path(prefix + '_primary')
                package.mkdir()
                (package / 'script.cmd').write_text('msat_check_invar_bmc -k 30\n')
                state = helper.VizState()
                state.begin_mc_cycle()

                def native_call(script, result, size):
                    self.assertAlmostEqual(state.mc_cycle_seconds, 0.05 if trace is not None else 0.01)
                    self.assertEqual(script, b'output' if trace is not None else
                                     b'@{config.json}@.runMCJob[_primary]')
                    return b'query result'

                library = SimpleNamespace(expandScript=Mock(side_effect=native_call))
                pool = SimpleNamespace(check=Mock(return_value=trace))
                namespace = {'args': SimpleNamespace(live=True, dryrun=False), 'global_counter': 0,
                             'show_sim_status': Mock(), 'sizeof': sizeof, 'Path': Path,
                             'viz_state': state, 'persistent_pool': pool,
                             'morty_script_context': lambda **kwargs: contextlib.nullcontext(library),
                             'ucd_config_prios_str': ['_primary'], 'generated_path_prefix': prefix}
                exec(compile(ast.Module(body=functions, type_ignores=[]), '<persistent timing>', 'exec'), namespace)
                times = [1.0, 1.05] if trace is not None else [1.0, 1.01, 10.0, 10.03]
                with patch.object(helper, 'perf_counter', side_effect=times) as clock:
                    output = namespace['run_persistent_query'](
                        '@{config.json}@.runMCJobs[16]', 'output', create_string_buffer(100),
                        'full plan', '_primary')
                self.assertEqual(output, b'query result')
                pool.check.assert_called_once_with(str(package), 'msat_check_invar_bmc -k 30')
                self.assertEqual(clock.call_count, len(times))
                state.finish_mc_cycle()
                self.assertAlmostEqual(state.last_mc_ms, 50.0 if trace is not None else 40.0)
                self.assertAlmostEqual(state.mc_config_seconds['_primary'], 0.05 if trace is not None else 0.04)

    def test_mc_timeouts_are_reported_separately_from_no_plan(self):
        from ctypes import create_string_buffer, sizeof

        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        functions = [node for node in module.body if isinstance(node, ast.FunctionDef)
                     and node.name in ('run_planning_script', 'run_persistent_query')] + self.mc_timeout_definitions(module)
        with TemporaryDirectory() as folder:
            prefix = str(Path(folder) / 'generated')
            for config in ['_primary', '_fallback']:
                Path(prefix + config).mkdir()
                (Path(prefix + config) / 'script.cmd').write_text('msat_check_invar_bmc -k 30\n')
            marker = Path(prefix + '_fallback') / 'mc_timeout.txt'
            native_timeout = []

            def native_call(script, result, size):
                if script.startswith(b'@{config.json}@'):
                    self.assertFalse(marker.exists())
                    if native_timeout:
                        marker.write_text('300')  # As the native live job does when nuXmv hits its limit.
                return b''

            library = SimpleNamespace(expandScript=Mock(side_effect=native_call))
            pool = SimpleNamespace(check=Mock(), timeout=300)
            namespace = {'args': SimpleNamespace(live=False, dryrun=False), 'global_counter': 0,
                         'show_sim_status': Mock(), 'sizeof': sizeof, 'Path': Path,
                         'viz_state': helper.VizState(), 'persistent_pool': pool,
                         'morty_script_context': lambda **kwargs: contextlib.nullcontext(library),
                         'ucd_config_prios_str': ['_primary', '_fallback'], 'generated_path_prefix': prefix}
            exec(compile(ast.Module(body=functions, type_ignores=[]), '<mc timeouts>', 'exec'), namespace)
            native = lambda: namespace['run_planning_script'](
                '@{config.json}@.runMCJobs[16]', create_string_buffer(100), 'full plan', '_fallback')
            persistent = lambda: namespace['run_persistent_query'](
                'solve', 'output', create_string_buffer(100), 'full plan', '_primary')
            timeouts = namespace['cycle_mc_timeouts']

            marker.write_text('300')  # Stale marker of an earlier query.
            native()
            self.assertEqual(timeouts, [])
            pool.check.side_effect = RuntimeError('nuXmv exited')
            with contextlib.redirect_stdout(io.StringIO()) as output:
                persistent()
            self.assertEqual(timeouts, [])
            self.assertIn('persistent nuXmv query failed for _primary: nuXmv exited', output.getvalue())

            native_timeout.append(True)
            pool.check.side_effect = TimeoutError('nuXmv did not answer within 300 s')
            with contextlib.redirect_stdout(io.StringIO()) as output:
                native()
                persistent()
            self.assertEqual(timeouts, ['_fallback', '_primary'])
            self.assertFalse(marker.exists())
            self.assertEqual(output.getvalue().splitlines(), [
                f'Warning: nuXmv query for {name} timed out after 300 s; counting it as no plan.'
                for name in timeouts])
            self.assertEqual((Path(prefix + '_primary') / 'debug_trace_array.txt').read_text(), '')

    def test_run_videos_are_renamed_without_touching_earlier_batches(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        functions = [node for node in module.body if isinstance(node, ast.FunctionDef)
                     and node.name in ('_video_files', '_rename_recorded_videos')]
        namespace = {'glob': glob, 'os': os}
        exec(compile(ast.Module(body=functions, type_ignores=[]), '<video names>', 'exec'), namespace)
        with TemporaryDirectory(prefix='videos[1]') as folder:
            earlier = ['vid_4-episode-0.mp4', 'vid_4.mp4', 'vid_4_blind1-episode-0.mp4', 'vid_4_crashed-episode-0.mp4',
                       'vid_40-episode-0.mp4', 'vid_1-episode-0.mp4']
            for name in earlier:
                (Path(folder) / name).write_text('earlier batch')
            before = namespace['_video_files'](folder, 'vid_4')
            self.assertEqual(sorted(Path(path).name for path in before), ['vid_4-episode-0.mp4', 'vid_4.mp4'])

            video = Path(folder) / 'vid_4-episode-0.mp4'  # The recorder overwrites the same-named earlier video.
            video.write_text('this run')
            os.utime(video, ns=(before[str(video)] + 10**9,) * 2)
            renamed = namespace['_rename_recorded_videos'](folder, 'vid_4', '_blind1', before)
            self.assertEqual(renamed, [str(Path(folder) / 'vid_4_blind1-episode-0.mp4')])
            self.assertEqual(sorted(path.name for path in Path(folder).iterdir()),
                             sorted(set(earlier) - {'vid_4-episode-0.mp4'}))
            self.assertEqual((Path(folder) / 'vid_4_blind1-episode-0.mp4').read_text(), 'this run')
            self.assertEqual((Path(folder) / 'vid_4_crashed-episode-0.mp4').read_text(), 'earlier batch')

    def test_selective_runtime_plots_use_current_cycle_measurements(self):
        import numpy as np

        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        history = next(node for node in ast.walk(module) if isinstance(node, ast.If)
                       and any(isinstance(child, ast.Call)
                               and ast.unparse(child.func) == 'selected_cnt_history.append'
                               for child in ast.walk(node)))
        state = helper.VizState()
        state.mc_config_seconds = {'first': 0.125, 'second': 0.25}
        scope = {'args': SimpleNamespace(live=False), 'viz_state': state, 'np': np,
                 'config_selector': object(), 'selected_cnt': 1, 'selected_config': 'second',
                 'selected_cnt_history': [], 'ucd_config_prios_str': ['first', 'second', 'skipped'],
                 'mc_runtime_histories': {'first': [], 'second': [], 'skipped': []},
                 'selected_runtime_history': []}
        exec(compile(ast.Module(body=[history], type_ignores=[]), '<runtime histories>', 'exec'), scope)
        self.assertEqual(scope['mc_runtime_histories']['first'], [0.125])
        self.assertEqual(scope['mc_runtime_histories']['second'], [0.25])
        self.assertTrue(np.isnan(scope['mc_runtime_histories']['skipped'][0]))
        self.assertEqual(scope['selected_runtime_history'], [0.25])
        state.begin_mc_cycle()
        exec(compile(ast.Module(body=[history], type_ignores=[]), '<runtime histories>', 'exec'), scope)
        self.assertTrue(all(np.isnan(values[-1]) for values in scope['mc_runtime_histories'].values()))

    def test_selected_query_clears_stale_traces_but_preserves_plans(self):
        from ctypes import create_string_buffer, sizeof

        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        function = next(node for node in module.body if isinstance(node, ast.FunctionDef)
                        and node.name == 'run_planning_script')
        with TemporaryDirectory() as folder:
            prefix = str(Path(folder) / 'generated')
            configs = ['_primary', '_fallback']
            for config in configs:
                package = Path(prefix + config)
                package.mkdir()
                (package / 'debug_trace_array.txt').write_text('stale counterexample')
                (package / 'future_point_2.txt').write_text('stored plan')

            def native_call(script, result, size):
                self.assertEqual(script, b'@{config.json}@.runMCJob[_fallback]')
                for config in configs:
                    self.assertEqual((Path(prefix + config) / 'debug_trace_array.txt').read_text(), '')
                    self.assertEqual((Path(prefix + config) / 'future_point_2.txt').read_text(), 'stored plan')
                return b'fresh result'

            library = SimpleNamespace(expandScript=Mock(side_effect=native_call))
            context = Mock(side_effect=lambda **kwargs: contextlib.nullcontext(library))
            namespace = {'args': SimpleNamespace(live=False, dryrun=False), 'global_counter': 0,
                         'show_sim_status': Mock(), 'sizeof': sizeof, 'Path': Path,
                         'viz_state': helper.VizState(),
                         'morty_script_context': context,
                         'ucd_config_prios_str': configs, 'generated_path_prefix': prefix}
            exec(compile(ast.Module(body=[function] + self.mc_timeout_definitions(module), type_ignores=[]),
                         '<selected query>', 'exec'), namespace)
            result = namespace['run_planning_script']('@{config.json}@.runMCJobs[16]',
                                                     create_string_buffer(100), 'full plan', '_fallback')
            self.assertEqual(result, b'fresh result')
            library.expandScript.assert_called_once()
            context.assert_called_once_with(live=True)
            with self.assertRaisesRegex(ValueError, 'Invalid selective'):
                namespace['run_planning_script']('@{config.json}@.runMCJobs[16]',
                                                 create_string_buffer(100), 'full plan', '_unknown')
            with self.assertRaisesRegex(ValueError, 'Invalid selective'):
                namespace['run_planning_script']('@{}@.prepareInputForMortyUCD[0,2,12,AUTO]@{config.json}@.runMCJobs[16]',
                                                 create_string_buffer(100), 'full plan', '_fallback')
            namespace['args'].dryrun = True
            with self.assertRaisesRegex(ValueError, 'unavailable during replay'):
                namespace['run_planning_script']('@{config.json}@.runMCJobs[16]',
                                                 create_string_buffer(100), 'full plan', '_fallback')

    def test_adaptive_input_uses_previous_selected_geometry(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        cycle = next(node for node in ast.walk(module) if isinstance(node, ast.For)
                     and isinstance(node.target, ast.Name) and node.target.id == 'global_counter')
        assignments = [node for node in cycle.body if isinstance(node, ast.Assign)
                       and any(isinstance(target, ast.Name) and target.id in ('input_trace', 'MC_INPUT_SCRIPT')
                               for target in node.targets)]
        code = compile(ast.Module(body=assignments, type_ignores=[]), '<input geometry>', 'exec')
        for selector in [None, helper.MCConfigSelector(2)]:
            for selected in [None, '_fallback']:
                with self.subTest(adaptive=selector is not None, selected=selected):
                    namespace = {'config_selector': selector, 'selected_config': selected,
                                 'generated_path_prefix': './generated', 'mcinput': 'observations',
                                 'args': SimpleNamespace(heading_adaptation=2.5),
                                 'num_actual_lanes': 2, 'num_technical_lanes': 12}
                    exec(code, namespace)
                    expected = './generated_fallback/debug_trace_array.txt' if selector is not None and selected else 'AUTO'
                    self.assertEqual(namespace['input_trace'], expected)
                    self.assertIn(f'.prepareInputForMortyUCD[2.5, 2, 12, {expected}]', namespace['MC_INPUT_SCRIPT'])

    def test_adaptive_planning_prepares_before_queries_and_recovers_rare_config(self):
        from ctypes import create_string_buffer, sizeof

        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        function = next(node for node in module.body if isinstance(node, ast.FunctionDef)
                        and node.name == 'run_adaptive_planning')
        for winner in ['last_full', 'last_shortcut', 'none', 'stale']:
            with self.subTest(winner=winner):
                library = SimpleNamespace(expandScript=Mock(return_value=b''))
                queries = []
                targets = {}
                configs = ['first', 'middle', 'last']

                def query(script, result, description, config_name):
                    library.expandScript.assert_called_once()
                    self.assertEqual(library.expandScript.call_args.args[0], b'prepare geometry first')
                    queries.append((config_name, targets[config_name]))
                    success = config_name == 'last' and (
                        (winner == 'last_full' and targets[config_name] == 'INVARSPEC goal_last;')
                        or (winner == 'last_shortcut' and targets[config_name] == 'INVARSPEC !(TRUE far point);'))
                    return b'fresh' if success or winner == 'stale' else b'empty'

                def select(output, priorities, empty, verbose):
                    return ('|2', 2, 'fresh') if output == 'fresh' else ('|X', None, 'empty')

                namespace = {'create_string_buffer': create_string_buffer, 'sizeof': sizeof,
                             'morty_script_context': lambda **kwargs: contextlib.nullcontext(library),
                             'config_selector': helper.MCConfigSelector(3), 'ucd_config_prios_str': configs,
                             'spec_res': {name: 'INVARSPEC goal_' + name + ';' for name in configs}, 'run_planning_script': query,
                             'shortcut_spec': helper.shortcut_spec,
                             'write_spec_to_main_smv': lambda name, target: targets.__setitem__(name, target),
                             'postprocess_selected_config': select, 'perf_counter': lambda: 1.0,
                             'args': SimpleNamespace(shortcut_bmc_slack=None), 'persistent_pool': None}
                exec(compile(ast.Module(body=[function], type_ignores=[]), '<adaptive planning>', 'exec'), namespace)
                if winner == 'stale':
                    with self.assertRaisesRegex(RuntimeError, 'stale result'):
                        namespace['run_adaptive_planning']('prepare geometry first', 'solve', [], 'empty', None)
                    self.assertEqual(len(queries), 1)
                    continue
                result = namespace['run_adaptive_planning']('prepare geometry first', 'solve',
                                                           ['near point', 'far point'], 'empty', 2)
                if winner == 'none':
                    self.assertEqual(result, ('|X', None, 'empty', None))
                    self.assertEqual(len(queries), 9)
                else:
                    self.assertEqual(result, ('|2', 2, 'fresh', 1 if winner == 'last_shortcut' else None))
                self.assertEqual(len(queries), len(set(queries)))

    def test_adaptive_ltl_uses_shortcut_then_restores_full_goal(self):
        from ctypes import create_string_buffer, sizeof

        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        function = next(node for node in module.body if isinstance(node, ast.FunctionDef)
                        and node.name == 'run_adaptive_planning')
        targets = []
        bounds = []
        library = SimpleNamespace(expandScript=Mock(return_value=b''))
        namespace = {'create_string_buffer': create_string_buffer, 'sizeof': sizeof,
                     'morty_script_context': lambda **kwargs: contextlib.nullcontext(library),
                     'config_selector': helper.MCConfigSelector(1), 'ucd_config_prios_str': ['first'],
                     'spec_res': {'first': 'LTLSPEC G goal;'}, 'shortcut_spec': helper.shortcut_spec,
                     'write_spec_to_main_smv': lambda name, target: targets.append(target),
                     'write_bmc_bound': lambda name, bound: bounds.append(bound),
                     'shortcut_bmc_bound': helper.shortcut_bmc_bound, 'bmc_cnt': 10,
                     'run_planning_script': Mock(return_value=b'empty'),
                     'postprocess_selected_config': lambda *args, **kwargs: ('|X', None, 'empty'),
                     'perf_counter': lambda: 1.0, 'args': SimpleNamespace(shortcut_bmc_slack=1),
                     'persistent_pool': None}
        exec(compile(ast.Module(body=[function], type_ignores=[]), '<adaptive ltl>', 'exec'), namespace)
        self.assertEqual(namespace['run_adaptive_planning']('input', 'solve', ['& x = 2'], 'empty', 0),
                         ('|X', None, 'empty', None))
        self.assertEqual(targets, ['LTLSPEC G !(TRUE & x = 2);', 'LTLSPEC G goal;'])
        self.assertEqual(bounds, [2, 10])

    def test_shortcut_probes_follow_plan_waypoints_before_replanning(self):
        selector = helper.MCConfigSelector(16, policy='priority', shortcut_probe_points=3)
        selector.record(0, True, False, 100)
        queries = list(selector.queries(5, 4, plan_priority=4))
        self.assertEqual(queries[:6], [(0, 0), (4, 0), (0, 1), (4, 1), (0, 2), (4, 2)])
        self.assertEqual(queries[6:22], [(index, None) for index in range(16)])
        self.assertEqual(len(queries), len(set(queries)))
        self.assertEqual(set(queries), {(index, None) for index in range(16)}
                         | {(index, point) for index in range(5) for point in range(5)})
        self.assertEqual(list(selector.queries(2, 0, plan_priority=0))[:2], [(0, 0), (0, 1)])
        self.assertEqual(list(selector.queries(0, None, plan_priority=None)), [(index, None) for index in range(16)])

    def test_shortcut_bmc_bound_counts_steps_to_waypoint(self):
        self.assertEqual(helper.shortcut_bmc_bound(0, 2, 30), 3)
        self.assertEqual(helper.shortcut_bmc_bound(4, 2, 30), 7)
        self.assertEqual(helper.shortcut_bmc_bound(40, 2, 30), 30)
        settings = helper.load_run_settings({'UCD_SHORTCUT_BMC_SLACK': 2, 'UCD_SHORTCUT_PROBE_POINTS': 3})
        self.assertEqual((settings['shortcut_bmc_slack'], settings['shortcut_probe_points']), (2, 3))
        for key, value in [('UCD_SHORTCUT_BMC_SLACK', -1), ('UCD_SHORTCUT_PROBE_POINTS', None),
                           ('UCD_PERSISTENT_SOLVER', 1)]:
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                helper.load_run_settings({key: value})

    def test_persistent_solver_moves_observations_into_property(self):
        from . import persistent_solver as ps

        main = ('-- TASK7 INPUT CONSTANTS\n#define LIMIT 7\n-- EO TASK7 INPUT CONSTANTS\n#include "model.smv"\n\n'
                'MODULE main\nVAR\n  env : M;\n'
                'INVARSPEC !(env.x >= 5\n & env.flag);\n'
                '-- INIT CONSTRAINTS\nINIT env.x = -2;\nINIT !env.flag;\n\n-- EO INIT CONSTRAINTS\n--EO-SPEC-STUFF\n')
        header, body, observations, goal = ps.split_live_model(main)
        self.assertTrue(header.endswith('#include "model.smv"'))
        self.assertNotIn('INVARSPEC', body)
        self.assertNotIn('INIT env', body)
        self.assertEqual(observations, [('env.x', False, '-2'), ('env.flag', True, None)])
        self.assertEqual(goal, 'env.x >= 5 & env.flag')
        self.assertEqual(ps.observation_property(observations, goal),
                         '!(__obs_0 = -2 & !__obs_1 & (env.x >= 5 & env.flag))')
        model = ps.static_model('PRE', body, observations)
        self.assertIn('__obs_0 : integer;', model)
        self.assertIn('__obs_1 : boolean;', model)
        self.assertIn('INIT __obs_1 = env.flag;', model)
        self.assertIsNone(ps.split_live_model(main.replace('env.x >= 5', 'env.x >= LIMIT')))
        self.assertIsNone(ps.split_live_model(main.replace('INIT env.x = -2;', 'INIT env.x > -2;')))

    @unittest.skipUnless(Path('external/win32/nuXmv.exe' if os.name == 'nt' else 'external/linux64/nuXmv').exists(),
                         'nuXmv not available')
    def test_persistent_solver_matches_fresh_nuxmv(self):
        from . import persistent_solver as ps

        with TemporaryDirectory() as folder:
            package = Path(folder)
            (package / 'model.smv').write_text(
                'MODULE M\nVAR\n  x : integer;\n  flag : boolean;\n'
                'TRANS next(x) >= x - LIMIT & next(x) <= x + LIMIT;\nTRANS next(flag) = (x > 3);\n')
            pool = ps.PersistentSolverPool('external')
            (package / 'script.cmd').write_text('go_msat\nmsat_check_invar_bmc -i -a falsification -k 6\nquit\n')
            environment = dict(pool.env or os.environ)
            if os.name == 'nt':
                environment['CPP'] = pool.cpp[0]
            try:
                for start, flag in [(-2, '!'), (4, ''), (-30, ''), (-30, '!'), (3, '')]:
                    (package / 'main.smv').write_text(
                        f'#define LIMIT 3\n#include "model.smv"\nMODULE main\nVAR\n  env : M;\n'
                        f'INVARSPEC !(env.x >= 5 & env.flag);\n'
                        f'-- INIT CONSTRAINTS\nINIT env.x = {start};\nINIT {flag}env.flag;\n-- EO INIT CONSTRAINTS\n')
                    fresh = subprocess.run(pool.command + ['-pre', 'cpp', '-source', 'script.cmd', 'main.smv'],
                                           cwd=package, capture_output=True, text=True, env=environment).stdout
                    with self.subTest(start=start, flag=flag):
                        output = pool.check(package, 'msat_check_invar_bmc -i -a falsification -k 6')
                        self.assertEqual('is false' in output, 'is false' in fresh)
                        self.assertEqual(output.count('-> State: '), fresh.count('-> State: '))
                        self.assertNotIn('__obs', output.split('Trace Type')[-1] if 'is false' in output else '')
                self.assertEqual(len(pool.sessions), 1)
            finally:
                pool.close()

    def test_adaptive_selector_keeps_every_full_goal_fallback(self):
        selector = helper.MCConfigSelector(16)
        queries = list(selector.queries(0, None))
        self.assertEqual(queries, [(index, None) for index in range(16)])
        selector.record(12, False, True, 0.1)
        queries = list(selector.queries(0, None))
        self.assertEqual(queries[0], (12, None))
        self.assertEqual(set(queries), {(index, None) for index in range(16)})

    def test_adaptive_selector_exhausts_shortcuts_before_reporting_blind(self):
        selector = helper.MCConfigSelector(16)
        queries = list(selector.queries(15, 5))
        self.assertEqual(len(queries), len(set(queries)))
        self.assertEqual(set(queries), {(index, None) for index in range(16)}
                         | {(index, point) for index in range(6) for point in range(15)})
        first_full = next(index for index, query in enumerate(queries) if query[1] is None)
        self.assertLessEqual(first_full, 2)
        self.assertLess(queries.index((15, None)), queries.index((5, 14)))

    def test_adaptive_selector_avoids_slow_repeated_shortcuts(self):
        selector = helper.MCConfigSelector(3)
        selector.record(0, False, True, 0.1)
        for index in range(3):
            selector.record(index, True, False, 5)
        self.assertEqual(next(selector.queries(15, 2)), (0, None))
        selector.record(0, False, False, 10)
        self.assertNotEqual(next(selector.queries(0, None)), (0, None))

    def test_evaluation_policies_preserve_the_requested_candidate_pool(self):
        from .evaluate_mc_selection import EvaluationSelector

        for policy in ['adaptive', 'priority', 'cascade']:
            with self.subTest(policy=policy):
                selector = EvaluationSelector(16, [0, 5, 15], policy, Mock())
                selector.record(0, False, False, 10)
                selector.record(5, False, True, 0.1)
                full = list(selector.queries(0, None))
                self.assertEqual(full[0], (5 if policy == 'adaptive' else 0, None))
                queries = list(selector.queries(4, 5))
                self.assertEqual(len(queries), len(set(queries)))
                self.assertEqual(set(queries), {(index, None) for index in [0, 5, 15]}
                                 | {(index, point) for index in [0, 5] for point in range(4)})
                if policy == 'cascade':
                    self.assertEqual(queries[-3:], [(0, None), (5, None), (15, None)])

    def test_evaluation_does_not_hide_blind_events_or_timeouts(self):
        from .evaluate_mc_selection import summarize_trial

        record = {'blind_steps': 0, 'crashed_steps': 0, 'driver_completed': True,
                  'finished': True, 'success': False, 'solver_seconds': 1.0,
                  'seconds': 1.2, 'solver_jobs': [{}, {}]}
        result = summarize_trial([record], 0, False)
        self.assertEqual(result['outcome'], 'complete')
        self.assertFalse(result['continuous_goal'])
        record.update(blind_steps=1, driver_completed=False, finished=False)
        result = summarize_trial([record], 0, False)
        self.assertEqual(result['outcome'], 'blind')
        self.assertEqual(result['blind_events'], 1)
        self.assertEqual(summarize_trial([record], -9, True)['outcome'], 'timeout')
        self.assertEqual(summarize_trial([], 0, False)['outcome'], 'step_limit')
        self.assertEqual(summarize_trial([], 1, False)['outcome'], 'error')

    def test_evaluation_clearance_uses_rotated_physical_footprints(self):
        import importlib.util
        import math
        from highway_env.vehicle.objects import RoadObject
        from .evaluate_mc_selection import minimum_vehicle_clearance

        if importlib.util.find_spec('shapely') is None:
            self.skipTest('Optional Shapely evaluation dependency is not installed')
        vehicles = [RoadObject(None, [0, 0]), RoadObject(None, [8, 0]),
                    RoadObject(None, [100, 100]), RoadObject(None, [100, 100])]
        for vehicle in vehicles:
            vehicle.LENGTH = 5
            vehicle.WIDTH = 2
        self.assertAlmostEqual(minimum_vehicle_clearance(vehicles, {0, 1})['distance_m'], 3)
        vehicles[1].position[0] = 6
        vehicles[1].heading = math.pi / 2
        result = minimum_vehicle_clearance(vehicles, {0, 1})
        self.assertAlmostEqual(result['distance_m'], 2.5)
        self.assertEqual(result['pair'], [0, 1])
        vehicles[1].position[0] = 0
        self.assertEqual(minimum_vehicle_clearance(vehicles, {0, 1})['distance_m'], 0)

    def test_evaluation_cleans_up_interrupted_and_timed_out_trials(self):
        import signal
        import subprocess
        from . import evaluate_mc_selection as evaluation

        for failure in [subprocess.TimeoutExpired('solver', 1), KeyboardInterrupt()]:
            with self.subTest(failure=type(failure).__name__), TemporaryDirectory() as folder:
                process = Mock(pid=12345, returncode=-9)
                process.poll.return_value = None
                process.communicate.side_effect = [failure, None]
                args = SimpleNamespace(tag='trial', configs=None, steps=1, timeout=1)
                with patch.object(evaluation, 'OUTPUT', Path(folder)), \
                     patch.object(evaluation, 'prepare_trial', side_effect=lambda path, config: path.mkdir()) as prepare, \
                     patch.object(evaluation.subprocess, 'Popen', return_value=process), \
                     patch.object(evaluation.os, 'killpg') as terminate, \
                     contextlib.redirect_stdout(io.StringIO()):
                    if isinstance(failure, KeyboardInterrupt):
                        with self.assertRaises(KeyboardInterrupt):
                            evaluation.run_trial(args, {}, 'adaptive', 0)
                    else:
                        result = evaluation.run_trial(args, {}, 'adaptive', 0)
                        self.assertEqual(result['outcome'], 'timeout')
                    terminate.assert_called_once_with(12345, signal.SIGKILL)
                    self.assertEqual(process.communicate.call_count, 2)
                    template = prepare.call_args.args[1]['#TEMPLATE']
                    self.assertEqual(template['UCD_MC_SELECTION'], 'adaptive')
                    self.assertEqual(template['UCD_EVALUATION_POLICY'], 'adaptive')
                    self.assertEqual(template['UCD_EVALUATION_SEED'], 0)
                    self.assertEqual(template['UCD_EVALUATION_TIMEOUT_SECONDS'], 1)
                    self.assertEqual(template['UCD_EVALUATION_CONFIGS'], '')
                    self.assertEqual(template['UCD_STEPS_PER_RUN'], 1)
                    self.assertEqual(template['UCD_MIN_ITERATIONS'], 0)
                    self.assertEqual(template['UCD_ALLOW_BLIND_STEPS'], 0)

    def test_render_setup_preserves_each_execution_mode(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        run_loop = next(node for node in module.body if isinstance(node, ast.For)
                        and ast.unparse(node.target) == '(run_id, seedo)')
        setup = [node for node in [*module.body, *run_loop.body]
                 if (isinstance(node, ast.Assign)
                     and any(isinstance(target, ast.Name) and target.id in ('env', 'bg_image_state')
                             for target in node.targets))
                 or (isinstance(node, ast.If)
                     and any(isinstance(child, ast.Call) and isinstance(child.func, ast.Name)
                             and child.func.id in ('install_vehicle_graphics_patches', 'install_world_surface_patches')
                             for child in ast.walk(node)))]
        for options, render_mode in [(('--live',), None), (('--live', '--force_head'), 'human'),
                                     (('--live', '--force_snapshots'), 'rgb_array'),
                                     (('--live', '--force_snapshots', '--headless'), 'rgb_array'),
                                     (('--live', '--force_snapshots', '--force_head'), 'human'),
                                     ((), 'rgb_array'), (('--headless',), 'rgb_array'),
                                     (('--force_head',), 'rgb_array'),
                                     (('--force_head', '--record_video'), 'rgb_array'),
                                     (('--force_snapshots',), 'rgb_array'),
                                     (('--headless', '--force_snapshots'), 'rgb_array'),
                                     (('--force_head', '--force_snapshots'), 'rgb_array')]:
            with self.subTest(options=options):
                namespace = {
                    'args': self.parse_driver_options(*options, template={
                        'UCD_VISU_ZOOM_TO_ROADS': -2, 'UCD_VISU_SCREEN_WIDTH': 900,
                        'UCD_VISU_SCREEN_HEIGHT': 300, 'UCD_VISU_CAMERA_PADDING_M': 5,
                        'UCD_VISU_CAMERA_TRANSITION_HOLD_FRAMES': 3,
                        'UCD_VISU_CAMERA_TRANSITION_ALPHA': 0.2}),
                    'gymnasium': SimpleNamespace(make=Mock()),
                    'ACCEL_RANGE': 6, 'maxspeed': 70, 'POLICY_FREQUENCY': 2,
                    'nonegos': 10, 'num_actual_lanes': 2, 'viz_state': helper.VizState(),
                    'install_vehicle_graphics_patches': Mock(),
                    'install_world_surface_patches': Mock(),
                }
                exec(compile(ast.Module(body=setup, type_ignores=[]), '<render setup>', 'exec'), namespace)
                kwargs = namespace['gymnasium'].make.call_args.kwargs
                self.assertEqual(kwargs['render_mode'], render_mode)
                self.assertEqual(kwargs['config']['screen_width'], 900)
                self.assertEqual(kwargs['config']['screen_height'], 300)
                self.assertFalse(kwargs['config']['real_time_rendering'])
                self.assertEqual(kwargs['config']['offscreen_rendering'], namespace['args'].headless)
                self.assertEqual(namespace['bg_image_state'] is not None, render_mode is not None)
                for installer in ['install_vehicle_graphics_patches', 'install_world_surface_patches']:
                    self.assertEqual(namespace[installer].call_count, int(render_mode is not None))
                if render_mode is not None:
                    self.assertEqual(namespace['install_world_surface_patches'].call_args.kwargs['road_zoom'],
                                     namespace['args'].zoom_to_roads)
                    self.assertEqual(namespace['install_world_surface_patches'].call_args.kwargs['camera_settings'],
                                     dict(padding=5, transition_hold_frames=3, transition_alpha=0.2))

    def test_hidden_trajectories_do_not_collect_drawing_history(self):
        from highway_env.vehicle.graphics import VehicleGraphics

        args = self.parse_driver_options('--live', '--force_head', '--legacy_car_boxes')
        state = helper.VizState()
        vehicle = SimpleNamespace(position=[0, 0], speed=10)
        surface = Mock()
        surface.is_visible.return_value = False
        native_display = Mock()
        with patch.object(VehicleGraphics, 'display', classmethod(native_display)):
            with patch.object(VehicleGraphics, 'get_color'):
                helper.install_vehicle_graphics_patches(args, state)
                for position in range(5):
                    vehicle.position[0] = position
                    VehicleGraphics.display(vehicle, surface)
        self.assertEqual(state.trajectories, {})
        self.assertEqual(native_display.call_count, 5)

    def test_overlay_size_options(self):
        defaults = self.parse_driver_options()
        self.assertEqual(defaults.vehicle_label_size, 18)
        self.assertEqual(defaults.planned_position_marker_size, 3)
        for label_option, marker_option in (
            ('--vehicle_label_size', '--planned_position_marker_size'),
            ('--vehicle-label-size', '--planned-position-marker-size'),
        ):
            args = self.parse_driver_options(label_option, '30', marker_option, '7')
            self.assertEqual(args.vehicle_label_size, 30)
            self.assertEqual(args.planned_position_marker_size, 7)
            for option in (label_option, marker_option):
                for value in ('0', '-1', '1.5', 'nan', 'invalid'):
                    with self.subTest(option=option, value=value), \
                         contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                        self.parse_driver_options(option, value)

    def test_overlay_sizes_are_applied_when_drawing(self):
        import pygame
        from highway_env.vehicle.graphics import VehicleGraphics

        pygame.font.init()
        try:
            for label_size, marker_size, heading in ((18, 3, 0), (30, 7, helper.math.pi / 2)):
                args = self.parse_driver_options(
                    '--legacy_car_boxes', '--hide_trajectories', '--hide_pure_pursuit',
                    '--vehicle_label_size', str(label_size),
                    '--planned_position_marker_size', str(marker_size))
                state = helper.VizState()
                state.pos_to_draw = [((12, 8), (200, 0, 0), 9, 3.76, heading)] * 2
                vehicle = SimpleNamespace(position=[12, 8], speed=0)
                vehicle.road = SimpleNamespace(vehicles=[vehicle])
                surface = Mock()
                surface.is_visible.return_value = True
                surface.pos2pix.return_value = (100, 80)
                surface.pix.side_effect = lambda value: round(value * 10)
                with patch.object(VehicleGraphics, 'display', classmethod(Mock())), \
                     patch.object(VehicleGraphics, 'get_color'), \
                     patch.object(VehicleGraphics, 'blit_rotate') as blit_rotate, \
                     patch.object(pygame.draw, 'circle') as circle, \
                     patch.object(pygame.font, 'Font', wraps=pygame.font.Font) as font:
                    helper.install_vehicle_graphics_patches(args, state)
                    VehicleGraphics.display(vehicle, surface, offscreen=True)
                    blit_rotate.assert_called_once()
                    box = blit_rotate.call_args.args[1]
                    self.assertEqual(box.get_size(), (90, 38))
                    self.assertEqual(tuple(box.get_at((45, 19))), (200, 0, 0, 20))
                    self.assertEqual(tuple(box.get_at((1, 1))), (200, 0, 0, 20))
                    for edge in ((0, 19), (89, 19), (45, 0), (45, 37)):
                        self.assertEqual(tuple(box.get_at(edge)), (200, 0, 0, 255))
                    self.assertEqual(blit_rotate.call_args.args[2:], ((100, 80), -heading * 180 / helper.math.pi))
                    circle.assert_called_once_with(surface, (200, 0, 0), (100, 80), marker_size)
                    font.assert_called_once_with(None, label_size)
                    self.assertEqual(surface.blit.call_args.args[1].midbottom, (100, 77))
                    other = SimpleNamespace(position=[12, 8], speed=0, road=vehicle.road)
                    vehicle.road.vehicles.append(other)
                    VehicleGraphics.display(other, surface, offscreen=True)
                    blit_rotate.assert_called_once()
                    circle.assert_called_once()
        finally:
            pygame.font.quit()

    def test_planned_points_and_boxes_have_independent_visibility(self):
        import pygame
        from highway_env.vehicle.graphics import VehicleGraphics

        defaults = self.parse_driver_options()
        self.assertFalse(defaults.hide_planned_positions)
        self.assertFalse(defaults.hide_planned_boxes)
        live = self.parse_driver_options('--live')
        self.assertTrue(live.hide_planned_positions)
        self.assertTrue(live.hide_planned_boxes)
        self.assertTrue(self.parse_driver_options('--hide-planned-boxes').hide_planned_boxes)
        for hide_points, hide_boxes in ((False, False), (True, False), (False, True), (True, True)):
            with self.subTest(hide_points=hide_points, hide_boxes=hide_boxes):
                options = ['--legacy_car_boxes', '--hide_trajectories', '--hide_pure_pursuit']
                if hide_points:
                    options.append('--hide_planned_positions')
                if hide_boxes:
                    options.append('--hide_planned_boxes')
                args = self.parse_driver_options(*options)
                state = helper.VizState()
                state.pos_to_draw = [((12, 8), (200, 0, 0), 9, 3.76, 0)] * 2
                vehicle = SimpleNamespace(position=[12, 8], speed=0)
                vehicle.road = SimpleNamespace(vehicles=[vehicle])
                surface = Mock()
                surface.is_visible.return_value = False
                surface.pos2pix.return_value = (100, 80)
                surface.pix.side_effect = lambda value: round(value * 10)
                with patch.object(VehicleGraphics, 'display', classmethod(Mock())), \
                     patch.object(VehicleGraphics, 'get_color'), \
                     patch.object(VehicleGraphics, 'blit_rotate') as blit_rotate, \
                     patch.object(pygame.draw, 'circle') as circle:
                    helper.install_vehicle_graphics_patches(args, state)
                    VehicleGraphics.display(vehicle, surface, offscreen=True)
                    self.assertEqual(blit_rotate.call_count, int(not hide_boxes))
                    self.assertEqual(circle.call_count, int(not hide_points))

    def test_status_shows_priority_alongside_last_cycle_time(self):
        import pygame

        pygame.font.init()
        try:
            for priority, shortcut_level, last_mc_ms, expected in (
                (0, None, 123.4, 'Prio 0 | Shortcut infinite | MC time: 123.4 ms'),
                (5, 0, 123.4, 'Prio 5 | Shortcut 0 | MC time: 123.4 ms'),
                (5, 3, 123.4, 'Prio 5 | Shortcut 3 | MC time: 123.4 ms'),
                (5, None, None, 'Prio 5 | Shortcut infinite'),
                (None, None, 123.4, 'MC time: 123.4 ms'),
            ):
                with self.subTest(priority=priority, shortcut_level=shortcut_level, last_mc_ms=last_mc_ms):
                    state = helper.VizState()
                    state.selected_cnt = priority
                    state.shortcut_level = shortcut_level
                    state.last_mc_ms = last_mc_ms
                    viewer = SimpleNamespace(screen=pygame.Surface((800, 180)))
                    state._status_viewer = viewer
                    state._status_font = Mock(wraps=pygame.font.Font(None, 22))
                    snapshot = pygame.Surface((800, 180))
                    for surface in (viewer.screen, snapshot):
                        state._status_font.reset_mock()
                        state._draw_status(viewer, refresh=False, surface=surface)
                        state._status_font.render.assert_any_call(expected, True, (25, 30, 35))
                        text = pygame.font.Font(None, 22).render(expected, True, (25, 30, 35))
                        expected_pixels = pygame.Surface(text.get_size())
                        expected_pixels.fill((229, 235, 239))
                        expected_pixels.blit(text, (0, 0))
                        area = text.get_rect(topright=(surface.get_width() - 8, (30 - text.get_height()) // 2))
                        self.assertEqual(pygame.image.tobytes(surface.subsurface(area), 'RGB'),
                                         pygame.image.tobytes(expected_pixels, 'RGB'))
        finally:
            pygame.font.quit()

    def test_driver_updates_banner_shortcut_level(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        update = next(node for node in ast.walk(module) if isinstance(node, ast.Assign)
                      and any(ast.unparse(target) == 'viz_state.shortcut_level' for target in node.targets))
        state = helper.VizState()
        self.assertIsNone(state.shortcut_level)
        for found_shortcut, shortcut_index, expected in ((True, 0, 0), (True, 3, 3), (False, 5, None)):
            scope = {'viz_state': state, 'found_shortcut': found_shortcut, 'shortcut_index': shortcut_index}
            exec(compile(ast.Module(body=[update], type_ignores=[]), '<banner shortcut>', 'exec'), scope)
            self.assertEqual(state.shortcut_level, expected)

    def test_planned_boxes_use_selected_solution_dimensions(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        collect = next(node for node in ast.walk(module) if isinstance(node, ast.If)
                       and ast.unparse(node.test) == 'not args.hide_planned_positions or not args.hide_planned_boxes')
        state = helper.VizState()
        scope = {'viz_state': state, 'coord': (12, 8), 'j': 0,
                 'args': SimpleNamespace(hide_planned_positions=False, hide_planned_boxes=False),
                 'PLANNED_POSITION_COLORS': helper.PLANNED_POSITION_COLORS,
                 'egos_frames': [(helper.math.pi / 2, 0, 0)], 'zone_overlay': None,
                 'd': {'small': {'VEHICLE_LENGTH': 6, 'VEHICLE_WIDTH': 244},
                       'large': {'VEHICLE_LENGTH': 15, 'VEHICLE_WIDTH': 376}}}
        for config, dimensions in [('small', (6, 2.44)), ('large', (15, 3.76))]:
            scope['selected_config'] = config
            exec(compile(ast.Module(body=[collect], type_ignores=[]), '<planned box>', 'exec'), scope)
            self.assertEqual(state.pos_to_draw[-1],
                             ((12, 8), helper.PLANNED_POSITION_COLORS[0], *dimensions, helper.math.pi / 2))
        scope['zone_overlay'] = SimpleNamespace(locate=lambda car, coord: ('c03', 2, 10, 0.5, 0.0))
        exec(compile(ast.Module(body=[collect], type_ignores=[]), '<planned box>', 'exec'), scope)
        self.assertEqual(state.pos_to_draw[-1][-1], 0.5)  # a turning car's box follows the curve
        for hide_points, hide_boxes in ((False, False), (True, False), (False, True), (True, True)):
            state.pos_to_draw.clear()
            scope['args'] = SimpleNamespace(hide_planned_positions=hide_points, hide_planned_boxes=hide_boxes)
            exec(compile(ast.Module(body=[collect], type_ignores=[]), '<planned box>', 'exec'), scope)
            self.assertEqual(len(state.pos_to_draw), int(not hide_points or not hide_boxes))

    def test_car_images_are_default_and_have_no_box(self):
        import numpy as np
        import pygame
        from highway_env.road.graphics import WorldSurface
        from highway_env.vehicle.graphics import VehicleGraphics
        from highway_env.vehicle.kinematics import Vehicle

        self.assertTrue(self.parse_driver_options().car_images)
        for option in ('--legacy_car_boxes', '--legacy-car-boxes'):
            self.assertFalse(self.parse_driver_options(option).car_images)
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            self.parse_driver_options('--car_images')
        args = self.parse_driver_options('--hide_trajectories', '--hide_pure_pursuit')
        state = helper.VizState()
        vehicle = Vehicle(None, [12, 8])
        vehicle.road = SimpleNamespace(vehicles=[vehicle])
        vehicle.color = (100, 100, 255)
        with patch.dict('os.environ', {'SDL_VIDEODRIVER': 'dummy'}):
            pygame.init()
            try:
                surface = WorldSurface((240, 160), 0, pygame.Surface((240, 160)))
                surface.scaling = 10
                surface.fill((30, 40, 50))
                with patch.object(VehicleGraphics, 'display', VehicleGraphics.__dict__['display']), \
                     patch.object(VehicleGraphics, 'get_color', VehicleGraphics.__dict__['get_color']), \
                     patch.object(pygame.image, 'load', wraps=pygame.image.load) as load, \
                     patch.object(pygame.transform, 'smoothscale', wraps=pygame.transform.smoothscale) as scale, \
                     patch.object(VehicleGraphics, 'blit_rotate', wraps=VehicleGraphics.blit_rotate) as rotate:
                    helper.install_vehicle_graphics_patches(args, state)
                    VehicleGraphics.display(vehicle, surface, offscreen=True)
                    self.assertEqual(surface.get_at((85, 80))[:3], (30, 40, 50))
                    self.assertEqual(surface.get_at((93, 65))[:3], (30, 40, 50))
                    vehicle.crashed = True
                    vehicle.heading = np.pi / 2
                    VehicleGraphics.display(vehicle, surface, transparent=True, offscreen=True)
                    self.assertEqual(load.call_count, 1)
                    self.assertEqual(scale.call_count, 1)
                    self.assertEqual(scale.call_args.args[1], (55, 22))
                    image = rotate.call_args.args[1]
                    self.assertEqual(image.get_size(), (75, 42))
                    self.assertEqual(image.get_at((0, 0)).a, 0)
                    self.assertEqual(image.get_alpha(), 30)
                    self.assertAlmostEqual(rotate.call_args.args[3], -90)
                    shadow_call = rotate.call_args_list[-2].args
                    self.assertEqual(shadow_call[2], (117, 79))
                    self.assertAlmostEqual(shadow_call[3], -90)
                    self.assertEqual(shadow_call[1].get_alpha(), 30)
                    self.assertEqual(shadow_call[1].get_at((0, 0)).a, 0)
                    self.assertEqual(shadow_call[1].get_at((28, 11))[:3], (0, 0, 0))
                    self.assertGreater(shadow_call[1].get_at((28, 11)).a, 0)
                    self.assertLessEqual(shadow_call[1].get_at((28, 11)).a, 70)
                    vehicle.action['steering'] = 0.6
                    VehicleGraphics.display(vehicle, surface, offscreen=True)
                    left = pygame.surfarray.array_alpha(rotate.call_args.args[1])
                    vehicle.action['steering'] = -0.6
                    VehicleGraphics.display(vehicle, surface, offscreen=True)
                    right = pygame.surfarray.array_alpha(rotate.call_args.args[1])
                    self.assertFalse(np.array_equal(left[:, :10], right[:, :10]))
                    self.assertFalse(np.array_equal(left[:, 32:], right[:, 32:]))
                    vehicle.position[:] = [1000, 1000]
                    VehicleGraphics.display(vehicle, surface, offscreen=True)
                    self.assertEqual(rotate.call_count, 8)
            finally:
                pygame.quit()

    def test_car_image_front_wheels_follow_steering_under_body(self):
        import numpy as np
        import pygame
        from highway_env.road.graphics import WorldSurface
        from highway_env.vehicle.graphics import VehicleGraphics
        from highway_env.vehicle.kinematics import Vehicle

        args = self.parse_driver_options('--hide_trajectories', '--hide_pure_pursuit')
        vehicle = Vehicle(None, [12, 8])
        vehicle.road = SimpleNamespace(vehicles=[vehicle])
        state = helper.VizState()
        state.car_colors[id(vehicle)] = (255, 0, 0)
        with patch.dict('os.environ', {'SDL_VIDEODRIVER': 'dummy'}):
            pygame.init()
            try:
                surface = WorldSurface((240, 160), 0, pygame.Surface((240, 160)))
                surface.scaling = 10
                source = pygame.Surface((100, 40))
                source.fill((255, 255, 255))
                pygame.draw.rect(source, (220, 30, 30), (0, 4, 100, 32))
                with patch.object(VehicleGraphics, 'display', VehicleGraphics.__dict__['display']), \
                     patch.object(VehicleGraphics, 'get_color', VehicleGraphics.__dict__['get_color']), \
                     patch.object(pygame.image, 'load', return_value=source), \
                     patch.object(pygame.transform, 'rotate', wraps=pygame.transform.rotate) as turn, \
                     patch.object(VehicleGraphics, 'blit_rotate', wraps=VehicleGraphics.blit_rotate) as rotate:
                    helper.install_vehicle_graphics_patches(args, state)
                    images = []
                    for steering in (0, 0.6, -0.6):
                        vehicle.action['steering'] = steering
                        VehicleGraphics.display(vehicle, surface, offscreen=True)
                        images.append(rotate.call_args.args[1].copy())
                    straight, left, right = images
                    self.assertEqual(straight.get_at((52, 10))[:3], VehicleGraphics.BLACK)
                    self.assertEqual(straight.get_at((52, 31))[:3], VehicleGraphics.BLACK)
                    body_color = straight.get_at((52, 13))
                    self.assertGreater(body_color.r, 200)
                    self.assertLess(body_color.g, 40)
                    for call, steering in zip(turn.call_args_list[::3], (0, 0.6, -0.6)):
                        self.assertEqual(call.args[0].get_size(), (10, 3))
                        self.assertAlmostEqual(call.args[1], np.rad2deg(-steering))
                    self.assertFalse(np.array_equal(pygame.surfarray.array_alpha(left)[:, :11],
                                                    pygame.surfarray.array_alpha(right)[:, :11]))
                    self.assertFalse(np.array_equal(pygame.surfarray.array_alpha(left)[:, 31:],
                                                    pygame.surfarray.array_alpha(right)[:, 31:]))
            finally:
                pygame.quit()

    def test_car_images_match_planned_position_palette(self):
        import pygame
        from highway_env.road.graphics import WorldSurface
        from highway_env.vehicle.graphics import VehicleGraphics
        from highway_env.vehicle.kinematics import Vehicle

        args = self.parse_driver_options('--hide_trajectories', '--hide_pure_pursuit')
        state = helper.VizState()
        self.assertTrue(helper.PLANNED_POSITION_COLORS)
        vehicles = [Vehicle(None, [12, 8]) for _ in range(len(helper.PLANNED_POSITION_COLORS) + 1)]
        road = SimpleNamespace(vehicles=vehicles)
        state.car_colors = {id(vehicle): helper.PLANNED_POSITION_COLORS[index % len(helper.PLANNED_POSITION_COLORS)]
                            for index, vehicle in enumerate(vehicles)}
        for vehicle in vehicles:
            vehicle.road = road
        with patch.dict('os.environ', {'SDL_VIDEODRIVER': 'dummy'}):
            pygame.init()
            try:
                surface = WorldSurface((240, 160), 0, pygame.Surface((240, 160)))
                surface.scaling = 10
                source = pygame.Surface((100, 40))
                source.fill((220, 30, 30))
                pygame.draw.rect(source, (100, 100, 100), (40, 14, 20, 12))
                with patch.object(VehicleGraphics, 'display', VehicleGraphics.__dict__['display']), \
                     patch.object(VehicleGraphics, 'get_color', VehicleGraphics.__dict__['get_color']), \
                     patch.object(pygame.image, 'load', return_value=source) as load, \
                     patch.object(pygame.transform, 'smoothscale', wraps=pygame.transform.smoothscale) as scale, \
                     patch.object(VehicleGraphics, 'blit_rotate', wraps=VehicleGraphics.blit_rotate) as rotate:
                    helper.install_vehicle_graphics_patches(args, state)
                    for index, vehicle in enumerate(vehicles):
                        VehicleGraphics.display(vehicle, surface, offscreen=True)
                        image = rotate.call_args.args[1]
                        paint = image.get_at((20, 20))
                        expected = helper.PLANNED_POSITION_COLORS[index % len(helper.PLANNED_POSITION_COLORS)]
                        for channel, component in enumerate(expected):
                            shaded = (220 * component + 30 * (255 - component)) / 255
                            self.assertAlmostEqual(paint[channel], shaded, delta=5)
                        window = image.get_at((37, 21))
                        self.assertLess(max(window[:3]) - min(window[:3]), 3)
                    self.assertEqual(load.call_count, 1)
                    self.assertEqual(scale.call_count, len(set(helper.PLANNED_POSITION_COLORS)))
            finally:
                pygame.quit()

    def test_car_colors_follow_controlled_vehicle_order_each_run(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        assignment = next(node for node in ast.walk(module) if isinstance(node, ast.Assign)
                          and any(ast.unparse(target) == 'viz_state.car_colors' for target in node.targets))
        code = compile(ast.Module(body=[assignment], type_ignores=[]), '<car colors>', 'exec')
        state = helper.VizState()
        for count in (8, 3):
            vehicles = [object() for _ in range(count)]
            env = SimpleNamespace(unwrapped=SimpleNamespace(controlled_vehicles=vehicles))
            exec(code, {'env': env, 'viz_state': state, 'PLANNED_POSITION_COLORS': helper.PLANNED_POSITION_COLORS})
            self.assertEqual(state.car_colors, {
                id(vehicle): helper.PLANNED_POSITION_COLORS[index % len(helper.PLANNED_POSITION_COLORS)]
                for index, vehicle in enumerate(vehicles)
            })

    def test_real_car_image_tints_follow_palette(self):
        import pygame
        from highway_env.road.graphics import WorldSurface
        from highway_env.vehicle.graphics import VehicleGraphics
        from highway_env.vehicle.kinematics import Vehicle

        args = self.parse_driver_options('--hide_trajectories', '--hide_pure_pursuit')
        state = helper.VizState()
        vehicle = Vehicle(None, [12, 8])
        vehicle.road = SimpleNamespace(vehicles=[vehicle])
        with patch.dict('os.environ', {'SDL_VIDEODRIVER': 'dummy'}):
            pygame.init()
            try:
                surface = WorldSurface((240, 160), 0, pygame.Surface((240, 160)))
                surface.scaling = 10
                with patch.object(VehicleGraphics, 'display', VehicleGraphics.__dict__['display']), \
                     patch.object(VehicleGraphics, 'get_color', VehicleGraphics.__dict__['get_color']), \
                     patch.object(VehicleGraphics, 'blit_rotate', wraps=VehicleGraphics.blit_rotate) as rotate:
                    helper.install_vehicle_graphics_patches(args, state)
                    for index in range(3):
                        state.car_colors[id(vehicle)] = helper.PLANNED_POSITION_COLORS[index]
                        VehicleGraphics.display(vehicle, surface, offscreen=True)
                        paint = rotate.call_args.args[1].get_at((38, 21))
                        self.assertGreater(paint[index], 180)
                        self.assertLess(max(paint[channel] for channel in range(3) if channel != index), 80)
                    grays = []
                    for color in ((0, 0, 0), (15, 15, 15), (200, 200, 200), (255, 255, 255)):
                        state.car_colors[id(vehicle)] = color
                        VehicleGraphics.display(vehicle, surface, offscreen=True)
                        paint = rotate.call_args.args[1].get_at((38, 21))
                        self.assertEqual(paint.r, paint.g)
                        self.assertEqual(paint.g, paint.b)
                        grays.append(paint.r)
                    self.assertGreater(grays[0], 20)
                    self.assertTrue(all(darker < lighter for darker, lighter in zip(grays, grays[1:])))
                    state.car_colors[id(vehicle)] = (255, 128, 0)
                    VehicleGraphics.display(vehicle, surface, offscreen=True)
                    orange = rotate.call_args.args[1].get_at((38, 21))
                    self.assertGreater(orange.r, orange.g)
                    self.assertGreater(orange.g, orange.b)
            finally:
                pygame.quit()

    def test_car_images_render_in_highway_env_offscreen(self):
        import gymnasium
        import numpy as np
        import pygame
        from highway_env.vehicle.graphics import VehicleGraphics

        config = {'controlled_vehicles': 1, 'vehicles_count': 0, 'lanes_count': 2,
                  'screen_width': 400, 'screen_height': 160, 'offscreen_rendering': True}
        args = self.parse_driver_options('--hide_trajectories', '--hide_pure_pursuit')
        with patch.dict('os.environ', {'SDL_VIDEODRIVER': 'dummy'}), \
             patch.object(VehicleGraphics, 'display', VehicleGraphics.__dict__['display']), \
             patch.object(VehicleGraphics, 'get_color', VehicleGraphics.__dict__['get_color']):
            env = gymnasium.make('highway-v0', render_mode='rgb_array', config=config)
            try:
                env.reset(seed=1)
                env.render()
                env.unwrapped.viewer.enabled = True
                boxes = env.render()
                helper.install_vehicle_graphics_patches(args, helper.VizState())
                cars = env.render()
                self.assertEqual(boxes.shape, cars.shape)
                self.assertTrue(np.any(boxes != cars))
                self.assertTrue(np.any((cars[:, :, 0] > 180) & (cars[:, :, 1] < 60)
                                       & (cars[:, :, 2] < 80)))
            finally:
                env.close()
                pygame.quit()

    def test_live_viewer_draws_once_per_step_without_changing_physics(self):
        import gymnasium
        import numpy as np

        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        cycle = next(node for node in ast.walk(module) if isinstance(node, ast.For)
                     and isinstance(node.target, ast.Name) and node.target.id == 'global_counter')
        step_index = next(index for index, node in enumerate(cycle.body)
                          if isinstance(node, ast.Assign) and isinstance(node.value, ast.Call)
                          and ast.unparse(node.value.func) == 'env.step')
        step_code = compile(ast.Module(body=cycle.body[step_index - 1:step_index + 1], type_ignores=[]),
                            '<control step>', 'exec')
        config = {
            'controlled_vehicles': 2, 'vehicles_count': 0, 'lanes_count': 2,
            'simulation_frequency': 60, 'policy_frequency': 2,
            'screen_width': 400, 'screen_height': 160, 'real_time_rendering': False,
            'action': {'type': 'MultiAgentAction', 'action_config': {'type': 'ContinuousAction'}},
        }
        with patch.dict('os.environ', {'SDL_VIDEODRIVER': 'dummy'}):
            plain = gymnasium.make('highway-v0', render_mode=None, config=config)
            visible = gymnasium.make('highway-v0', render_mode='human', config=config)
            try:
                plain.reset(seed=0)
                visible.reset(seed=0)
                namespace = {'args': self.parse_driver_options('--live', '--force_head'),
                             'env': visible, 'action': ([0.1, 0.0], [-0.1, 0.0])}
                viewer = visible.unwrapped.viewer
                with patch.object(viewer, 'display', wraps=viewer.display) as draw:
                    for step in range(3):
                        with self.subTest(step=step):
                            draw.reset_mock()
                            exec(step_code, namespace)
                            plain.step(namespace['action'])
                            draw.assert_called_once()
                            for shown, hidden in zip(visible.unwrapped.controlled_vehicles,
                                                     plain.unwrapped.controlled_vehicles):
                                np.testing.assert_array_equal(shown.position, hidden.position)
                                self.assertEqual(shown.speed, hidden.speed)
                                self.assertEqual(shown.heading, hidden.heading)
                self.assertIsNone(plain.unwrapped.viewer)
            finally:
                visible.close()
                plain.close()

    def test_snapshots_write_one_nonblank_pdf_per_step_without_changing_physics(self):
        import gymnasium
        import highway_env
        import numpy as np

        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        cycle = next(node for node in ast.walk(module) if isinstance(node, ast.For)
                     and isinstance(node.target, ast.Name) and node.target.id == 'global_counter')
        step_index = next(index for index, node in enumerate(cycle.body)
                          if isinstance(node, ast.Assign) and isinstance(node.value, ast.Call)
                          and ast.unparse(node.value.func) == 'env.step')
        snapshot_index = next(index for index, node in enumerate(cycle.body)
                              if index > step_index and isinstance(node, ast.If)
                              and ast.unparse(node.test) == 'args.force_snapshots')
        step_code = compile(ast.Module(body=cycle.body[step_index - 1:snapshot_index + 1], type_ignores=[]),
                            '<snapshot step>', 'exec')
        config = {
            'controlled_vehicles': 2, 'vehicles_count': 0, 'lanes_count': 2,
            'simulation_frequency': 60, 'policy_frequency': 2,
            'screen_width': 400, 'screen_height': 160, 'real_time_rendering': False,
            'action': {'type': 'MultiAgentAction', 'action_config': {'type': 'ContinuousAction'}},
        }
        for live in [False, True]:
            for force_head in [False, True] if live else [False]:
                with self.subTest(live=live, force_head=force_head), TemporaryDirectory() as folder, \
                 patch.dict('os.environ', {'SDL_VIDEODRIVER': 'dummy'}):
                    plain = gymnasium.make('highway-v0', render_mode=None, config=config)
                    capture = gymnasium.make('highway-v0', render_mode='human' if force_head else 'rgb_array',
                                             config={**config, 'offscreen_rendering': not force_head})
                    try:
                        plain.reset(seed=0)
                        capture.reset(seed=0)
                        if force_head:
                            capture.unwrapped.viewer.enabled = True
                        options = (['--live'] if live else ['--headless']) + ['--force_snapshots']
                        if force_head:
                            options.append('--force_head')
                        namespace = {
                            'args': self.parse_driver_options(*options),
                            'env': capture, 'action': ([0.1, 0.0], [-0.1, 0.0]), 'exp_num': 0,
                            'save_simulation_snapshot': helper.save_simulation_snapshot,
                            'viz_state': helper.VizState(),
                        }
                        namespace['viz_state'].last_mc_ms = 123.4
                        for step in range(3):
                            snapshot_path = Path(folder) / 'snapshots' / f'cycle_{step + 1:06d}.pdf'
                            namespace['snapshot_path'] = snapshot_path
                            viewer = capture.unwrapped.viewer
                            drawing = (patch.object(viewer, 'display', wraps=viewer.display)
                                       if viewer is not None else contextlib.nullcontext())
                            with drawing as draw:
                                exec(step_code, namespace)
                                if draw is not None:
                                    draw.assert_called_once()
                            plain.step(namespace['action'])
                            pdf = snapshot_path.read_bytes()
                            self.assertTrue(pdf.startswith(b'%PDF-'))
                            self.assertIn(b'/Count 1', pdf)
                            self.assertIn(b'/Width 400', pdf)
                            self.assertIn(b'/Height 160', pdf)
                            image = capture.unwrapped.viewer.get_image()
                            self.assertGreater(np.ptp(image), 0)
                            np.testing.assert_array_equal(image[0, 0], [229, 235, 239])
                            import pygame

                            state = namespace['viz_state']
                            timing = state._status_font.render('MC time: 123.4 ms', True, (25, 30, 35))
                            expected = pygame.Surface(timing.get_size())
                            expected.fill((229, 235, 239))
                            expected.blit(timing, (0, 0))
                            left = image.shape[1] - timing.get_width() - 8
                            top = (30 - timing.get_height()) // 2
                            np.testing.assert_array_equal(
                                image[top:top + timing.get_height(), left:left + timing.get_width()],
                                np.moveaxis(pygame.surfarray.array3d(expected), 0, 1))
                            for shown, hidden in zip(capture.unwrapped.controlled_vehicles,
                                                     plain.unwrapped.controlled_vehicles):
                                np.testing.assert_array_equal(shown.position, hidden.position)
                                self.assertEqual(shown.speed, hidden.speed)
                                self.assertEqual(shown.heading, hidden.heading)
                        self.assertEqual(len(list(Path(folder).rglob('*.pdf'))), 3)
                        self.assertEqual(capture.unwrapped.viewer.offscreen, not force_head)
                    finally:
                        capture.close()
                        plain.close()

    def test_terminal_live_cycles_save_a_snapshot_without_stepping(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        cycle = next(node for node in ast.walk(module) if isinstance(node, ast.For)
                     and isinstance(node.target, ast.Name) and node.target.id == 'global_counter')
        terminal_blocks = [node for node in cycle.body if isinstance(node, ast.If)
                           and ast.unparse(node.test) in (
                               "res_str == 'FINISHED' and (not found_shortcut) or successed",
                               'res_str == empty_cex')]
        self.assertEqual(len(terminal_blocks), 2)
        for block in terminal_blocks:
            loop = ast.For(target=ast.Name(id='unused', ctx=ast.Store()),
                           iter=ast.Tuple(elts=[ast.Constant(value=0)], ctx=ast.Load()),
                           body=[block], orelse=[])
            code = compile(ast.fix_missing_locations(ast.Module(body=[loop], type_ignores=[])),
                           '<terminal snapshot>', 'exec')
            for enabled in [False, True]:
                with self.subTest(condition=ast.unparse(block.test), enabled=enabled):
                    snapshot = Mock()
                    env = object()
                    path = Path('unused.pdf')
                    namespace = {
                        'args': SimpleNamespace(live=True, force_snapshots=enabled,
                                                allow_blind_steps=0, detailed_archive=False),
                        'res_str': 'FINISHED' if block is terminal_blocks[0] else '|;',
                        'found_shortcut': False, 'successed': False, 'empty_cex': '|;',
                        'nocex_count': 0, 'cycle_mc_timeouts': [], 'good_ones': [], 'env': env, 'snapshot_path': path,
                        'run_id': 0, 'global_counter': 1, 'generated_path_prefix': '',
                        'ucd_config_prios_str': [], 'snapshot_hashes': {}, 'selected_config': None,
                        'show_sim_status': Mock(), 'archive': Mock(), 'print': Mock(),
                        'save_simulation_snapshot': snapshot,
                        'viz_state': helper.VizState(),
                    }
                    exec(code, namespace)
                    if enabled:
                        snapshot.assert_called_once_with(env, path, viz_state=namespace['viz_state'])
                    else:
                        snapshot.assert_not_called()

    def test_force_head_rejects_conflicting_modes(self):
        for options in [('--force_head', '--headless'), ('--live', '--force_head', '--headless')]:
            with self.subTest(options=options), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as failure:
                    self.parse_driver_options(*options)
                self.assertEqual(failure.exception.code, 2)

    def test_live_visual_features_are_available_in_regular_mode(self):
        for options in [('--force_head',), ('--force_head', '--record_video'), ('--force_snapshots',),
                        ('--headless', '--force_snapshots'), ('--force_snapshots', '--record_video'),
                        ('--force_head', '--force_snapshots')]:
            with self.subTest(options=options):
                args = self.parse_driver_options(*options)
                self.assertFalse(args.live)
                self.assertFalse(args.force_head)
                self.assertEqual(args.headless, '--headless' in options)
                self.assertEqual(args.force_snapshots, '--force_snapshots' in options)

    def test_intermediate_frames_are_kept_for_regular_windows_and_videos(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        cycle = next(node for node in ast.walk(module) if isinstance(node, ast.For)
                     and isinstance(node.target, ast.Name) and node.target.id == 'global_counter')
        step_index = next(index for index, node in enumerate(cycle.body)
                          if isinstance(node, ast.Assign) and isinstance(node.value, ast.Call)
                          and ast.unparse(node.value.func) == 'env.step')
        code = compile(ast.Module(body=[cycle.body[step_index - 1]], type_ignores=[]), '<auto render>', 'exec')
        for options, kept in [(('--live',), False), (('--live', '--force_head'), False),
                              (('--live', '--force_snapshots'), False), (('--headless', '--force_snapshots'), False),
                              ((), True), (('--force_head',), True), (('--force_snapshots',), True),
                              (('--headless', '--record_video'), True),
                              (('--headless', '--force_snapshots', '--record_video'), True)]:
            with self.subTest(options=options):
                env = SimpleNamespace(unwrapped=SimpleNamespace(enable_auto_render=True))
                exec(code, {'args': self.parse_driver_options(*options), 'env': env})
                self.assertEqual(env.unwrapped.enable_auto_render, kept)

    def test_runs_start_without_previous_traces_or_plans(self):
        with TemporaryDirectory() as folder:
            prefix = str(Path(folder) / 'generated')
            package = Path(prefix + '_primary')
            package.mkdir()
            kept = ['main.smv', 'script.cmd', 'scaling_info.txt', 'debug_trace_array_FALSE.txt']
            for name in kept + ['debug_trace_array.txt', 'future_point_0.txt', 'future_point_12.txt']:
                (package / name).write_text(name)
            helper.clear_previous_plans(prefix, ['_primary', '_missing'])
            self.assertEqual(sorted(path.name for path in package.iterdir()), sorted(kept))
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        run_loop = next(node for node in module.body
                        if isinstance(node, ast.For) and ast.unparse(node.target) == '(run_id, seedo)')
        statements = [ast.unparse(node) for node in run_loop.body]
        cleanup = statements.index('clear_previous_plans(generated_path_prefix, ucd_config_prios_str)')
        cycle = next(index for index, node in enumerate(run_loop.body)
                     if isinstance(node, ast.For) and ast.unparse(node.target) == 'global_counter')
        self.assertLess(cleanup, cycle)

    def test_both_live_modes_reject_debug_recording_and_replay(self):
        for viewer_options in [(), ('--force_head',), ('--force_snapshots',),
                               ('--force_head', '--force_snapshots')]:
            for debug_option in ['--record_video', '--detailed_archive', '--dryrun']:
                with self.subTest(viewer_options=viewer_options, debug_option=debug_option):
                    with contextlib.redirect_stderr(io.StringIO()):
                        with self.assertRaises(SystemExit) as failure:
                            self.parse_driver_options('--live', *viewer_options, debug_option)
                    self.assertEqual(failure.exception.code, 2)

    def test_driving_engine_is_registered_without_graphics_patches(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        imports = [node for node in module.body if isinstance(node, ast.Import)
                   and any(alias.name in ('gymnasium', 'highway_env') for alias in node.names)]
        namespace = {}
        exec(compile(ast.Module(body=imports, type_ignores=[]), '<driving imports>', 'exec'), namespace)
        self.assertIn('highway-v0', namespace['gymnasium'].registry)

    def test_scheduler_keeps_seeds_without_writing_statistics(self):
        with TemporaryDirectory() as folder:
            scheduler = helper.RunScheduler(folder + '/unused', 2, False, persist=False)
            self.assertEqual(next(scheduler), (0, 0))
            self.assertEqual(next(scheduler), (0, 1))
            scheduler.commit()
            self.assertEqual(next(scheduler), (1, 2))
            scheduler.commit()
            self.assertEqual(list(scheduler), [])
            self.assertEqual(list(Path(folder).iterdir()), [])

    def test_experiment_scheduler_still_persists_seeds(self):
        with TemporaryDirectory() as folder:
            scheduler = helper.RunScheduler(folder, 1, False)
            self.assertEqual(next(scheduler), (0, 0))
            scheduler.commit()
            self.assertEqual(helper.load_run_seed_pairs(folder), [(0, 0)])

    def test_live_library_is_loaded_once(self):
        with patch.object(helper.ctypes, 'CDLL', return_value=Mock()) as loader:
            with patch.object(helper, '_live_morty_lib', None):
                with helper.morty_script_context(live=True) as first:
                    pass
                with helper.morty_script_context(live=True) as second:
                    self.assertIs(first, second)
                loader.assert_called_once()
                self.assertEqual(first.setMortyLiveMode.call_args_list, [call(True), call(True)])

    def test_native_mode_switches_between_selective_planning_and_diagnostics(self):
        library = Mock()
        with patch.object(helper.ctypes, 'CDLL', return_value=library), \
             patch.object(helper, '_live_morty_lib', None), \
             patch.object(helper, 'clean_library_context', return_value=contextlib.nullcontext(library)):
            with helper.morty_script_context(live=True):
                pass
            with helper.morty_script_context(live=False):
                pass
            with helper.morty_script_context(live=True):
                pass
        self.assertEqual(library.setMortyLiveMode.call_args_list, [call(True), call(False), call(True)])

    def test_old_library_is_rejected(self):
        with patch.object(helper.ctypes, 'CDLL', return_value=SimpleNamespace()):
            with patch.object(helper, '_live_morty_lib', None):
                with self.assertRaisesRegex(RuntimeError, 'rebuilding'):
                    with helper.morty_script_context(live=True):
                        self.fail('An old library must not silently run in live mode')

    def test_priority_selection_is_unchanged_and_silent(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        function = next(node for node in module.body
                        if isinstance(node, ast.FunctionDef)
                        and node.name == 'postprocess_selected_config')
        namespace = {}
        exec(compile(ast.Module(body=[function], type_ignores=[]), '<selection>', 'exec'), namespace)
        select = namespace['postprocess_selected_config']
        cases = [
            ('fallback:0|;\nprimary:|;', ('|1', 1, '0|;')),
            ('fallback:0|;\nprimary:FINISHED', ('|0', 0, 'FINISHED')),
            ('fallback:|;\nprimary:|;', ('|X', None, '|;')),
        ]
        for results, expected in cases:
            with self.subTest(results=results):
                with contextlib.redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(select(results, ['primary', 'fallback'], '|;', verbose=False), expected)
                self.assertEqual(output.getvalue(), '')

    def test_live_plotting_never_accesses_plot_data(self):
        module = ast.parse(Path(__file__).with_name('morty.py').read_text())
        blocks = [node for node in ast.walk(module)
                  if isinstance(node, ast.If) and ast.unparse(node.test) == 'not args.live'
                  and any(isinstance(child, ast.Call) and isinstance(child.func, ast.Name)
                          and child.func.id.startswith('plot_') for child in ast.walk(node))]
        self.assertEqual(len(blocks), 2)
        for force_head in [False, True]:
            for block in blocks:
                exec(compile(ast.Module(body=[block], type_ignores=[]), '<plots>', 'exec'),
                     {'args': SimpleNamespace(live=True, force_head=force_head)})


if __name__ == '__main__':
    unittest.main()