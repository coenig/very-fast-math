"""Run one live task-11 experiment and print one PROBE JSON record per simulated cycle."""

import json
from pathlib import Path
import runpy
import sys
from unittest.mock import patch

from highway_env.envs.common.abstract import AbstractEnv

from morty.evaluate_location_state import read_trace
from morty.junction_conflict_geometry import Junction, state_poses, witness_overlaps
from morty.morty_helper import load_morty_config


def planned_cycle(driver):
    selected = driver.selected_cnt
    result = {'cycle': driver.global_counter + 1, 'selected': selected}
    if selected is None:
        return result  # Morty assigns a placeholder package on blind steps.

    name = driver.selected_config
    folder = Path(driver.generated_path_prefix + name)
    config = driver.d[name]
    if 'INVAR cnt = 0 | !veh_2_and_veh_1_zone_c01_c21;' not in (folder / 'EnvModel.smv').read_text():
        raise ValueError(f'{folder}: missing task-11 merge invariant for cars 1 and 2')
    states = read_trace((folder / 'debug_trace_array.txt').read_text(), (folder / 'main.smv').read_text())
    junction = Junction(config)
    cars = config['NONEGOS']
    if len(states) < 2 or any(state_poses(junction, state, cars) is None for state in states[1:]):
        raise ValueError(f'{folder}: missing or incomplete future states at cycle {result["cycle"]}')

    result['config'] = name
    result['overlaps_after_init'] = len(witness_overlaps(junction, states, cars, 0.1))
    fields = ('on_straight_section', 'traversion_from', 'traversion_to', 'abs_pos')
    result['cars'] = [[states[0][f'env.veh___6{i}9___.{key}'] for key in fields] for i in (0, 1)]
    return result


def main():
    if load_morty_config()['#TEMPLATE']['UCD_EXP_NUM'] != 11:
        raise SystemExit('This probe requires the task-11 fixed-turn configuration.')
    step = AbstractEnv.step

    def checked_step(env, action):
        # runpy exposes the running driver as __main__ until the simulation finishes.
        result = planned_cycle(sys.modules['__main__'])
        observation = step(env, action)
        result['crashed'] = [i for i, vehicle in enumerate(env.controlled_vehicles) if vehicle.crashed]
        print('PROBE', json.dumps(result), flush=True)
        return observation

    with patch.object(AbstractEnv, 'step', checked_step), patch.object(sys, 'argv', ['morty.morty', '--live', '--num_runs', '1']):
        runpy.run_module('morty.morty', run_name='__main__', alter_sys=True)


if __name__ == '__main__':
    main()
