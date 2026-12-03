from ctypes import create_string_buffer, sizeof

import gymnasium
import highway_env
from gymnasium.wrappers import RecordVideo


# gymnasium < 1.0 names these start_video_recorder/close_video_recorder.
def _start_recording(env, video_name):
    if hasattr(RecordVideo, 'start_recording'):
        env.start_recording(video_name)
    else:
        env.start_video_recorder()


def _stop_recording(env):
    if hasattr(RecordVideo, 'stop_recording'):
        env.stop_recording()
    else:
        env.close_video_recorder()


def _update_recorded_cycle_frame(env):
    if not getattr(env, 'recording', False):
        return
    frames = getattr(env, 'recorded_frames', None)
    if not isinstance(frames, list):
        frames = getattr(getattr(env, 'video_recorder', None), 'recorded_frames', None)
    if not isinstance(frames, list) or not frames:
        return
    frame = env.env.render()
    if isinstance(frame, list):
        frame = frame[-1] if frame else None
    if frame is not None:
        frames[-1] = frame


_active_recording = None  # (RecordVideo env, video folder, video name prefix) of the current run.


def _save_interrupted_recording():
    global _active_recording
    if _active_recording is None:
        return
    env, folder, prefix = _active_recording
    _active_recording = None
    if not getattr(env, 'recording', False):
        return
    print("Run interrupted; saving the video recorded so far...", flush=True)
    try:
        _stop_recording(env)
        for video_file in glob.glob(f"{folder}/{prefix}[-.]*"):
            name = os.path.basename(video_file).replace(prefix, f"{prefix}_interrupted", 1)
            os.rename(video_file, os.path.join(folder, name))
        print(f"Saved {folder}/{prefix}_interrupted*", flush=True)
    except Exception as error:
        print(f"Could not save the interrupted video: {error}", flush=True)

import os
import sys
import shutil
import argparse
import numpy as np
import json
import re
from pathlib import Path
import glob
from time import perf_counter
from .morty_helper import (
    ensure_empty_file, min_max_curr, dpoint_following_angle,
    maxDifferenceArray, inverseSortingArray, _latest_nuxmv_runtime_seconds,
    _hash_file, _snapshot_configs, _save_configs_to_archive, _save_source_configs_to_archive,
    _save_merged_config_to_archive, archive, morty_script_context,
    VizState, PLANNED_POSITION_COLORS, install_vehicle_graphics_patches, install_world_surface_patches,
    RunScheduler, MCConfigSelector, load_morty_config, load_run_settings, load_visualization_settings,
    snapshot_mc_results_offsets, run_reached_threshold, discard_run,
    clear_previous_plans, randomize_until_collision_free, shortcut_bmc_bound,
    save_simulation_snapshot,
    IDENTITY_FRAME, fixed_section_frames, fixed_section_lengths, frame_to_world, world_to_frame,
    recycle_junction_vehicles, reset_world_surface_camera,
    install_window_close_handler, install_x11_io_error_hook,
)
from .persistent_solver import PersistentSolverPool
import platform


parser = argparse.ArgumentParser(
                    prog='morty',
                    description='Model Checking based planning',
                    epilog='Bye!')
parser.add_argument('--record_video', action='store_true',
                    help='Record a video of the run. Default: False')
parser.add_argument('--hide_trajectories', action='store_true',
                    help='Hide trajectory lines for each vehicle in visualization. Default: False')
parser.add_argument('--show_prio_numbers', action='store_true',
                    help='Show priority numbers along trajectories. Default: False')
parser.add_argument('--hide_pure_pursuit', action='store_true',
                    help='Hide live pure-pursuit target dot and line for each vehicle. Default: False')
parser.add_argument('--hide_planned_positions', action='store_true',
                    help='Hide live planned positions for each vehicle. Default: False')
parser.add_argument('--vehicle_label_size', '--vehicle-label-size', type=int, default=18,
                    help='Vehicle ID font size in pixels (positive integer). Default: 18')
parser.add_argument('--planned_position_marker_size', '--planned-position-marker-size', type=int, default=3,
                    help='Planned-position marker radius in pixels (positive integer). Default: 3')
parser.add_argument('--legacy_car_boxes', '--legacy-car-boxes', dest='car_images', action='store_false',
                    help='Render legacy vehicle boxes instead of the default car images. Default: False')
parser.add_argument('--detailed_archive', action='store_true',
                    help='Stores detailed archive of the run in a subfolder. Default: False')
parser.add_argument('--force', action='store_true',
                    help='Force deleting of existing result files and work folders. Default: False')
parser.add_argument('--press', action='store_true',
                    help='Delete only the work folders (excludes --force). Default: False')
parser.add_argument('--dryrun', action='store_true',
                    help='Perform a dry run recreating all plots without running the model checker. Default: False')
parser.add_argument('--headless', action='store_true',
                    help='Run without opening the simulation UI window. Default: False')
parser.add_argument('--live', action='store_true',
                    help='Driving-only mode: no visualization, debug artifacts, or experiment statistics.')
parser.add_argument('--force_head', action='store_true',
                    help='Show the simulation window, also with --live (debugging and statistics stay disabled). '
                         'Regular mode shows it unless --headless.')
parser.add_argument('--force_snapshots', action='store_true',
                    help='Save one simulation-state PDF per cycle, with or without a window.')
parser.add_argument('--num_runs', '-n', type=int, default=100,
                    help='Number of runs to retain. Default: 100')
args = parser.parse_args()

if args.num_runs < 0:
    parser.error('--num_runs must be a nonnegative integer')
if args.vehicle_label_size <= 0:
    parser.error('--vehicle_label_size must be a positive integer')
if args.planned_position_marker_size <= 0:
    parser.error('--planned_position_marker_size must be a positive integer')
try:
    config_sources = {} if args.detailed_archive else None
    d = load_morty_config(source_files=config_sources)
    archive_config = d if args.detailed_archive else None
    vars(args).update(load_run_settings(d['#TEMPLATE']))
    vars(args).update(load_visualization_settings(d['#TEMPLATE']))
except (OSError, ValueError, KeyError, TypeError) as error:
    parser.error(f'Invalid morty/envmodel_config.tpl.json: {error}')

if args.force_head and args.headless:
    parser.error('--force_head cannot be combined with --headless')
if args.dryrun and args.mc_selection != 'all':
    parser.error('--dryrun does not support replaying selective-planning archives')
if args.mc_selection == 'all' and (args.shortcut_bmc_slack is not None or args.shortcut_probe_points
                                   or args.persistent_solver):
    parser.error('UCD_SHORTCUT_BMC_SLACK, UCD_SHORTCUT_PROBE_POINTS and UCD_PERSISTENT_SOLVER '
                 'require UCD_MC_SELECTION priority or adaptive')
if (args.live or (args.mc_selection != 'all' and not args.dryrun)) and platform.system() == 'Linux' and shutil.which('timeout') is None:
    parser.error('Live and selective planning require the coreutils timeout command on Linux')

persistent_pool = None
if args.persistent_solver:
    import atexit
    persistent_pool = PersistentSolverPool(d['#TEMPLATE'].get('_EXTERNAL_PATH', './external'))
    atexit.register(persistent_pool.close)

if args.live:
    if args.dryrun or args.record_video or args.detailed_archive:
        parser.error('--live cannot be combined with --dryrun, --record_video, or --detailed_archive')
    args.headless = not args.force_head
    args.hide_trajectories = True
    args.hide_pure_pursuit = True
    args.hide_planned_positions = True
else:
    args.force_head = False  # Regular mode already has a recordable window unless --headless.

if not args.live:
    import matplotlib
    matplotlib.use('Agg')
    from .morty_debug_plots import (
        plot_cex_lengths, plot_cex_lengths_cumulative,
        plot_mc_runtimes, plot_mc_runtimes_cumulative,
    )

if args.dryrun:
    if args.force or args.detailed_archive:
        print("Error: --dryrun cannot go together with --force or --detailed_archive. Exiting.")
        exit(1)

if args.press:
    if args.force:
        print("Error: --press cannot go together with --force. Exiting.")
        exit(1)

# COP: All highway-env rendering monkey-patches live in morty_helper.py so this
# file stays focused on the model-checking logic. viz_state holds the shared
# drawing state (trajectories, pure-pursuit targets, planned positions).
viz_state = VizState()
if not args.live or args.force_head or args.force_snapshots:
    install_vehicle_graphics_patches(args, viz_state)
if not args.headless:
    install_window_close_handler()
if args.record_video:
    import atexit
    import signal
    atexit.register(_save_interrupted_recording)
    install_x11_io_error_hook(_save_interrupted_recording)
    for _signal_name in ('SIGTERM', 'SIGHUP'):
        if hasattr(signal, _signal_name):
            signal.signal(getattr(signal, _signal_name), lambda signum, frame: sys.exit(128 + signum))

def show_sim_status(text, mc_running=False):
    if not args.headless:
        viz_state.set_status(env, text, mc_running=mc_running)


def run_planning_script(script, result, description, config_name=None):
    if config_name is not None:
        if args.dryrun:
            raise ValueError('Selective model checking is unavailable during replay')
        if (config_name not in ucd_config_prios_str or script.count('.runMCJobs[16]') != 1
            or '.prepareInputForMortyUCD' in script):
            raise ValueError('Invalid selective model-checking request')
        for name in ucd_config_prios_str:
            Path(generated_path_prefix + name + '/debug_trace_array.txt').write_text('')
        script = script.replace('.runMCJobs[16]', f'.runMCJob[{config_name}]', 1)
    cycle = f"Cycle {global_counter + 1}"
    phase = "Replaying trace" if args.dryrun else "MC pipeline running"
    show_sim_status(f"{cycle} | {phase} ({description})", mc_running=not args.dryrun)
    try:
        with viz_state.measure_mc_query(enabled=not args.dryrun):
            with morty_script_context(live=args.live or config_name is not None) as morty_lib:
                output = morty_lib.expandScript(script.encode('utf-8'), result, sizeof(result))
    except BaseException:
        show_sim_status(f"{cycle} | Planning interrupted or failed")
        raise
    show_sim_status(f"{cycle} | Processing results")
    return output


def write_bmc_bound(config_name, bound):
    path = Path(generated_path_prefix + config_name + '/script.cmd')
    text = path.read_text()
    updated = re.sub(r'(msat_check_invar_bmc[^\n]*-k )\d+', lambda match: match.group(1) + str(bound), text)
    if updated != text:
        path.write_text(updated)


def run_persistent_query(solver_script, output_script, result, description, config_name):
    package = generated_path_prefix + config_name
    bmc_command = next((line.strip() for line in Path(package + '/script.cmd').read_text().splitlines()
                        if 'msat_check_invar_bmc' in line), None)
    show_sim_status(f"Cycle {global_counter + 1} | MC pipeline running ({description})", mc_running=True)
    with viz_state.measure_mc_query():
        for name in ucd_config_prios_str:
            Path(generated_path_prefix + name + '/debug_trace_array.txt').write_text('')
        try:
            trace = persistent_pool.check(package, bmc_command) if bmc_command else None
        except (TimeoutError, RuntimeError) as error:
            print(f"Warning: persistent nuXmv query failed for {config_name}: {error}")
            trace = ''
        if trace is not None:
            Path(package + '/debug_trace_array.txt').write_text(trace)
    if trace is None: # Unsupported model layout.
        return run_planning_script(solver_script, result, description, config_name)
    show_sim_status(f"Cycle {global_counter + 1} | Processing results")
    with morty_script_context(live=True) as morty_lib:
        return morty_lib.expandScript(output_script.encode('utf-8'), result, sizeof(result))


def run_adaptive_planning(input_script, solver_script, future_points, empty_cex, priority_floor, plan_priority=None,
                          output_script=None):
    input_result = create_string_buffer(2000)
    with morty_script_context(live=True) as morty_lib:
        morty_lib.expandScript(input_script.encode('utf-8'), input_result, sizeof(input_result))
    result = create_string_buffer(100000)
    for config_index, point_index in config_selector.queries(len(future_points), priority_floor, plan_priority):
        config_name = ucd_config_prios_str[config_index]
        shortcut = point_index is not None
        target = "INVARSPEC !(TRUE " + future_points[point_index] + ");" if shortcut else spec_res
        write_spec_to_main_smv(config_name, target)
        if args.shortcut_bmc_slack is not None:
            write_bmc_bound(config_name, shortcut_bmc_bound(point_index, args.shortcut_bmc_slack, bmc_cnt)
                            if shortcut else bmc_cnt)
        description = f"shortcut {point_index + 1}" if shortcut else "full plan"
        started = perf_counter()
        description = f"{description}, config {config_index + 1}/{len(ucd_config_prios_str)}"
        if persistent_pool is not None:
            output = run_persistent_query(solver_script, output_script, result, description, config_name)
        else:
            output = run_planning_script(solver_script, result, description, config_name)
        blind, chosen, response = postprocess_selected_config(
            output.decode().strip(), ucd_config_prios_str, empty_cex, verbose=False)
        success = response != empty_cex
        if success and chosen != config_index:
            raise RuntimeError('A skipped MC configuration supplied a stale result')
        config_selector.record(config_index, shortcut, success, perf_counter() - started)
        if success:
            return blind, chosen, response, point_index
    return '|X', None, empty_cex, None

import numpy as np


# Load parameters from JSON.
ucd_config_prios_str = [s for s in d["#TEMPLATE"]["UCD_CONFIG_PRIOS"].split(';') if s] # only non-empty strings
generated_path_prefix = d["#TEMPLATE"]["_GENERATED_PATH"]

# Delete old results from Python side and check folder consistence with --dryrun
any = False
for res_path in glob.glob(generated_path_prefix + "*"):
    if Path(res_path).is_dir():
        any = True
        if args.force:
            print(f"Directory {res_path} already exists. Deleting because --force is set.")
            shutil.rmtree(res_path)
            if Path(res_path).is_dir():
                print(f"Error: failed to delete {res_path}. Exiting.")
                exit(1)
            else: 
                print(f"Successfully deleted {res_path}. Continuing.")
        elif args.press:
            if res_path == generated_path_prefix:
                print(f"Results directory {res_path} skipped because --press (not --force) is set.")
            else:
                print(f"Non-results directory {res_path} already exists. Deleting because --press is set.")
                shutil.rmtree(res_path)
                if Path(res_path).is_dir():
                    print(f"Error: failed to delete {res_path}. Exiting.")
                    exit(1)
                else: 
                    print(f"Successfully deleted {res_path}. Continuing.")
        elif args.dryrun:
            pass
        else:
            print(f"Error: Results folder {res_path} already exists.")

if any and not args.force and not args.press and not args.dryrun:
    print("Use --force or --press to auto-remove existing folders. Exiting.")
    exit(1)

if args.dryrun and (not Path(generated_path_prefix).is_dir() or not Path(generated_path_prefix + "/" + "detailed_archive").is_dir()):
    print("Error: No existing results folders found, cannot perform dry run. Exiting.")
    exit(1)
# EO Delete old results from Python side

# Create EnvModels. (Even for dry run since we need the jsons.)
dummy_result = create_string_buffer(2000)
script_envmodels = r"""
@{./src/templates/}@.stringToHeap[MY_PATH]
@{../../morty/envmodel_config.tpl.json}@.generateEnvmodels
"""
with morty_script_context(live=args.live) as morty_lib:
    dummy_result = morty_lib.expandScript(script_envmodels.encode('utf-8'), dummy_result, sizeof(dummy_result)).decode()
if args.detailed_archive:
    try:
        generated_sources = {}
        load_morty_config(source_files=generated_sources)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(f'Invalid morty/envmodel_config.tpl.json after model generation: {error}')
    if generated_sources != config_sources:
        parser.error('Task configuration files changed during model generation; rerun to archive consistent sources')
# EO Create EnvModels.
    
with open('morty/envmodel_config.json') as f:
    d = json.load(f) # Take only the [0]th config here assuming all are equal; if the "selected" is needed (for example), treat separately below.
    nonegos = d[ucd_config_prios_str[0]]["NONEGOS"]
    num_actual_lanes = d[ucd_config_prios_str[0]]["NUMLANES"]
    num_technical_lanes = d[ucd_config_prios_str[0]]["LATERAL_LC_GRANULARITY"] + num_actual_lanes
    maxspeed = d[ucd_config_prios_str[0]]["MAXSPEEDNONEGO"]
    backward_driving_car_ids_str = d[ucd_config_prios_str[0]]["BACKWARD_DRIVING_CAR_IDS"]
    # min_time_between_lcs = d[ucd_config_prios_str[0]]["MIN_TIME_BETWEEN_LANECHANGES"]       # HERE we DO make a difference, see below!
    max_speed = d[ucd_config_prios_str[0]]["MAXSPEEDNONEGO"]
    max_start_speed = min(d[ucd_config_prios_str[0]]["MAXSTARTSPEEDNONEGO_UCD"], max_speed)
    min_start_speed = min(d[ucd_config_prios_str[0]]["MINSTARTSPEEDNONEGO_UCD"], max_start_speed)
    exp_num = d[ucd_config_prios_str[0]]["UCD_EXP_NUM"]
    use_shortcut = d[ucd_config_prios_str[0]]["UCD_USE_SHORTCUT"]
    dist_scale = d[ucd_config_prios_str[0]]["DISTANCESCALING"] / 1000
    time_scale = d[ucd_config_prios_str[0]]["TIMESCALING"] / 1000
    bmc_cnt = d[ucd_config_prios_str[0]]["BMC_CNT"]
    # distance_formula_pp = d[ucd_config_prios_str[0]]["UCD_FORMULA_PP_DISTANCE"]             # HERE we DO make a difference, see below!
    vel_scale = dist_scale / time_scale  # velocity = distance / time
    section_frames = fixed_section_frames(d[ucd_config_prios_str[0]])
    if exp_num == 11:
        section_lengths = fixed_section_lengths(d[ucd_config_prios_str[0]])
        # MC braking capability in m/s^2 (MC accel is in MC velocity units per MC step).
        recycle_brake_decel = -d[ucd_config_prios_str[0]]["MINACCELNONEGO"] / vel_scale * time_scale

    if backward_driving_car_ids_str.endswith(')@'):
        backward_driving_car_ids_str = backward_driving_car_ids_str[:-2]
    if backward_driving_car_ids_str.startswith('@('):
        backward_driving_car_ids_str = backward_driving_car_ids_str[2:]
    if backward_driving_car_ids_str:
        backward_driving_car_ids = [int(x) for x in backward_driving_car_ids_str.split(")@@(")]
    else:
        backward_driving_car_ids = []
# EO Load parameters from JSON.

# Note: Backward-driving cars are modeled on Highway-env side as forward-driving, backward-facing,
# (because of Highway-env's low-level control model which is not symmetrical when driving backwards),
# only on MC side as backward-driving, forward-facing. This has to be modeled on the interface.


# NOTE: Update the master_templates/note.txt whan something changes here.
SPECS = []      # Predefined specs as checked in the experiments. (Collision-freedom is implicit.)
SUCC_CONDS = [] # Conditions determining success of the specs.

SPECS.append("INVARSPEC !(@{ env.veh___6[i]9___.v = 0 }@.for[[i], 0, %r, 1, & ]);" % (nonegos - 1)) # 0: All cars stopped.

TARGET_VEL = 50 # Target velocity in real-world m/s.
MC_TARGET_VEL = int(TARGET_VEL * vel_scale) # Scaled to MC-space.
SPECS.append("INVARSPEC !(@{ env.veh___6[i]9___.v = %r }@.for[[i], 0, %r, 1, & ]);" % (MC_TARGET_VEL, nonegos - 1)) # 1: All cars at target velocity.

SPECS.append("INVARSPEC !(@{ env.veh___609___.on_lane_max = env.veh___6[i]9___.on_lane_max}@.for[[i], 1, %r, 1, & ]);" % (nonegos - 1)) # 2: All cars at max one lane width apart in lateral direction.

TARGET_DIST = 20 # Target distance in real-world meters.
TARGET_VEL_LOW = 10 # Target velocity lower bound in real-world m/s.
TARGET_VEL_HIGH = 20 # Target velocity upper bound in real-world m/s.
MC_TARGET_DIST = int(TARGET_DIST * dist_scale) # Scaled to MC-space.
MC_TARGET_VEL_LOW = int(TARGET_VEL_LOW * vel_scale) # Scaled to MC-space.
MC_TARGET_VEL_HIGH = int(TARGET_VEL_HIGH * vel_scale) # Scaled to MC-space.
SPECS.append(f"""INVARSPEC !(env.veh___609___.abs_pos >= env.veh___619___.abs_pos - {MC_TARGET_DIST}
 & env.veh___619___.abs_pos >= env.veh___629___.abs_pos - {MC_TARGET_DIST}
 & env.veh___629___.abs_pos >= env.veh___639___.abs_pos - {MC_TARGET_DIST}
 & env.veh___639___.abs_pos >= env.veh___649___.abs_pos - {MC_TARGET_DIST}
 & env.veh___609___.abs_pos <= env.veh___619___.abs_pos
 & env.veh___619___.abs_pos <= env.veh___629___.abs_pos
 & env.veh___629___.abs_pos <= env.veh___639___.abs_pos
 & env.veh___639___.abs_pos <= env.veh___649___.abs_pos
 & env.veh___609___.v <= {MC_TARGET_VEL_LOW}
 & env.veh___619___.v <= {MC_TARGET_VEL_LOW}
 & env.veh___629___.v <= {MC_TARGET_VEL_LOW}
 & env.veh___639___.v <= {MC_TARGET_VEL_LOW}
 & env.veh___649___.v >= {MC_TARGET_VEL_HIGH}
);
""") # 3: All cars longitudinally close to each other, one drives faster.

SPECS.append(("INVARSPEC !(env.veh___609___.abs_pos - env.veh___6%r9___.abs_pos < %r " % (nonegos - 1, int(50 * dist_scale))) 
             + ("@{& env.veh___6@{[i] - 1}@.eval[0]9___.abs_pos > env.veh___6[i]9___.abs_pos}@*.for[[i], 1, %r]);" % (nonegos - 1))) 
            # 4: Reversed order of cars, i.e. the first car is the one with the highest abs_pos.

SPECS.append(r"""INVARSPEC TRUE;""") # 5: Benchmark 1.
SPECS.append(r"""INVARSPEC FALSE;""") # 6: Benchmark 2.

SPECS.append(f"INVARSPEC !(env.veh___609___.abs_pos >= env.veh___6{nonegos - 1}9___.abs_pos & env.veh___619___.abs_pos <= env.veh___629___.abs_pos);") # 7

SPECS.append(r"""INVARSPEC !(env.veh___609___.lane_b0 & !env.veh___609___.lane_b1);""") # 8: Car 609 reaches leftmost lane (b0)

DIST_EXP_9 = 475;
DIST_EXP_9_MC = int(DIST_EXP_9 * dist_scale)
SPECS.append(f"""INVARSPEC !(@{{env.veh___6@{{[i]}}@.eval[0]9___.abs_pos > {DIST_EXP_9_MC}}}@*.for[[i], 0, {nonegos - 1}, 1, &]);""") 
# 9: Only reach some distance.

DIST_EXP_10 = 40;
DIST_EXP_10_MC = int(DIST_EXP_10 * dist_scale)
SPECS.append(f"""INVARSPEC !(@{{env.veh___6@{{[i]}}@.eval[0]9___.is_on_sec_1 = 1 & env.veh___6@{{[i]}}@.eval[0]9___.abs_pos > {DIST_EXP_10_MC}}}@*.for[[i], 0, {nonegos - 1}, 1, &]);""")
# 10 Reach next section

# 11: Junction (sections 0 -> 1 west to east, 2 -> 3 north to south): all cars have crossed. Even car IDs start west, odd ones north.
SPECS.append("INVARSPEC !(" + " & ".join(f"env.veh___6{i}9___.is_on_sec_{1 + 2 * (i % 2)} = 1 & env.veh___6{i}9___.abs_pos > 5" for i in range(nonegos)) + ");")

SUCC_CONDS.append(lambda: all(x < 1 for x in egos_v))
SUCC_CONDS.append(lambda: all(abs(x - TARGET_VEL) < 1 for x in egos_v))
SUCC_CONDS.append(lambda: maxDifferenceArray(egos_y[:-1]) < 4)
SUCC_CONDS.append(lambda: egos_x[0] >= egos_x[1] - TARGET_DIST and egos_x[1] >= egos_x[2] - TARGET_DIST and egos_x[2] >= egos_x[3] - TARGET_DIST and egos_x[3] >= egos_x[4] - TARGET_DIST
                  and egos_v[0] <= TARGET_VEL_LOW and egos_v[1] <= TARGET_VEL_LOW and egos_v[2] <= TARGET_VEL_LOW and egos_v[3] <= TARGET_VEL_LOW and egos_v[4] >= TARGET_VEL_HIGH)
SUCC_CONDS.append(lambda: inverseSortingArray(egos_x))
SUCC_CONDS.append(lambda: True)
SUCC_CONDS.append(lambda: True)
SUCC_CONDS.append(lambda: egos_x[0] >= egos_x[nonegos - 1] and egos_x[1] <= egos_x[2]) # 7
SUCC_CONDS.append(lambda: False) # 8
SUCC_CONDS.append(lambda: all(x > DIST_EXP_9 for x in egos_x)) # 9
SUCC_CONDS.append(lambda: False) # 10
SUCC_CONDS.append(lambda: False) # 11 - no success condition for now as we use it as infinite scenario.

addons = [''] * len(SPECS) # Add to main.smv depending on the experiment.
ADDONS_CORE_DENOTER = "UCD addons"
ADDONS_BEGIN_DENOTER = "-- " + ADDONS_CORE_DENOTER + " --\n"
ADDONS_END_DENOTER = "-- EO " + ADDONS_CORE_DENOTER + " --\n"

for i in range(0, len(SPECS)):
    addons[i] += ADDONS_BEGIN_DENOTER
    addons[i] += f"-- UCD experiment{i} --\n"

MC_MIN_V_FORWARD = int(10 * vel_scale)
MC_MAX_V_BACKWARD = int(-10 * vel_scale)
addons[7] += f"""
-- INVAR env.veh___609___.v >= {MC_MIN_V_FORWARD};
-- INVAR env.veh___619___.v <= {MC_MAX_V_BACKWARD};
TRANS (((env.veh___619___.abs_pos - env.veh___609___.abs_pos) < 0)
       != ((next(env.veh___619___.abs_pos) - next(env.veh___609___.abs_pos)) < 0))
       -> ((env.veh___609___.on_normalized_lane = next(env.veh___609___.on_normalized_lane)) & 
          (env.veh___619___.on_normalized_lane = next(env.veh___619___.on_normalized_lane)));
"""

for i in range(2, nonegos):
    addons[7] += f"INVAR env.veh___6{i}9___.v = 0;\n"

addons[8] += f"INVAR env.veh___609___.v >= {MC_MIN_V_FORWARD};\n"
for i in range(1, nonegos):
    addons[8] += f"INVAR env.veh___6{i}9___.v = 0;\n"

addons[9] += f"""
-- INIT env.section_0_segment_0_max_lane != env.section_0_segment_1_max_lane;
-- INIT env.section_0_segment_0_min_lane != env.section_0_segment_1_min_lane;
-- INIT env.section_0_segment_1_max_lane != env.section_0_segment_2_max_lane;
-- INIT env.section_0_segment_1_min_lane != env.section_0_segment_2_min_lane;
INIT env.section_0_segment_0_min_lane = 0;
INIT env.section_0_segment_0_max_lane = 3;
INIT env.section_0_segment_0_pos_begin = {0 * dist_scale};
INIT env.section_0_segment_1_min_lane = 1;
INIT env.section_0_segment_1_max_lane = 2;
INIT env.section_0_segment_1_pos_begin = {250 * dist_scale};
INIT env.section_0_segment_2_min_lane = 0;
INIT env.section_0_segment_2_max_lane = 2;
INIT env.section_0_segment_2_pos_begin = {285 * dist_scale};
INIT env.section_0_segment_3_min_lane = 0;
INIT env.section_0_segment_3_max_lane = 1;
INIT env.section_0_segment_3_pos_begin = {310 * dist_scale};
INIT env.section_0_segment_4_min_lane = 0;
INIT env.section_0_segment_4_max_lane = 2;
INIT env.section_0_segment_4_pos_begin = {340 * dist_scale};
"""

# addons[10] += f"INIT     env.section_0_end < 100;\n"
addons[10] += f"""
    INIT env.section_1.source.x = 165;
    INIT env.section_1.source.y = 35;
    INIT env.section_1.angle_raw = 1;
    INIT env.outgoing_connection_0_of_section_0 = 1;
"""
for i in range(0, nonegos):
    addons[10] += f"INVAR env.cnt > 3 -> !env.veh___6{i}9___.lane_b0;\n"

# 11
for i in range(0, nonegos): # No turning in the junction (for now).
    addons[11] += f"INVAR env.veh___6{i}9___.is_traversing_from_sec_0_to_sec_3 = 0 & env.veh___6{i}9___.is_traversing_from_sec_2_to_sec_1 = 0;\n"
    addons[11] += f"INVAR env.veh___6{i}9___.v >= @{{UCD_JUNCTION_MIN_SPEED}}@.eval[0];\n"



for i in range(0, len(SPECS)):
    addons[i] += ADDONS_END_DENOTER


if args.headless:
    if not args.record_video:
        os.environ['SDL_VIDEODRIVER'] = 'dummy'  # No rendering at all.
    elif platform.system() == 'Windows':
        os.environ['SDL_VIDEODRIVER'] = 'windows'
        os.environ['SDL_VIDEO_WINDOW_POS'] = '-32000,-32000'
    else:
        os.environ['SDL_VIDEODRIVER'] = 'offscreen'  # Render to memory buffer, no X11.

# Best so far:
# ACCEL_RANGE = 6
ACCEL_RANGE = 6

# highway-env control period [Hz]. morty runs exactly one env.step per MC step, so the
# real duration of one policy step (1/POLICY_FREQUENCY) must equal the real duration the
# MC assigns to one step (1/time_scale). The MCIMMEDIATE acceleration integrates over this
# window; a mismatch would make the cars systematically under-/overshoot the MC points.
POLICY_FREQUENCY = 2  # [Hz]
if POLICY_FREQUENCY != time_scale:
    print(f"WARNING: POLICY_FREQUENCY ({POLICY_FREQUENCY}) != time_scale ({time_scale}); "
          f"one env.step no longer equals one MC step. Set TIMESCALING = {int(POLICY_FREQUENCY * 1000)} "
          f"or POLICY_FREQUENCY = {time_scale} to keep the MCIMMEDIATE acceleration exact.")

# Minimum straight-line distance [m] to the pure-pursuit target. Floors the lookahead so
# the steering law stays well-defined if the car is very close to / past the target point.
MIN_LOOKAHEAD = 1.0
# Effective wheelbase [m] for the pure-pursuit curvature law. highway-env's bicycle
# model gives heading_rate ~ v * delta / L with L ~ vehicle LENGTH (5 m). Larger values
# steer more gently, smaller values more aggressively.
PP_WHEELBASE = 5.0

MAX_EXPs = args.num_runs

good_ones = []
all_cex_length_histories = {}
all_selected_runtime_histories = {}

def collapse_empty_lines(text): # Replace n > 1 empty lines with exactly one empty line.
    return re.sub(r'\n\s*\n+', '\n\n', text)

def write_spec_to_main_smv(ucd_config_str, spec_str):
    with open(generated_path_prefix + ucd_config_str + "/main.smv", "r+") as f:
        content = f.read()

        invarspec_idx = content.find("INVARSPEC") # Cut out SPEC and replace with new one.
        if invarspec_idx == -1:
            print(f"Error: no INVARSPEC found in {generated_path_prefix + ucd_config_str + '/main.smv'}. Failing fast...")
            exit(1)
        else:
            semicolon_idx = content.find(";", invarspec_idx)
            if semicolon_idx != -1:
                content = content[:invarspec_idx] + spec_str + content[semicolon_idx + 1:]

        f.seek(0)
        f.write(collapse_empty_lines(content))
        f.truncate()
    
def write_addons_to_main_smv(ucd_config_str, addons_str):
    with open(generated_path_prefix + ucd_config_str + "/main.smv", "r+") as f:
        content = f.read()

        begin_idx = content.find(ADDONS_BEGIN_DENOTER) # Cut out addons, if there, and replace with new ones.
        end_idx = content.find(ADDONS_END_DENOTER)
        if begin_idx != -1 and end_idx != -1:
            content = content[:begin_idx] + content[end_idx + len(ADDONS_END_DENOTER):]

        content = content.replace("--EO-ADDONS", addons_str + "\n--EO-ADDONS")

        f.seek(0)
        f.write(collapse_empty_lines(content))
        f.truncate()

specification = create_string_buffer(2000)
with morty_script_context(live=args.live) as morty_lib:
    spec_res = morty_lib.expandScript(SPECS[exp_num].encode('utf-8'), specification, sizeof(specification)).decode()

for ucd_config_str in ucd_config_prios_str:
    if not args.live:
        ensure_empty_file(f'{generated_path_prefix + ucd_config_str}/morty_mc_results.txt')
    write_addons_to_main_smv(ucd_config_str, addons[exp_num])

def clean_and_convert_to_float(data):
    """
    Recursively cleans nested lists and converts deepest string values to integers.
    """
    if not isinstance(data, list): # If the item is not a list, it's at the deepest level.
        try:
            return float(data)
        except (ValueError, TypeError):
            return None # Empty string treatment

    cleaned_list = [clean_and_convert_to_float(item) for item in data]
    return [item for item in cleaned_list if item is not None and item != []]

def reconstruct_future_point_coords(future_point_str, nonegos, dist_scale, num_actual_lanes, num_technical_lanes, lane_width_he):
    """
    Reconstruct per-car global (x, y) for one stored future point (a `future_point_*.txt`
    body) so it matches the coordinates that `extractVehPosFromNusmvFile` produces.

    This mirrors the straight-section branch of that C++ extractor (`on_straight_section >= 0`
    with the default 0/0/0 section geometry), where `to_global` reduces to the identity, i.e.
    `point = (long_pos, lat_pos)`. Shortcuts are only ever taken on straight roads, so this
    reproduces the extractor exactly for every case in which it is used. Returns a list of
    `[x, y]` per non-ego car, or None if the point could not be parsed.
    """
    y_max_tech = lane_width_he * (num_actual_lanes * (1.0 - 1.0 / (2.0 * num_technical_lanes)) - 0.5)
    coords = []
    for i in range(nonegos):
        prefix = re.escape(f"env.veh___6{i}9___.")
        m_pos = re.search(prefix + r"abs_pos\s*=\s*(-?\d+)", future_point_str)
        m_lane = re.search(prefix + r"on_normalized_lane\s*=\s*(-?\d+)", future_point_str)
        if m_pos is None or m_lane is None:
            return None
        abs_pos = float(m_pos.group(1))
        lane = float(m_lane.group(1))
        long_pos = abs_pos / dist_scale
        lat_pos = y_max_tech - lane * 2.0 * num_actual_lanes / num_technical_lanes
        coords.append([long_pos, lat_pos])
    return coords

def postprocess_selected_config(res_str, ucd_config_prios_str, empty_cex, verbose=True):
    all_results_dict = {}
    for single_res in res_str.split('\n'):
        if single_res:
            if verbose:
                print("\n'" + single_res + "'\n")
            config_name, res_str_new = single_res.split(':') # initiate res_str with ANY of the results, will get updated later if none-blind exists.
            all_results_dict[config_name] = res_str_new
    
    blind = "|X"
    selected_cnt = None
    for cnt, config_name in enumerate(ucd_config_prios_str):
        if (all_results_dict[config_name] == empty_cex):
            if verbose:
                print(f"CEX #{cnt} is EMPTY.")
        else:
            res_str_new = all_results_dict[config_name]
            if verbose:
                print(f"Picked CEX #{cnt} [{config_name}] which is the first non-empty one.")
            blind = "|" + str(cnt)
            selected_cnt = cnt
            break;

    return blind, selected_cnt, res_str_new


baseline_hashes = {}  # Pre-loop file set (before any MC call).
snapshot_hashes = {}  # Post-first-MC-call hashes (only baseline files).

# Take pre-loop baseline: record which files exist before any MC call.
if args.detailed_archive:
    baseline_hashes = _snapshot_configs(ucd_config_prios_str, generated_path_prefix)

# Seeds (which determine car initialization) are decoupled from run IDs (which identify the
# stored data/statistics/archives): RunScheduler keeps drawing fresh seeds and only advances the
# run ID for runs that reach the UCD_MIN_ITERATIONS threshold (see commit()/discard_run below), so
# early, unsolvable failures neither consume a run ID nor leave any artifacts behind.
scheduler = RunScheduler(generated_path_prefix, MAX_EXPs, args.dryrun, persist=not args.live,
                         start_seed=args.start_seed)

for run_id, seedo in scheduler:
    viz_state.run_id = run_id
    viz_state.seed = seedo
    viz_state.status = ""
    viz_state.mc_running = False
    if persistent_pool is not None:
        persistent_pool.close()
    clear_previous_plans(generated_path_prefix, ucd_config_prios_str)
    # Snapshot the per-config MC results log lengths so an excluded run can be truncated away again.
    mc_results_offsets = {} if args.live else snapshot_mc_results_offsets(ucd_config_prios_str, generated_path_prefix)

    env = gymnasium.make('highway-v0', render_mode='human' if args.force_head else (None if args.live and not args.force_snapshots else 'rgb_array'), config={
        "action": {
            "type": "MultiAgentAction",
            "action_config": {
                "type": "ContinuousAction",
                "acceleration_range": [-ACCEL_RANGE, ACCEL_RANGE],
                "steering_range": [-1, 1],
                "speed_range": [0, maxspeed], # Best so far: [0, 70]. Don't forget to adjust MAXSPEEDNONEGO in the json.
                "longitudinal": True,
                "lateral": True,
            },
        },
        "observation": {
        "type": "MultiAgentObservation",
        "observation_config": {
            "features": ["presence", "x", "y", "vx", "vy", "heading"],
            "type": "Kinematics",
            #        "absolute": True,
            "normalize": False,
        }
        },
        "simulation_frequency": 60,  # [Hz]
        "policy_frequency": POLICY_FREQUENCY,  # [Hz]
        "controlled_vehicles": nonegos,
        "lanes_count": num_actual_lanes,
        "vehicles_count": 0,
        "screen_width": args.screen_width,
        "screen_height": args.screen_height,
        "scaling": 3,
        "real_time_rendering": False,
        "offscreen_rendering": args.headless,
        "show_trajectories": False,
        "duration": (args.steps_per_run + 1) / POLICY_FREQUENCY
    })

    # Monkey-patch WorldSurface/RoadGraphics for morty's multi-car camera and the
    # generated "background" road (drawn under the vehicles). See morty_helper.py.
    # Lazy-load image in the simulation loop; no need before first iteration.
    bg_image_state = None if args.live and not (args.force_head or args.force_snapshots) else {
        "image": None,
        "converted": False,
    }
    if not args.live or args.force_head or args.force_snapshots:
        install_world_surface_patches(bg_image_state, num_actual_lanes, road_zoom=args.zoom_to_roads,
                                      camera_settings={
                                          'padding': args.camera_padding,
                                          'transition_hold_frames': args.camera_hold_frames,
                                          'transition_alpha': args.camera_alpha,
                                      })

    # Expose the env reference so the patched WorldSurface can access vehicle positions.
    try:
        import highway_env as _he
        _he._display_env = env
    except Exception as e:
        raise e

    action = ([0, 0],) * nonegos
    egos_x =        [0] * (nonegos + 1) # Long pos of cars in m.
    egos_y =        [0] * (nonegos + 1) # Lat pos of cars in m.
    egos_v =        [0] * (nonegos + 1) # Absuolute (!) long vel of cars in m/s. Multiply with egos_backward to get the signed velocity as seen by the MC.
    egos_headings = [0] * (nonegos + 1) # Angle rel. to long axis in rad.
    egos_backward = [1] * (nonegos + 1) # If the respective car is a forward (1) or backward (-1) driving car.
    egos_frames = [IDENTITY_FRAME] * nonegos # Per-car control frame (long/lat along the car's start section).
    nocex_count = 0
    crashed_count = 0
    cex_length_history = []
    cnt_history = []
    shortcut_history = []
    cex_point_colors = []
    mc_runtime_histories = {config_name: [] for config_name in ucd_config_prios_str}
    selected_cnt_history = []
    selected_runtime_history = []

    # Mark backward driving cars.
    for i in backward_driving_car_ids:
        egos_backward[i] = -1
        
    env.reset(seed=seedo)
    viz_state.car_colors = {id(vehicle): PLANNED_POSITION_COLORS[index % len(PLANNED_POSITION_COLORS)]
                            for index, vehicle in enumerate(env.unwrapped.controlled_vehicles)}

    # Calculate valid y range for initialization (same as used in pure pursuit later)
    LANE_WIDTH_HE = 4.0  # highway-env lane width in meters
    # Compute valid y range based on technical lane positions.
    y_min_tech = -LANE_WIDTH_HE / 2.0 + LANE_WIDTH_HE * num_actual_lanes / (2.0 * num_technical_lanes)
    y_max_tech = -LANE_WIDTH_HE / 2.0 + (2 * num_technical_lanes - 1) * LANE_WIDTH_HE * num_actual_lanes / (2.0 * num_technical_lanes)
    lat_center = LANE_WIDTH_HE * (num_actual_lanes - 1) / 2.0  # Rotation center of section frames (as in the C++ mapping).

    np.random.seed(seedo)
    rng = np.random.default_rng(seedo)
    cnt = 0
    pos_x_anchor = 0
    base_positions = []  # Deterministic per-car base positions the gaussian jitter is added to.

    for i, vehicle in enumerate(env.unwrapped.controlled_vehicles):
        if i == 0:
            pos_x_anchor = vehicle.position[0]
        
        vehicle.position[0] = vehicle.position[0] - pos_x_anchor
        vehicle.color = (255, 255, 255)
        vehicle.heading = np.pi * (1 - egos_backward[cnt]) / 2 # 0 for forward, pi for backward.
        vehicle.speed = np.random.uniform(min_start_speed, max_start_speed)
        if exp_num == 7: # nudging
            if cnt == 0:
                vehicle.position[0] = 0
            if cnt == 1:
                vehicle.position[0] = 320 * (nonegos - 1) / nonegos
            if cnt > 1:
                vehicle.position[0] = (cnt - 1) * 320 / nonegos
                vehicle.speed = 0
        if exp_num == 8:
            if cnt == 0:
                vehicle.position[0] = 0
                vehicle.position[1] = 0 # start at rightmost lane center (y=4m)
        if exp_num == 11: # junction: even IDs start on section 0 (west), odd ones on section 2 (north)
            egos_frames[cnt] = section_frames[0 if cnt % 2 == 0 else 2]
            vehicle.position[0] = 15 + 35 * (cnt // 2)

        vehicle.heading += egos_frames[cnt][0]

        # Remember the deterministic base position (in the car's frame); the gaussian jitter and collision retries
        # below are applied relative to it so each redraw is independent of a rejected one.
        base_positions.append([float(vehicle.position[0]), float(vehicle.position[1])])

        cnt = cnt + 1

    # Jitter the cars around their deterministic base positions until they no longer collide
    # (see randomize_until_collision_free for details); positions are mutated in place.
    randomize_until_collision_free(env, base_positions, rng, y_min_tech, y_max_tech,
                                   frames=egos_frames, lat_center=lat_center)
    reset_world_surface_camera(env)

    viz_state.last_mc_ms = None
    viz_state.begin_mc_cycle()
    if not args.headless:
        env.render()
        viz_state.attach_status(env)
        show_sim_status("Initializing simulation")

    # COP: Reset and seed trajectories after all manual vehicle repositioning.
    viz_state.trajectories.clear()
    viz_state.pp_targets.clear()
    if not args.live:
        for vehicle in env.unwrapped.controlled_vehicles:
            viz_state.trajectories[id(vehicle)] = [[float(vehicle.position[0]), float(vehicle.position[1]), None]]
            viz_state.pp_targets[id(vehicle)] = [float(vehicle.position[0]), float(vehicle.position[1])]

    if args.record_video:
        env = RecordVideo(env, video_folder=f"{generated_path_prefix}/videos", name_prefix=f"vid_{run_id}",
                    episode_trigger=lambda e: True)  # record all episodes
        env.unwrapped.set_record_video_wrapper(env)
        # env.unwrapped.update_metadata(video_real_time_ratio=1)
        _start_recording(env, f"vid_{run_id}")
        _active_recording = (env, f"{generated_path_prefix}/videos", f"vid_{run_id}")
        try:
            import highway_env as _he
            _he._display_env = env
        except Exception:
            pass

    obs = env.unwrapped.observation_type.observe()
    blind_stats = ""
    crashed = False

    if args.detailed_archive:
        _save_source_configs_to_archive(run_id, generated_path_prefix, config_sources)
        _save_merged_config_to_archive(run_id, generated_path_prefix, archive_config)
        _save_configs_to_archive(run_id, '0_pristine', generated_path_prefix, ucd_config_prios_str)

    # Prepare dry run
    if args.dryrun:
        target_dir = f"{generated_path_prefix}/detailed_archive/run_{run_id}"
        zip_file = f"{generated_path_prefix}/detailed_archive/run_{run_id}.zip.zip"
        
        if Path(zip_file).is_file():
            print(f"Extracting data from {zip_file} into {target_dir}")
            if Path(target_dir).is_dir():
                print(f"\---> Removing existing directory {target_dir}.")
                shutil.rmtree(target_dir)
            shutil.unpack_archive(zip_file, target_dir)
        else:
            print(f"Warning: Zip file {zip_file} not found for dry run, assuming folder is already extracted.")
            if not Path(target_dir).is_dir():
                print(f"\---> Warning: Target directory {target_dir} not found for dry run. Skipping dry run for run {run_id} (seed {seedo}).")
                continue
        
        for config_name in ucd_config_prios_str:
            config_path = f"{target_dir}/0_pristine/{config_name}/"
            scalefile = f"{config_path}/scaling_info.txt"
    # EO Prepare dry run

    selected_config = None
    last_full_solution_prio = None
    recycled_last_step = False
    config_selector = (MCConfigSelector(len(ucd_config_prios_str), policy=args.mc_selection,
                                        shortcut_probe_points=args.shortcut_probe_points)
                       if args.mc_selection != 'all' and not args.dryrun else None)
    # Live mode skips the Windows watchdog: its WMI process scan and 3 s sleep add ~4 s to every query.
    watchdog_start = '' if args.live or config_selector is not None else '@{nuXmv}@.killAfter[300].Detach.setScriptVar[scriptID, force]'
    watchdog_stop = '' if not watchdog_start else '@{scriptID}@.scriptVar.StopScript'
    
    global_counter = -1  # Guards the validity check below if the inner loop never runs (e.g. steps_per_run == 0).
    for global_counter in range(args.steps_per_run):
        viz_state.begin_mc_cycle()
        if args.force_snapshots:
            snapshot_path = Path(generated_path_prefix) / 'snapshots' / f'run_{run_id}_seed_{seedo}' / f'cycle_{global_counter + 1:06d}.pdf'
        show_sim_status(f"Cycle {global_counter + 1} | Preparing inputs")
        mcinput = ""
        i = 0
        for el in obs: # Use only el[0] because it contains the abs values from the resp. car's perspective.
            frame_angle = egos_frames[i][0]
            egos_x[i], egos_y[i] = world_to_frame(egos_frames[i], el[0][1], el[0][2], lat_center)
            egos_v[i] = (el[0][3] * np.cos(frame_angle) + el[0][4] * np.sin(frame_angle)) * egos_backward[i]
            egos_headings[i] = el[0][5] - frame_angle - np.pi * (1 - egos_backward[i]) / 2
            for num, val in enumerate(el[0]): # Generate input for model checker.
                if egos_backward[i] == -1 and num == 5:
                    mcinput += str(-val) + ","
                else:
                    mcinput += str(val) + ","
            mcinput += ";"
            i = i + 1

        input_trace = generated_path_prefix + selected_config + '/debug_trace_array.txt' if config_selector is not None and selected_config is not None else 'AUTO'
        if recycled_last_step:
            input_trace = generated_path_prefix + '/.no-trace-after-recycling'
        MC_INPUT_SCRIPT = f"""@{{
            @{{./src/templates/}}@.stringToHeap[MY_PATH]

            @{{{mcinput}}}@.prepareInputForMortyUCD[{args.heading_adaptation}, {num_actual_lanes}, {num_technical_lanes}, {input_trace}]
            }}@.nil
        """
        MC_SOLVER_SCRIPT = f"""@{{
            @{{./src/templates/}}@.stringToHeap[MY_PATH]

            {watchdog_start}
            @{{../../morty/envmodel_config.tpl.json}}@.runMCJobs[16]
            {watchdog_stop}
            
            }}@.nil
            @{{}}@.prepareOutputForMortyUCD[{str(run_id)}, {str(global_counter)}, {0}, {str(crashed)}]
        """
        MC_SCRIPT = MC_INPUT_SCRIPT + MC_SOLVER_SCRIPT
        MC_OUTPUT_SCRIPT = f"@{{}}@.prepareOutputForMortyUCD[{str(run_id)}, {str(global_counter)}, {0}, {str(crashed)}]"
        # EO The script to run the MC on C++ side.

        # Prepare dry run        
        if args.dryrun:
            if not Path(target_dir + f'/iteration_{global_counter}').is_dir():
                print(f"\---> Iteration {target_dir + f'/iteration_{global_counter}'} not found.")
            else:                
                for res_path in glob.glob(generated_path_prefix + "_config*"):
                    if Path(res_path).is_dir():
                        print(f"\---> Removing {res_path} from previous iteration.")
                        shutil.rmtree(res_path)

                if Path(scalefile).is_file():
                    for config_prio in ucd_config_prios_str:
                        scalefile_target = target_dir + f'/iteration_{global_counter}/{config_prio}/scaling_info.txt'
                        print(f"\---> Copying scaling info into {scalefile_target}.")
                        shutil.copyfile(scalefile, scalefile_target)
                else:
                    print(f"\---> Error: Scaling info file {scalefile} not found for dry run. Going on with 1/1.")
                    input("Press Enter to continue...")
            
                for config_prio in ucd_config_prios_str:
                    dest_path = f"{generated_path_prefix}{config_prio}"
                    print(f"\---> Copying archived iteration into {dest_path}.")
                    shutil.copytree(f"{target_dir}/iteration_{global_counter}/{config_prio}", dest_path)

            MC_SCRIPT = f"@{{}}@.prepareOutputForMortyUCD[{str(run_id)}, {str(global_counter)}, {0}, {str(crashed)}]"
        # EO Prepare dry run

        empty_cex = ""
        
        for _i in range(nonegos):
            empty_cex += "|;"
        
        #### MODEL CHECKER CALL ####
        ## FOLLOW EXISTING PATH (shortcut) ##
        future_points_str = []
        cnt = 2 # The array starts at 0 with the first actual future point.
        
        if use_shortcut: # Should this be skipped, future_points_str remains empty...
            while selected_config is not None and os.path.isfile(generated_path_prefix + selected_config + f"/future_point_{cnt}.txt"):
                with open(generated_path_prefix + selected_config + f"/future_point_{cnt}.txt", "r") as f:
                    future_points_str.append(f.read())
                cnt += 1
 
        shortcut_index = -1
        found_shortcut = False
        if config_selector is not None:
            blind, selected_cnt, res_str, point_index = run_adaptive_planning(
                MC_INPUT_SCRIPT, MC_SOLVER_SCRIPT, future_points_str, empty_cex, last_full_solution_prio,
                selected_cnt if selected_config is not None else None, MC_OUTPUT_SCRIPT)
            found_shortcut = point_index is not None
            if found_shortcut:
                shortcut_index = point_index
            else:
                last_full_solution_prio = selected_cnt
        elif not future_points_str: # ...and whole shortcut search is skipped.
            if not args.live:
                print(f"No future points found for {selected_config}.")
        else:
            if not args.live:
                print(f"Found {len(future_points_str)} future points for {selected_config}.")
            
            for shortcut_index, future_point in enumerate(future_points_str): # Try to dive into closest, then next, etc. future point.
                show_sim_status(f"Cycle {global_counter + 1} | Preparing shortcut {shortcut_index + 1}")
                for ucd_config_str in ucd_config_prios_str:
                    write_spec_to_main_smv(ucd_config_str, "INVARSPEC !(TRUE " + future_point + ");")
                    # write_addons_to_main_smv(ucd_config_str, "")
                
                res = run_planning_script(MC_SCRIPT, result, f"shortcut {shortcut_index + 1}")
                res_str = res.decode().strip()

                old_selected_cnt = selected_cnt
                blind, selected_cnt, res_str = postprocess_selected_config(res_str, ucd_config_prios_str, empty_cex, verbose=not args.live)

                if res_str != empty_cex and selected_cnt <= last_full_solution_prio: # Found a better or equal shortcut to a future point.
                    found_shortcut = True
                    # print(f"Newly selected config is: {selected_cnt} (old was {last_full_solution_prio}).")
                    # input(f"We did it (idx {shortcut_index})...")
                    break
                
                selected_cnt = old_selected_cnt
                
        # input("Press Enter to continue...")
        ## EO FOLLOW EXISTING PATH (shortcut) ##
        
        if config_selector is None and not found_shortcut:
            show_sim_status(f"Cycle {global_counter + 1} | Preparing full plan")
            for ucd_config_str in ucd_config_prios_str: # Back to actual SPEC
                write_spec_to_main_smv(ucd_config_str, spec_res)

            result = create_string_buffer(100000)
            res = run_planning_script(MC_SCRIPT, result, "full plan")
            res_str = res.decode().strip()
        
            blind, selected_cnt, res_str = postprocess_selected_config(res_str, ucd_config_prios_str, empty_cex, verbose=not args.live)
            last_full_solution_prio = selected_cnt # This line should always turn up BEFORE the variable is used above.

        if not args.dryrun:
            viz_state.finish_mc_cycle()
        show_sim_status(f"Cycle {global_counter + 1} | Processing results")

        if args.detailed_archive and global_counter == 0:
            # Processed snapshot: only re-hash files that existed in the baseline
            # (excludes iteration-specific artifacts like debug folders).
            snapshot_hashes = _snapshot_configs(ucd_config_prios_str, generated_path_prefix, restrict_to=baseline_hashes)
            _save_configs_to_archive(run_id, '1_initialized', generated_path_prefix, ucd_config_prios_str, restrict_to={cn: set(baseline_hashes[cn]) for cn in baseline_hashes})
                
        # Update global priority for trajectory coloring
        viz_state.selected_cnt = selected_cnt
        
        if not args.live:
            blind_stats += blind

        # Track latest nuXmv runtime per configured priority and update PDF each iteration.
        if selected_cnt is not None and 0 <= selected_cnt < len(ucd_config_prios_str):
            selected_config = ucd_config_prios_str[selected_cnt]
        else:
            selected_config = ucd_config_prios_str[0] # Use any because all are empty.
        if not args.live:
            selected_cnt_history.append(selected_cnt)
            for config_name in ucd_config_prios_str:
                runtime = (np.nan if config_selector is not None else
                           _latest_nuxmv_runtime_seconds(config_name, generated_path_prefix))
                mc_runtime_histories[config_name].append(runtime)
            selected_runtime_history.append(mc_runtime_histories[selected_config][-1] if selected_cnt is not None else np.nan)

        # Distribute the selected future points to all other configs.
        for config_name in (ucd_config_prios_str if use_shortcut or not args.live else []):
            if config_name == selected_config:
                continue
            else: # Remove "future" files from non-selected configs and copy the selected ones over.
                # NOTE: config folders are addressed by STRING CONCATENATION everywhere in this
                # codebase (generated_path_prefix has no trailing slash, e.g. "./examples/exp",
                # and config_name starts with "_config...", yielding "./examples/exp_config...").
                # Do NOT use os.path.join here: it would insert a separator and point at the
                # non-existent "./examples/exp/_config..." making this loop a silent no-op.
                dest_folder = generated_path_prefix + config_name
                src_folder = generated_path_prefix + selected_config

                files_to_remove = glob.glob(os.path.join(dest_folder, "future_point_*.txt"))
                for f in files_to_remove:
                    os.remove(f)

                files_to_copy = glob.glob(os.path.join(src_folder, "future_point_*.txt"))
                for f in files_to_copy:
                    shutil.copy(f, dest_folder)                
        # EO Distribute the selected future points to all other configs.

        # Do Background Image
        DEBUG = False # Refreshes road in every cycle and paints MC cars.
        if bg_image_state is not None and (DEBUG or bg_image_state["image"] is None):
            show_sim_status(f"Cycle {global_counter + 1} | Rendering road background")
            for config_name in ucd_config_prios_str: # Remove old background images if any.
                visu_base_path = generated_path_prefix + config_name + "/0/"
                shutil.rmtree(visu_base_path, ignore_errors=True)
            
            visu_mode = "plain_road_with_cars" if DEBUG else "plain_road"
            visu_base_path = generated_path_prefix + selected_config + "/0/"
            image_path = visu_base_path + f"{visu_mode}/{visu_mode}_0.png"

            script_bgd_image = f"""
            @{{{generated_path_prefix + selected_config}}}@.generateTestCasesPlain[{visu_mode}, debug_trace_array, ]
            """
            result_bg = create_string_buffer(100000)
            with morty_script_context(live=args.live) as morty_lib:
                res_bg = morty_lib.expandScript(script_bgd_image.encode('utf-8'), result_bg, sizeof(result_bg  ))
            res_bg_str = res_bg.decode().strip() # Unused
            if not args.live:
                print(res_bg_str)
                
            try:
                import pygame
                BACKGROUND_IMAGE_PATH = generated_path_prefix + "/background.png"
                Path(BACKGROUND_IMAGE_PATH).parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(image_path, BACKGROUND_IMAGE_PATH)

                bg_image_state["image"] = pygame.image.load(BACKGROUND_IMAGE_PATH)
                bg_image_state["converted"] = False
            except Exception:
                bg_image_state["image"] = None
                bg_image_state["converted"] = False
                print("ERROR: Failed to load background road for rendering. Continuing without background.")

        # EO Do Background Image

        if not args.live:
            show_sim_status(f"Cycle {global_counter + 1} | Updating runtime plots")
            plot_mc_runtimes(
                mc_runtime_histories,
                f"{generated_path_prefix}/mc_runtime_debug_{run_id}.pdf",
                selected_cnt_history=selected_cnt_history,
            )
            all_selected_runtime_histories[run_id] = selected_runtime_history[:]
            plot_mc_runtimes_cumulative(all_selected_runtime_histories, f"{generated_path_prefix}/mc_runtime_debug_all.pdf")
            plot_mc_runtimes_cumulative(all_selected_runtime_histories, f"{generated_path_prefix}/mc_runtime_debug_all_log.pdf", log_scale=True)
        # EO Track latest nuXmv runtime per configured priority and update PDF each iteration.
        
        # Find future positions.
        show_sim_status(f"Cycle {global_counter + 1} | Extracting trajectory")
        MC_SCRIPT = f"""@{{
            @{{./src/templates/}}@.stringToHeap[MY_PATH]
            }}@.nil

            @{{../../morty/envmodel_config.tpl.json}}@.extractVehPosFromNusmvFile[{selected_config}]
        """
        result_pos = create_string_buffer(100000)
        with morty_script_context(live=args.live) as morty_lib:
            res_pos = morty_lib.expandScript(MC_SCRIPT.encode('utf-8'), result_pos, sizeof(result_pos))
        
        res_pos_str = res_pos.decode().strip()
        positions = [[els.split(',') for els in line.split(';')] for line in res_pos_str.split('\n')]
        positions = clean_and_convert_to_float(positions)
        

        viz_state.pos_to_draw.clear()
        coords_for_pp = [(0, 0)] * nonegos
        # Signed longitudinal distance [m] (along the heading) to the immediate next MC
        # trajectory point; used in MCIMMEDIATE mode to compute the exact acceleration.
        accel_target_dist = [None] * nonegos
        # Each MC point occurs twice in the trace: indices 0/1 are the point the car is
        # already on, 2/3 are the immediate next point (one MC step ahead), 4/5 the one
        # after that.
        
        if found_shortcut:
            # COP
            #
            # The `future_point_*.txt` files are the single source of truth for the remaining plan.
            # `future_points_str` holds that plan as read at the top of this iteration (before the
            # shortcut probes overwrite the files). The shortcut reached `future_points_str[shortcut_index]`
            # (== the last point of the freshly extracted `positions`), so append the plan tail, i.e. the
            # points strictly after it, letting the car keep following the originally computed solution.
            # Reconstructing the tail directly from the files (instead of searching a separately maintained
            # `all_coords_for_pp`, which could drift from the files) guarantees the reached point is always
            # accounted for. The `future_point_*.txt` files store each MC point once, but the extractor
            # (extractVehPosFromNusmvFile) doubles every point when reading the trace, so `positions` is
            # doubled. To match that density we emit each reconstructed tail point twice.
            #
            # The reached point (positions[-1]) equals the reconstruction of some future point,
            # nominally future_points_str[shortcut_index]. However, the plan stored in the
            # `future_point_*.txt` files can REPLAY ITS PREFIX after a connector stitch
            # (prepareOutputForMortyUCD writes the fresh trace over the low indices and shifts the
            # old plan up): past the connector the numbering effectively restarts at the plan's
            # beginning, so the same reached point appears a SECOND time further along. Blindly
            # appending everything after `shortcut_index` would splice that replayed prefix (a
            # backward-jumping segment) onto the trajectory, sending the pure-pursuit lookahead
            # behind the car and producing a bogus path once the fresh segment gets short. Anchor
            # instead to the LAST future point matching the reached point and append only what
            # follows it, discarding any replayed prefix and keeping the genuine forward
            # continuation (the file-based equivalent of the former in-memory overlap search).
            reached = positions[-1] if positions else None
            anchor = shortcut_index
            if reached is not None:
                for idx in range(len(future_points_str)):
                    cand = reconstruct_future_point_coords(
                        future_points_str[idx], nonegos, dist_scale, num_actual_lanes, num_technical_lanes, LANE_WIDTH_HE
                    )
                    if cand is None:
                        continue
                    worst = max(
                        (abs(a - b) for car_r, car_c in zip(reached, cand) for a, b in zip(car_r, car_c)),
                        default=float("inf"),
                    )
                    if worst <= 1e-3:
                        anchor = idx  # keep the last match -> skips any replayed prefix.

            for future_point in future_points_str[anchor + 1:]:
                tail_coords = reconstruct_future_point_coords(
                    future_point, nonegos, dist_scale, num_actual_lanes, num_technical_lanes, LANE_WIDTH_HE
                )
                if tail_coords is None:
                    print("Warning: could not reconstruct a future-point tail coordinate; stopping tail extension early.")
                    break
                positions.append(tail_coords)
                positions.append(tail_coords)
            # EO COP
            
        for i, step in enumerate(positions[:6] if args.live else positions):
            for j, car_step in enumerate(step):
                abspos = car_step[0]
                latpos = car_step[1]
                    
                coord = (abspos, latpos)
                if not args.hide_planned_positions:
                    viz_state.pos_to_draw.append([coord, PLANNED_POSITION_COLORS[j % len(PLANNED_POSITION_COLORS)]])
                
                if i <= 5: # second-next point (index 5) used as the pure-pursuit lookahead target for steering.
                    frame_x, frame_y = world_to_frame(egos_frames[j], coord[0], coord[1], lat_center)
                    coords_for_pp[j] = ((frame_x - egos_x[j]) * egos_backward[j], frame_y)
                    if not args.live:
                        print(f"Step {i}, Car {j}: abspos={abspos}, latpos={latpos}, coord={coord}")
                if i == 2: # Immediate next distinct point (one MC step ahead).
                    accel_target_dist[j] = (frame_x - egos_x[j]) * egos_backward[j]

        # EO Find future positions.

        
        ### EO POSTPROCESS RESULT ###
        #### EO MODEL CHECKER CALL ####

        successed = SUCC_CONDS[exp_num]()
        
        # We check both (1) the MC result and (2) the success condition to determine if we are done. Reason:
        # (1) alone is not sufficient because the MC cares only about the SPEC being satisfied in the last step.
        # Here we check AFTER the last step, a situation which is not guaranteed to have a solution, as well, so we might
        # get a false negative. Checking only (2) would be possible; we add the additional
        # MC check to make it easier to implement new SPECs. Then, a first impression is possible even
        # if no success condition is given or if it is not implemented in a precise way.
        # Note: success is checked before blindness, so a step can be blind (no CEX) and still count as
        # success if the success condition is met.
        if (res_str == "FINISHED" and not found_shortcut) or successed:
            show_sim_status(f"Cycle {global_counter + 1} | Goal reached")
            if args.force_snapshots:
                save_simulation_snapshot(env, snapshot_path, viz_state=viz_state)
            print("DONE")
            good_ones.append(run_id)
            archive(run_id, global_counter, args.detailed_archive, generated_path_prefix, ucd_config_prios_str, snapshot_hashes, selected_config)
            break

        if res_str == empty_cex:
            print("No CEX found")
            if not args.live:
                for i in range(nonegos):
                    if not env.unwrapped.controlled_vehicles[i].crashed:
                        env.unwrapped.controlled_vehicles[i].color = (100, 100, 255)
            nocex_count += 1
            if nocex_count > args.allow_blind_steps: # Abort (as failure) once this many blind steps occurred.
                if args.force_snapshots:
                    save_simulation_snapshot(env, snapshot_path, viz_state=viz_state)
                archive(run_id, global_counter, args.detailed_archive, generated_path_prefix, ucd_config_prios_str, snapshot_hashes, selected_config)
                break
            
            # Note: final blind step of a run is not reflected in the cex-length plots.
            if not args.live:
                cex_length_history.append(np.nan)
                cnt_history.append(-1)
                shortcut_history.append("")
                cex_point_colors.append('tab:red')
        elif not args.live:
            cex_length = len(positions) / time_scale
            cex_length_history.append(cex_length)
            cnt_history.append(selected_cnt)
            shortcut_history.append(f" <{shortcut_index}>" if found_shortcut else "")
            cex_point_colors.append('tab:blue')
            
            for i in range(nonegos):
                if not env.unwrapped.controlled_vehicles[i].crashed:
                    env.unwrapped.controlled_vehicles[i].color = (min(cex_length * 15, 255), 200, min(cex_length * 15, 255))

        # Plotting (TODO: refactor to a function to avoid code duplication with the MC runtime plotting above):
        if not args.live:
            show_sim_status(f"Cycle {global_counter + 1} | Updating trajectory plots")
            plot_cex_lengths(
                cex_length_history,
                f"{generated_path_prefix}/cex_length_debug_{run_id}.pdf",
                cnt_history=cnt_history,
                shortcut_history=shortcut_history,
                point_colors=cex_point_colors,
            )
            all_cex_length_histories[run_id] = cex_length_history[:]
            plot_cex_lengths_cumulative(all_cex_length_histories, f"{generated_path_prefix}/cex_length_debug_all.pdf")
        # EO Plotting

        # Best so far:
        # LANE_CHANGE_DURATION = 3
        min_time_between_lcs = d[selected_config]["MIN_TIME_BETWEEN_LANECHANGES"]
        LANE_CHANGE_DURATION = min_time_between_lcs * time_scale # Index in the MC delta trace where the lane change effect appears.

        show_sim_status(f"Cycle {global_counter + 1} | Computing controls")
        action_list = []
        
        # Real-world integration window [s] for one control step: highway-env applies the
        # chosen acceleration for exactly this long before morty re-plans, so it is the
        # horizon over which the MCIMMEDIATE acceleration must land the car on the next MC
        # point. Equals 1/time_scale (the MC's own step duration) under the invariant
        # enforced above, and is independent of dist_scale since positions/velocities are
        # already in real-world meters and m/s.
        mc_step_time = 1.0 / POLICY_FREQUENCY
        
        mc_car_results = [segment for segment in res_str.split(';') if segment]
        for i, _ in enumerate(mc_car_results):
            # MCIMMEDIATE: instead of replaying the MC's explicit acceleration, compute the
            # exact longitudinal acceleration that lands the car on the immediate next MC
            # trajectory point after one step. From s = v0*t + 0.5*a*t^2 with s the distance
            # along the heading and v0 = egos_v[i] the current heading speed,
            # a = 2*(s - v0*t)/t^2. Normalized into the [-1, 1] action range.
            if accel_target_dist[i] is not None:
                s = accel_target_dist[i]
                v0 = egos_v[i]
                a_phys = 2.0 * (s - v0 * mc_step_time) / (mc_step_time ** 2)
                current_speed = max(0.0, float(env.unwrapped.controlled_vehicles[i].speed))
                a_phys = max(a_phys, -current_speed / mc_step_time)
                accel = float(np.clip(a_phys / ACCEL_RANGE, -1.0, 1.0))
            else:
                accel = 0.0  # No MC trajectory point available (degenerate trace): coast.

            # Formula for speed-dependent distance in pure-pursuit.
            formula_pp_strategies = d[selected_config]["UCD_PP_STRATEGIES"]
            formula_distance_pp = d[selected_config]["UCD_FORMULA_PP_DISTANCE"]
            formula_latshift_pp = d[selected_config]["UCD_FORMULA_PP_LATSHIFT"]

            dist_point_mc = coords_for_pp[i][0]
            latshift_point_mc = coords_for_pp[i][1]
            
            eps = 1e-4
            
            if abs(dist_point_mc) < eps: # TODO: vfm formula parser cannot parse "e" values.
                dist_point_mc = 0
            if abs(latshift_point_mc) < eps:
                latshift_point_mc = 0

            if not args.live:
                print(" formula_pp_strategies " + formula_pp_strategies)
                print(" formula_distance_pp " + formula_distance_pp)
                print(" formula_latshift_pp " + formula_latshift_pp)
                print(" dist_point_mc " + str(dist_point_mc))
                print(" latshift_point_mc " + str(latshift_point_mc))

            script_pp_distance = f"""@{{
            @{{{formula_pp_strategies}}}@.eval
            @{{@velocity = {egos_v[i]}}}@.eval
            @{{@min_time_between_lcs = {min_time_between_lcs}}}@.eval
            @{{@next_immediate_x = {dist_point_mc}}}@.eval
            }}@.nil
            @{{{formula_distance_pp}}}@.eval
            """

            script_pp_latshift = f"""@{{
            @{{{formula_pp_strategies}}}@.eval
            @{{@next_immediate_y = {latshift_point_mc}}}@.eval
            }}@.nil
            @{{{formula_latshift_pp}}}@.eval
            """
            
            if not args.live:
                print("script_pp_distance " + script_pp_distance)
                print("script_pp_latshift " + script_pp_latshift)
            
            result_pp_distance = create_string_buffer(100)
            result_pp_latshift = create_string_buffer(100)
            with morty_script_context(live=args.live) as morty_lib:
                result_pp_distance = morty_lib.expandScript(script_pp_distance.encode('utf-8'), result_pp_distance, sizeof(result_pp_distance)).decode().strip()
                result_pp_latshift = morty_lib.expandScript(script_pp_latshift.encode('utf-8'), result_pp_latshift, sizeof(result_pp_latshift)).decode().strip()
            # EO Formula for speed-dependent distance in pure-pursuit.

            pp_distance = float(result_pp_distance)
            pp_latshift = float(result_pp_latshift)
            
            if not args.live:
                print(f"Pure pursuit target for car {i}: distance = {pp_distance}, latshift = {pp_latshift}")
                                    
            if not args.live and i < len(env.unwrapped.controlled_vehicles):
                vehicle = env.unwrapped.controlled_vehicles[i]
                
                pp_target_x, pp_target_y = map(float, frame_to_world(
                    egos_frames[i], egos_x[i] + egos_backward[i] * pp_distance, pp_latshift, lat_center))
                viz_state.pp_targets[id(vehicle)] = [pp_target_x, pp_target_y]

            # Pure-pursuit curvature law: delta = atan(2 L sin(alpha) / L_d). A close target
            # (small L_d) drives the wheel angle toward full lock, so sharp turns are tracked
            # tightly instead of lagging like the old heading-proportional (/pi) law did.
            ddist = max(pp_distance, MIN_LOOKAHEAD)
            alpha = -dpoint_following_angle(pp_latshift, egos_y[i], egos_headings[i], ddist, egos_backward[i])
            lookahead_dist = max(float(np.hypot(ddist, pp_latshift - egos_y[i])), MIN_LOOKAHEAD)
            delta = np.arctan2(2.0 * PP_WHEELBASE * np.sin(alpha), lookahead_dist)
            angle = float(np.clip(delta, -1.0, 1.0))

            action_list.append([accel, angle])
        
        action = tuple(action_list)

        # === APPLY MC INSTRUCTIONS ===
        show_sim_status(f"Cycle {global_counter + 1} | Stepping simulation")
        # Intermediate frames are only shown by a regular window or recorded video.
        if args.live or (args.headless and not args.record_video):
            env.unwrapped.enable_auto_render = False
        obs, reward, done, truncated, info = env.step(action)
        recycled_last_step = False
        if exp_num == 11 and all(not vehicle.crashed for vehicle in env.unwrapped.road.vehicles):
            recycled = recycle_junction_vehicles(
                env.unwrapped.controlled_vehicles, section_frames, section_lengths, lat_center, dist_scale,
                collision_vehicles=env.unwrapped.road.vehicles, brake_decel=recycle_brake_decel,
                speed_range=(min_start_speed, max_speed), rng=np.random)
            if recycled:
                recycled_last_step = True
                selected_config = None
                last_full_solution_prio = None
                print(f"Recycled junction vehicles: {recycled}")
                obs = env.unwrapped.observation_type.observe()
                for index in recycled:
                    vehicle = env.unwrapped.controlled_vehicles[index]
                    viz_state.trajectories.pop(id(vehicle), None)
                if args.force_head:
                    env.render()
        if args.force_snapshots:
            save_simulation_snapshot(env, snapshot_path, render=not args.force_head, viz_state=viz_state)

        # === CHECK CRASHES (after applying MC instructions) ===
        crashed = False
        for vehicle in env.unwrapped.road.vehicles:
            crashed = crashed or vehicle.crashed
        if crashed:
            crashed_count += 1

        if not args.headless and not args.force_head:
            env.render()

        show_sim_status(f"Cycle {global_counter + 1} | MC idle - cycle complete")
        if args.record_video:
            _update_recorded_cycle_frame(env)

        # Flush partial video every iteration.
        # if args.record_video and not args.dryrun and hasattr(env, 'recorded_frames') and len(env.recorded_frames) > 0:
        #     from moviepy.video.io.ImageSequenceClip import ImageSequenceClip
        #     clip = ImageSequenceClip(env.recorded_frames, fps=env.frames_per_sec)
        #     clip.write_videofile(f"{generated_path_prefix}/videos/vid_{run_id}.mp4", logger=None)
        #     clip.close()
        #     print("Video written")

        #     from PIL import Image
        #     last_frame = env.recorded_frames[-1]
        #     img = Image.fromarray(last_frame)
        #     img.save(f"{generated_path_prefix}/current_state.png")

        archive(run_id, global_counter, args.detailed_archive, generated_path_prefix, ucd_config_prios_str, snapshot_hashes, selected_config)

        if crashed_count > args.allow_crashed_steps: # Allow these many crashes per run.
            break
        
    # Decide whether this run counts. A run is excluded (its data/statistics/archives are
    # discarded and it does NOT consume a run ID) only if it FAILED before completing
    # UCD_MIN_ITERATIONS planning iterations, i.e. it looks like an unsolvable seed. Dry runs
    # always replay archived runs verbatim, and a quick success always counts.
    success = run_id in good_ones
    if not run_reached_threshold(success, global_counter, args.min_iterations, args.dryrun):
        print(f"Run with seed {seedo} failed within the first {args.min_iterations} iteration(s) "
              f"(reached iteration {global_counter}); excluding it and keeping run ID {run_id}.")
        if not args.live:
            discard_run(run_id, generated_path_prefix, ucd_config_prios_str, mc_results_offsets,
                        all_cex_length_histories, all_selected_runtime_histories)
        if args.record_video:
            _stop_recording(env)
        env.close()
        continue  # seedo has already advanced; run_id stays so the next seed reuses it.

    if not args.live:
        with open(f"{generated_path_prefix}/results.txt", "a") as f:
            outcome = "succeeded" if success else "failed"
            f.write("{" + min_max_curr(len(good_ones), run_id + 1, MAX_EXPs) + "} " + f"{run_id} (seed {seedo})" + " " + outcome + " [" + str(nocex_count) + " blind; " + blind_stats + "|]\n")

    if args.record_video:
        _stop_recording(env)
        suffix = ""
        if crashed_count > 0:
            suffix += "_crashed"
        if nocex_count > 0:
            suffix += f"_blind{nocex_count}"
        if suffix:
            import glob
            for video_file in glob.glob(f"{generated_path_prefix}/videos/vid_{run_id}*"):
                new_name = video_file.replace(f"vid_{run_id}", f"vid_{run_id}{suffix}", 1)
                os.rename(video_file, new_name)

    if args.detailed_archive:
        folder_path = f'{generated_path_prefix}/detailed_archive/run_{run_id}'
        print(f"Zipping detailed archive folder {folder_path}.")
        shutil.make_archive(folder_path + ".zip", 'zip', folder_path)
        shutil.rmtree(folder_path)

    env.close()
    scheduler.commit()  # Valid run: persist its seed (for later --dryrun) and advance the run ID.

print(good_ones)
