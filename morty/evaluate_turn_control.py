"""Offline bench for the per-car controller of morty.py on task-11 plans (no simulation window; the solver is optional).

morty.py turns the first points of a model-checking plan into one action per car and policy step: the acceleration that
reaches the immediate next point (MCIMMEDIATE) and a pure-pursuit steering angle towards the second-next point. It used
to measure everything in the frame of the section the car started on (egos_frames: section 0 for even cars, section 2
for odd cars), which is exact only as long as the car stays on the axis of that section; a turn leaves that axis by 90
degrees. Task-11 cars now measure in their own frame (morty_helper.own_control_state). This tool runs both controllers
and highway-env's kinematic vehicle (the class the live loop uses) on plans and reports how far the car ends up from the
planned point.

Controllers (all through morty_helper.control_state, as morty.py computes them):
  section  measurements in the frame of the car's start section (constant per car): morty.py before the turn
           evaluation, kept for comparison; other tasks still use it (their cars do not turn).
  vehicle  the same formulas in the car's own frame (x ahead along its heading, y to its side): morty.py for task 11.
           The two frames coincide on a straight route, so straight steps give the same result; on a turn the frame
           follows the car.
  frame    vehicle, but the steering is recomputed at every simulation frame towards the next plan point
           (morty_helper.FrameSteering): morty.py with UCD_STEER_EVERY_FRAME, which task 11 enables.

Modes:
  step     reset the car exactly onto planned point k (planned heading and speed), compute one action from the plan,
           integrate one policy step (30 simulation steps of 1/60 s, the action held except for the steering of
           `frame`, as the live loop does) and compare with planned point k + 1. Optimistic: every step starts from a
           perfect observation.
  follow   start the car off the plan (--offset metres to the +y side of its frame, --heading-error degrees) and follow
           the whole plan without resetting; every step targets the plan points k + 1 and k + 2 from the car's actual
           state. Pessimistic: the live loop re-plans from the observed state every cycle, so it lies in between.

Plans come from recorded witnesses (the trace_<query>.txt files of evaluate_turn_encodings, or any nuXmv witness next
to its main smv) or, with --synthetic, from a constant-speed drive along a route on the real connector geometry, which
needs no solver and no native library.

A step belongs to the "turn" phase from the step that ends on a turn connector (c03, c21) to the end of the plan
(including the exit road after the turn, where the section frame is rotated by 90 degrees to the car's heading); every
other step, and every step of a car that does not turn, is a "straight" step. Position error is the distance between
the car and the planned point after the step, lateral error its component across the planned heading (the vehicle box
of the 9x9 model leaves 0.79 m beside a 2 m wide car, but 5.5 m before and behind a 5 m long one); speed error is the
difference to the planned speed. The model advances a car
by its next speed times the step, so landing on the next plan point takes twice the model's acceleration (6 m/s^2 at the
model's maximum of 3, the controller's limit): the controller saturates, and ends about 1.5 m/s too fast, on straight
steps too, which is why turn steps are to be compared with the straight steps of the same run.

The constants below mirror morty.py; a test compares them with its source. Results are in JUNCTION_TURNING_EVALUATION.md.

Examples (repository root):
  python -m morty.evaluate_turn_control --synthetic c03 c21 c01
  python -m morty.evaluate_turn_encodings --output tmp/turn_ctrl --queries morty/benchmarks/task_11_junction/queries/s111_c6.txt \
      --variant right=mode=static,turners=0,zones=1 --variant left=mode=static,turners=7,zones=1
  python -m morty.evaluate_turn_control tmp/turn_ctrl/right/trace_s111_c6.txt tmp/turn_ctrl/left/trace_s111_c6.txt
"""

import argparse
import math
import re
from pathlib import Path

import numpy as np
from highway_env.vehicle.kinematics import Vehicle

from .evaluate_location_state import read_trace
from .junction_conflict_geometry import (CONNECTORS, DEFAULT_CONFIG, DEFAULT_CONFIG_NAME, ROUTES, car_seclet, load_junction,
                                         trace_main)
from .morty_helper import FrameSteering, control_state, own_control_state, pure_pursuit_steering, world_to_frame

ACCEL_RANGE = 6.0  # morty.py: ACCEL_RANGE [m/s^2]
POLICY_FREQUENCY = 2.0  # morty.py: POLICY_FREQUENCY [Hz]; also the MC steps per second (TIMESCALING / 1000)
MIN_LOOKAHEAD = 1.0  # morty.py: MIN_LOOKAHEAD [m]
PP_WHEELBASE = 5.0  # morty.py: PP_WHEELBASE [m]
FRAME_STEERING_MIN_AHEAD = 0.25  # morty.py: FRAME_STEERING_MIN_AHEAD [m]
SIMULATION_FREQUENCY = 60  # morty.py: "simulation_frequency" of the highway-env configuration
SPEED_RANGE = (0.0, 20.0)  # morty.py: "speed_range" [0, MAXSPEEDNONEGO]; MAXSPEEDNONEGO of task 11
TURNS = ('c03', 'c21')
CONTROLLERS = ('section', 'vehicle', 'frame')
SOURCE_SECTION = {0: 0, 1: 2}  # parity of the car id -> section it starts on (morty.py: egos_frames)


def plan_of(junction, states, car):
    """[(centre xy, heading rad, speed m/s, seclet)] per model-checking step of one car.

    The pose is the vehicle box centre on the car's lane at its position, with the heading of the road there; the model
    speed is in units per step."""
    prefix = f'env.veh___6{car}9___.'
    plan = []
    for state in states:
        seclet = car_seclet(state, prefix)
        centres, headings = junction.pose_along(seclet, state[prefix + 'lane_coordinate'], [state[prefix + 'abs_pos']])
        speed = state[prefix + 'v'] * POLICY_FREQUENCY / junction.units
        plan.append((np.array(centres[0], dtype=float), math.atan2(headings[0][1], headings[0][0]), speed, seclet))
    return plan


def synthetic_plan(junction, connector, lane=2, speed=10.0, steps_before=5, steps_after=4):
    """Constant-speed plan along the route of `connector` on the real geometry, in the format of plan_of.

    The car starts steps_before steps before the junction on its approach section, drives the connector on technical
    lane `lane` // 2 (a normalized lane, 2 is the centre) and ends steps_after steps into the exit road. Positions are
    exact on the simulation's curve, so the plan is one the car could follow perfectly. Returns (plan, source section)."""
    source, _, exit_seclet = ROUTES[connector[1:]]
    per_step = speed / POLICY_FREQUENCY * junction.units
    approach_end = junction.section_lengths[int(source[1])] * junction.units
    length = junction.connector_units(connector, lane // 2)
    plan, station = [], approach_end - steps_before * per_step
    while True:
        if station < approach_end:
            seclet, position = source, station
        elif station <= approach_end + length:
            seclet, position = connector, station - approach_end
        else:
            seclet, position = exit_seclet, station - approach_end - length
        centres, headings = junction.pose_along(seclet, lane, [position])
        plan.append((np.array(centres[0], dtype=float), math.atan2(headings[0][1], headings[0][0]), speed, seclet))
        if seclet == exit_seclet and position > steps_after * per_step:
            return plan, int(source[1])
        station += per_step


def command(controller, vehicle, next_point, second_point, section_frame, lat_center, lookahead=2):
    """(acceleration in m/s^2, steering in rad) exactly as morty.py computes them for one car.

    next_point is the immediate next plan point (acceleration target), second_point the one after it (steering target).
    lookahead=1 steers towards next_point instead, for experiments."""
    step_time = 1.0 / POLICY_FREQUENCY
    observation = (1.0, *map(float, vehicle.position), *map(float, vehicle.velocity), float(vehicle.heading))
    if controller == 'section':
        state = control_state(section_frame, lat_center, observation)
    elif controller in ('vehicle', 'frame'):
        state = own_control_state(observation)
    else:
        raise ValueError(f'unknown controller {controller!r}')
    immediate_x = world_to_frame(state.frame, *next_point, state.lat_center)[0]
    target_x, target_y = world_to_frame(state.frame, *(next_point if lookahead == 1 else second_point), state.lat_center)
    accel_target = immediate_x - state.x
    distance, lateral = target_x - state.x, target_y
    if abs(distance) < 1e-4:
        distance = 0
    if abs(lateral) < 1e-4:
        lateral = 0
    acceleration = 2.0 * (accel_target - state.v * step_time) / step_time ** 2
    acceleration = max(acceleration, -max(0.0, float(vehicle.speed)) / step_time)
    acceleration = float(np.clip(acceleration / ACCEL_RANGE, -1.0, 1.0)) * ACCEL_RANGE
    steering = pure_pursuit_steering(lateral, state.y, state.heading, distance, PP_WHEELBASE, MIN_LOOKAHEAD)
    return acceleration, steering


def advance(vehicle, acceleration, steering):
    """One policy step of highway-env's kinematic vehicle (30 simulation steps of 1/60 s). As in highway-env, the action
    is given in the first frame and the vehicle's act() is called before every frame, which keeps the action unless
    a FrameSteering is installed."""
    vehicle.act({'acceleration': acceleration, 'steering': steering})
    for _ in range(int(SIMULATION_FREQUENCY // POLICY_FREQUENCY)):
        vehicle.act()
        vehicle.step(1.0 / SIMULATION_FREQUENCY)


def new_vehicle(position, heading, speed):
    vehicle = Vehicle(None, np.array(position, dtype=float), heading, speed)
    vehicle.MIN_SPEED, vehicle.MAX_SPEED = SPEED_RANGE
    return vehicle


def frame_steering(vehicle, controller):
    """The FrameSteering of morty.py (UCD_STEER_EVERY_FRAME) installed on the vehicle for the `frame` controller."""
    return (FrameSteering(vehicle, PP_WHEELBASE, MIN_LOOKAHEAD, FRAME_STEERING_MIN_AHEAD) if controller == 'frame'
            else None)


def drive_step(vehicle, controller, plan, k, steering_hook, section_frame, lat_center, lookahead):
    """Compute the action from plan points k + 1 and k + 2 and drive one policy step; a FrameSteering gets the plan
    points after point k first, as morty.py gives them before every policy step. Returns the acceleration."""
    acceleration, steering = command(controller, vehicle, plan[k + 1][0], plan[min(k + 2, len(plan) - 1)][0],
                                     section_frame, lat_center, lookahead)
    if steering_hook is not None:
        steering_hook.points = [point[0] for point in plan[k + 1:]]
    advance(vehicle, acceleration, steering)
    return acceleration


def phases(plan):
    """'turn' or 'straight' for every step k (from plan point k to k + 1) of a plan."""
    first = next((k for k, point in enumerate(plan) if point[3] in TURNS), None)
    start = len(plan) if first is None else max(first - 1, 0)
    return ['turn' if k >= start else 'straight' for k in range(len(plan) - 1)]


def step_rows(plan, controller, section_frame, lat_center, lookahead=2):
    """One row per step k: the error after a single step from the exact planned state k."""
    rows = []
    for k in range(len(plan) - 1):
        centre, heading, speed, _ = plan[k]
        vehicle = new_vehicle(centre, heading, speed)
        hook = frame_steering(vehicle, controller)
        acceleration = drive_step(vehicle, controller, plan, k, hook, section_frame, lat_center, lookahead)
        rows.append(row(vehicle, plan[k + 1], acceleration))
    return rows


def follow_rows(plan, controller, section_frame, lat_center, offset=1.0, heading_error=3.0, lookahead=2):
    """One row per step k: the error after step k when the car starts off the plan and is never reset."""
    centre, heading, speed, _ = plan[0]
    side = np.array([-math.sin(heading), math.cos(heading)])
    vehicle = new_vehicle(centre + offset * side, heading + math.radians(heading_error), speed)
    hook = frame_steering(vehicle, controller)
    rows = []
    for k in range(len(plan) - 1):
        acceleration = drive_step(vehicle, controller, plan, k, hook, section_frame, lat_center, lookahead)
        rows.append(row(vehicle, plan[k + 1], acceleration))
    return rows


def row(vehicle, target, acceleration):
    offset = vehicle.position - target[0]
    return {'error': float(np.hypot(*offset)),
            'lateral': abs(float(-offset[0] * math.sin(target[1]) + offset[1] * math.cos(target[1]))),
            'speed': float(vehicle.speed - target[2]), 'saturated': abs(acceleration) >= ACCEL_RANGE - 1e-9}


def car_ids(state):
    """Ids of the cars that a trace state has a position for."""
    names = (re.fullmatch(r'env\.veh___6(\d+)9___\.abs_pos', name) for name in state)
    return sorted(int(match.group(1)) for match in names if match)


def trace_plans(junction, traces, cars=None):
    """[(label, plan, source section)] of every car (or of `cars`) in the given witnesses."""
    plans = []
    for trace in traces:
        states = read_trace(trace.read_text(), trace_main(trace).read_text())
        for car in cars or car_ids(states[0]):
            plans.append((f'{trace.name} car {car}', plan_of(junction, states, car), SOURCE_SECTION[car % 2]))
    return plans


def evaluate(junction, plans, controllers=CONTROLLERS, modes=('step', 'follow'), lookahead=2, offset=1.0,
             heading_error=3.0):
    """{(mode, controller, phase): [rows]} over all plans of [(label, plan, source section)]."""
    results = {}
    for _, plan, source in plans:
        labels = phases(plan)
        for mode in modes:
            for controller in controllers:
                frame = junction.frames[source]
                rows = (step_rows(plan, controller, frame, junction.lat_center, lookahead) if mode == 'step'
                        else follow_rows(plan, controller, frame, junction.lat_center, offset, heading_error, lookahead))
                for label, entry in zip(labels, rows):
                    results.setdefault((mode, controller, label), []).append(entry)
    return results


def statistics(rows):
    if not rows:
        return 'none'
    errors = np.array([entry['error'] for entry in rows])
    lateral = np.array([entry['lateral'] for entry in rows])
    speeds = np.array([abs(entry['speed']) for entry in rows])
    return (f'n={len(rows):3d} error mean {errors.mean():4.2f} median {np.median(errors):4.2f} '
            f'p90 {np.percentile(errors, 90):4.2f} max {errors.max():4.2f} m | lateral p90 {np.percentile(lateral, 90):4.2f} '
            f'max {lateral.max():4.2f} m | speed error mean {speeds.mean():3.1f} m/s '
            f'| full braking or throttle {sum(entry["saturated"] for entry in rows):2d}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('traces', nargs='*', type=Path, help='nuXmv witnesses; each next to its main_<name>.smv or main.smv')
    parser.add_argument('--synthetic', nargs='+', choices=sorted(CONNECTORS), metavar='CONNECTOR',
                        help='constant-speed drives along these connectors (c01, c03, c21, c23) instead of witnesses')
    parser.add_argument('--speed', type=float, default=10.0, help='synthetic: speed in m/s')
    parser.add_argument('--lane', type=int, default=2, choices=[0, 2, 4], help='synthetic: normalized lane (2 is the centre)')
    parser.add_argument('--controller', nargs='+', choices=CONTROLLERS, default=list(CONTROLLERS))
    parser.add_argument('--mode', nargs='+', choices=['step', 'follow'], default=['step', 'follow'])
    parser.add_argument('--cars', type=int, nargs='*', help='car ids of the witnesses (default: all cars)')
    parser.add_argument('--lookahead', type=int, choices=[1, 2], default=2,
                        help='plan point the steering aims at: 2 is the second-next point as in morty.py')
    parser.add_argument('--offset', type=float, default=1.0, help='follow: start this many metres to the +y side of the plan')
    parser.add_argument('--heading-error', type=float, default=3.0, help='follow: start with this heading error in degrees')
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--config-name', default=DEFAULT_CONFIG_NAME)
    args = parser.parse_args()
    if bool(args.traces) == bool(args.synthetic):
        parser.error('give witnesses or --synthetic connectors, not both and not neither')
    junction = load_junction(args.config, args.config_name)
    groups = []
    if args.synthetic:
        for connector in args.synthetic:
            plan, source = synthetic_plan(junction, connector, args.lane, args.speed)
            groups.append((f'synthetic drive along {connector} at {args.speed:g} m/s on lane {args.lane}', [(connector, plan, source)]))
    else:
        groups.append((', '.join(trace.name for trace in args.traces), trace_plans(junction, args.traces, args.cars)))
    for title, plans in groups:
        results = evaluate(junction, plans, args.controller, args.mode, args.lookahead, args.offset, args.heading_error)
        print(f'{title} ({len(plans)} plans)')
        for mode in args.mode:
            print(f' {mode} mode, steering aims at plan point k + {args.lookahead}:')
            for controller in args.controller:
                for label in ('turn', 'straight'):
                    print(f'  {controller:8s} {label:8s} {statistics(results.get((mode, controller, label), []))}')


if __name__ == '__main__':
    main()
