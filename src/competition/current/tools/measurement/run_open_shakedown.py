"""Run the offset 1.4 m Open shakedown with the competition motion owner."""

import argparse
from collections import Counter
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys

from competition_sensor_replay import CAPTURE_GAP_LIMIT_MS, load_capture, stats
from plan_open_campaign import (ROOT, RETURN_MARGIN, SECTIONS, cases_for_shape, gap, island,
                                local_start_landing, plan_return, rotate_pose, staging_target, stopped_turnaround_remainder,
                                turnaround_progress, wrap)


WIDTHS = (.60, .60, 1., 1.)
START_DELAY_S = .60
TRANSFER_WAIT_REASONS = {'open_transfer_wait_for_recovery_rest', 'open_transfer_wait_for_fresh_lidar',
                         'open_transfer_wait_for_clear_sweeps'}


def open_runtime_environment(*, release_timing=False):
    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', PYTHONUNBUFFERED='1')
    if hasattr(os, 'sched_getaffinity') and 3 in os.sched_getaffinity(0):
        env.setdefault('CARLTRON_CONTROL_CPU', '3')
    env.setdefault('CARLTRON_AUTHORITY_NOTIFY_DIRECT_PLAN', '1')
    env.setdefault('CARLTRON_OPTIMIZED_FILTER', '1')
    if release_timing:
        env.setdefault('CARLTRON_ASYNC_CONTROL_TELEMETRY', '1')
        env.setdefault('CARLTRON_OPTIMIZED_MAP', '1')
    kernel = ROOT/'native-slot-kernels.so'
    if kernel.is_file():
        env.setdefault('CARLTRON_NATIVE_PLANAR_FILTER', str(kernel))
    return env


def shakedown(seed, limit, *, start_case=None, start_cases=(), widths=WIDTHS):
    cases = cases_for_shape(widths, seed, 'core')
    starts = [('bottom', 'CLOCK', 'middle'), ('top', 'CLOCK', 'middle'),
              ('top', 'COUNTER', 'outer'), ('left', 'COUNTER', 'middle'),
              ('bottom', 'COUNTER', 'middle'), ('top', 'COUNTER', 'inner')]
    requested = tuple(start_cases) or ((start_case,) if start_case else ())
    if not requested and widths == WIDTHS:
        selected = [next(case for case in cases if (case['side'], case['direction'], case['row']) == key)
                    for key in starts[:limit]]
    elif not requested:
        selected = cases[:limit]
    else:
        by_id = {case['id']: case for case in cases}
        if len(set(requested)) != len(requested) or any(case not in by_id for case in requested):
            raise ValueError(f'Start boxes must have distinct legal IDs: {requested}')
        selected = [by_id[case] for case in requested]
    return dict(id='offset-1.4-square' if widths == WIDTHS else 'open-layout',
                widths_m=dict(zip(SECTIONS, widths)), island_field_m=island(widths),
                cases=selected)


def give_narrow_start_landing_margin(case):
    if case['relative_widths_m'][0] != .60:
        return
    side = case['side_index']
    x, _, heading = rotate_pose(case['rear_axle_pose_m_rad'], -side % 4)
    # Center the body between the near box marking and the inner wall reserve.
    lateral = -.0225+(case['lateral_offset_m']+.025)*(.003/.006)
    case['rear_axle_pose_m_rad'] = rotate_pose((x, .50+lateral, heading), side)
    case['lateral_offset_m'] = lateral


def stopped_transfer_pose(previous, plan, frame_side):
    motion = json.loads((previous/'motion-owner.json').read_text(encoding='utf-8'))
    owner = json.loads((previous/'localization-owner.json').read_text(encoding='utf-8'))
    with (previous/'drive_commands.csv').open(encoding='utf-8', newline='') as stream:
        command = {}
        for command in csv.DictReader(stream):
            pass
    rested = owner.get('otos_outputs', [])[-5:]
    control_tick = motion.get('last_control_tick', 0.)
    if (motion.get('simulated_outputs') is not False or motion.get('shutdown_error')
            or motion.get('sensor_drops') != 0 or motion.get('trace_drops') != 0
            or command.get('motion_applied_mode') != 'brake' or command.get('actuation_allowed') != '0'
            or command.get('reason') not in TRANSFER_WAIT_REASONS
            or control_tick < plan['t'] or abs(float(command['t'])-control_tick) > .06
            or len(rested) != 5 or rested[0][0] < control_tick or rested[-1][0]-rested[0][0] < .15
            or any(not all(math.isfinite(value) for value in row[:7])
                   or math.hypot(*row[4:6]) > .025 or abs(row[6]) > math.radians(6.)
                   or math.dist(row[1:3], rested[-1][1:3]) > .01
                   or abs(wrap(row[3]-rested[-1][3])) > math.radians(1.) for row in rested)):
        raise ValueError('A transfer out of the corner requires a verified braked stop and a stable pose')
    return rotate_pose(rested[-1][1:4], frame_side)


def pose_after_motion_shutdown(previous, event, side):
    motion = json.loads((previous/'motion-owner.json').read_text(encoding='utf-8'))
    owner = json.loads((previous/'localization-owner.json').read_text(encoding='utf-8'))
    rested = owner.get('otos_outputs', [])[-5:]
    control_tick = motion.get('last_control_tick', 0.)
    if (motion.get('simulated_outputs') is not False or motion.get('shutdown_error')
            or motion.get('shutdown_exitcode') != 0 or motion.get('shutdown_join_timed_out') is not False
            or any(motion.get(field) != 0 for field in ('sensor_drops', 'trace_drops', 'recorder_drops'))
            or len(rested) != 5 or not event['t'] <= control_tick <= rested[0][0]
            or rested[-1][0]-control_tick > 3.5
            or rested[-1][0]-rested[0][0] < .15 or any(
                not all(math.isfinite(value) for value in row[:7])
                or math.hypot(*row[4:6]) > .025 or abs(row[6]) > math.radians(6.)
                or math.dist(row[1:3], rested[-1][1:3]) > .01
                or abs(wrap(row[3]-rested[-1][3])) > math.radians(1.) for row in rested)):
        raise ValueError('The interrupted transfer lacks a clean shutdown and a stationary pose')
    return rotate_pose(rested[-1][1:4], side)


def resume_shakedown(previous):
    specification = json.loads((previous/'campaign.json').read_text(encoding='utf-8'))
    report = json.loads((previous/'summary.json').read_text(encoding='utf-8'))
    events = [json.loads(line) for line in (previous/'campaign-events.jsonl').read_text(encoding='utf-8').splitlines()]
    if (report.get('complete') or report.get('recording_drops') != 0
            or report.get('motion_sensor_drops') != 0 or not events):
        raise ValueError('Resume requires an interrupted, verified transfer with intact sensor recordings')
    last = events[-1]
    prior = specification.get('resume') or {}
    finished = prior.get('completed', [])+[row['case'] for row in events if row['kind'] == 'trial_finished']
    index = last['index']
    if (type(index) is not int or not -1 <= index < len(specification['cases']) or index == -1 and prior.get('index') != -1
            or finished != [case['id'] for case in specification['cases'][:index+1]]):
        raise ValueError('The previous completed trials do not match the planned transfer')
    side = 0 if index == -1 else specification['cases'][index]['side_index']
    completed_turns = 0
    turn_dock = None
    resume_corner = False
    stopped_landing = (last['kind'] == 'held' and last.get('reason') == 'range_obstruction'
                       and last.get('phase') in ('forward_landing', 'landing_alignment'))
    resume_landing = stopped_landing and last['phase'] == 'forward_landing'
    recover_turn = (last['kind'] == 'transfer_planned' and last.get('phases', ())[:2] == ['turnaround', 'turnaround']
                    and prior.get('completed_turns') == 1)
    finishing_turn = (last['kind'] == 'transfer_planned' and index == len(specification['cases'])-1
                      and last.get('turn_dock') is not None)
    interrupted_turn = (last['kind'] == 'transfer_planned' and 0 <= index < len(specification['cases'])-1
                        and last.get('turn_dock') is not None
                        and specification['cases'][index]['direction'] != specification['cases'][index+1]['direction'])
    if (last['kind'] == 'held' and last.get('reason') == 'No checked straight staging route for this landing'
            and 0 <= index < len(specification['cases'])-1 and events[-2]['kind'] == 'trial_finished'):
        finished_race = events[-2]
        pose = pose_after_motion_shutdown(previous, finished_race, side)
        if math.dist(pose[:2], finished_race['pose'][:2]) > .04 or abs(wrap(pose[2]-finished_race['pose'][2])) > math.radians(5.):
            raise ValueError('The stationary pose moved away from the recorded finish')
        target = specification['cases'][index+1]
        widths = tuple(specification['widths_m'][key] for key in SECTIONS)
        plan_return(pose, specification['cases'][index]['direction'], target, widths)
    elif (last['kind'] == 'trial_finished' and index == len(specification['cases'])-1
            and specification.get('return_to_start')):
        pose = pose_after_motion_shutdown(previous, last, side)
        if math.dist(pose[:2], last['pose'][:2]) > .04 or abs(wrap(pose[2]-last['pose'][2])) > math.radians(5.):
            raise ValueError('The stationary pose moved away from the recorded finish')
        target = specification['cases'][index]
        widths = tuple(specification['widths_m'][key] for key in SECTIONS)
        plan_return(pose, target['direction'], target, widths)
    elif (last['kind'] == 'transfer_obstruction' and index == len(specification['cases'])-1
            and specification.get('return_to_start')):
        # An obstruction can clear and the robot can continue before shutdown.
        # Restart from the verified final rest pose and check a new return.
        pose = pose_after_motion_shutdown(previous, last, side)
        target = specification['cases'][index]
        widths = tuple(specification['widths_m'][key] for key in SECTIONS)
        plan_return(pose, target['direction'], target, widths)
    elif interrupted_turn and not recover_turn:
        side = prior.get('frame_side', side) if index == prior.get('index') else side
        pose = pose_after_motion_shutdown(previous, last, side)
        turn_dock = last['turn_dock']
        target = specification['cases'][index+1]
        direction = specification['cases'][index]['direction']
        widths = tuple(specification['widths_m'][key] for key in SECTIONS)
        completed_turns = turnaround_progress(pose, direction, island(widths), turn_dock)
        if not completed_turns:
            raise ValueError('The stopped pose is outside a checked turnaround waypoint')
        plan_return(pose, direction, target, widths, completed_turns=completed_turns, turn_dock=turn_dock)
    elif recover_turn or finishing_turn:
        motion = json.loads((previous/'motion-owner.json').read_text(encoding='utf-8'))
        owner = json.loads((previous/'localization-owner.json').read_text(encoding='utf-8'))
        rested = owner['otos_outputs'][-5:]
        command = {}
        with (previous/'drive_commands.csv').open(encoding='utf-8', newline='') as stream:
            for command in csv.DictReader(stream):
                pass
        if (motion.get('simulated_outputs') is not False or motion.get('shutdown_error')
                or (not finishing_turn and (command.get('motion_applied_mode') != 'brake'
                                           or command.get('actuation_allowed') != '0'))
                or len(rested) != 5 or rested[-1][0]-rested[0][0] < .15
                or rested[0][0] < motion['last_control_tick'] or not all(
                    math.hypot(*row[4:6]) <= .025 and abs(row[6]) <= math.radians(6.) for row in rested)):
            raise ValueError('The previous turn lacks a verified stationary stop after shutdown')
        if index == prior.get('index'):
            side = prior.get('frame_side', side)
        pose = rotate_pose(rested[-1][1:4], side)
        turn_dock = last.get('turn_dock') or prior.get('turn_dock')
        bounds = island(tuple(specification['widths_m'][key] for key in SECTIONS))
        stopped_turnaround_remainder(pose, specification['cases'][index]['direction'], bounds, turn_dock)
        recover_turn = True
    elif (last['kind'] == 'transfer_planned' and last.get('phases') == ['forward_return', 'forward_landing']
          and 0 <= index < len(specification['cases'])-1
          and specification['cases'][index]['direction'] == specification['cases'][index+1]['direction']):
        side = prior.get('frame_side', side) if index == prior.get('index') else side
        pose = stopped_transfer_pose(previous, last, side)
        target = specification['cases'][index+1]
        widths = tuple(specification['widths_m'][key] for key in SECTIONS)
        plan_return(pose, target['direction'], target, widths, resume_corner=True)
        resume_corner = True
    elif last['kind'] == 'transfer_planned':
        done = next((row for row in reversed(events) if row['kind'] == 'trial_finished'), None)
        pose = done['pose'] if done else prior['pose']
        if done is None:
            side = prior.get('frame_side', side)
    elif last['kind'] == 'held' and (stopped_landing or last['reason'] in (
            'open_transfer_endpoint_error', 'open_transfer_start_zone_unqualified', 'wall_stopping_margin')):
        owner = json.loads((previous/'localization-owner.json').read_text(encoding='utf-8'))
        rested = owner['otos_outputs'][-5:]
        command = {}
        with (previous/'drive_commands.csv').open(encoding='utf-8', newline='') as stream:
            for command in csv.DictReader(stream):
                pass
        output_stopped = command.get('motion_applied_mode') == 'brake' and command.get('actuation_allowed') == '0'
        margin_stop = last['reason'] == 'wall_stopping_margin'
        turnaround_stop = False
        if margin_stop:
            motion = json.loads((previous/'motion-owner.json').read_text(encoding='utf-8'))
            latest_plan = next((row for row in reversed(events) if row['kind'] == 'transfer_planned'), {})
            phases = latest_plan.get('phases', ())
            turnaround_stop = 'turnaround' in phases and last.get('phase', 'turnaround') == 'turnaround'
            return_phase = last.get('phase') in ('forward_return', 'reverse_alignment', 'reverse_landing', 'forward_landing')
            output_stopped = ((return_phase or turnaround_stop) and motion.get('simulated_outputs') is False
                              and not motion.get('shutdown_error') and motion.get('sensor_drops') == 0
                              and abs(last['t'] - motion.get('last_control_tick', 0.)) <= .060)
            if return_phase and not turnaround_stop:
                # The first saved pose can still be during deceleration. A
                # stable later tail is enough to seed the motor-inhibited fit.
                rested = rested[-4:]
        elif stopped_landing:
            motion = json.loads((previous/'motion-owner.json').read_text(encoding='utf-8'))
            # On an immediate hold, the last CSV row can precede the applied
            # brake. The motion owner's receipt is written after drive.stop().
            output_stopped = (command.get('actuation_allowed') == '0' and motion.get('simulated_outputs') is False
                              and not motion.get('shutdown_error') and motion.get('sensor_drops') == 0
                              and abs(last['t'] - motion.get('last_control_tick', 0.)) <= .060)
        minimum_samples, minimum_span = (4, .12) if margin_stop and return_phase and not turnaround_stop else (5, .15)
        if (len(rested) != minimum_samples or not all(
                all(map(math.isfinite, row[:7])) and math.hypot(*row[4:6]) <= .025
                and abs(row[6]) <= math.radians(6.) and math.dist(row[1:3], rested[-1][1:3]) <= .010
                and abs(wrap(row[3]-rested[-1][3])) <= math.radians(1.) for row in rested)
                or rested[-1][0] - rested[0][0] < minimum_span or rested[0][0] < last['t']
                or not output_stopped):
            raise ValueError('No braked, stationary pose was recorded at the interrupted endpoint')
        frame_side = prior.get('frame_side', side) if index == prior.get('index') else side
        pose = rotate_pose(rested[-1][1:4], frame_side)
        x, y, h = pose
        side = min(range(4), key=(y, x, 3.-y, 3.-x).__getitem__)
        target = (specification['cases'][index+1] if index+1 < len(specification['cases'])
                  else specification['cases'][index] if specification.get('return_to_start') else staging_target())
        goal = target['rear_axle_pose_m_rad']
        if stopped_landing:
            stopped_pose = last['pose']
            planned = last['goal']
            target_tolerance = .003 if resume_landing else .25
            if (math.dist(pose[:2], stopped_pose[:2]) > .055 or abs(wrap(pose[2]-stopped_pose[2])) > math.radians(5.)
                    or math.dist(planned[:2], goal[:2]) > target_tolerance
                    or abs(wrap(planned[2]-goal[2])) > math.radians(1.)):
                raise ValueError('The stopped pose or target does not match the interrupted landing')
        elif margin_stop:
            direction = specification['cases'][max(index, 0)]['direction']
            local_h = rotate_pose(pose, -side % 4)[2]
            bounds = island(tuple(specification['widths_m'][key] for key in SECTIONS))
            if turnaround_stop:
                turn_dock = latest_plan.get('turn_dock')
                completed_turns = turnaround_progress(pose, direction, bounds, turn_dock)
            aligned = abs(wrap(local_h-(math.pi if direction == 'CLOCK' else 0.))) <= math.radians(8.)
            local_escape = (not turnaround_stop and 'row' in target and target['direction'] == direction
                            and local_start_landing(pose, goal, bounds) is not None)
            if ((gap(pose, bounds) < RETURN_MARGIN and not local_escape)
                    or not (completed_turns if turnaround_stop else aligned)):
                raise ValueError('The stopped transfer does not have a qualified corridor pose')
        else:
            goal = last.get('goal', goal)
            if math.dist((x, y), goal[:2]) > .08 or abs(wrap(h-goal[2])) > math.radians(12.):
                raise ValueError('The parked robot is outside the checked landing retry area')
    else:
        raise ValueError('The previous run did not stop at a resumable transfer stage')
    specification['resume'] = dict(index=index, pose=pose, frame_side=side, previous=str(previous),
                                   completed=finished, completed_turns=completed_turns, turn_dock=turn_dock,
                                   recover_turn=recover_turn, resume_landing=resume_landing, resume_corner=resume_corner)
    return specification


def start_from_staging(specification, previous):
    old = json.loads((previous/'campaign.json').read_text(encoding='utf-8'))
    summary = json.loads((previous/'summary.json').read_text(encoding='utf-8'))
    events = (previous/'campaign-events.jsonl').read_text(encoding='utf-8').splitlines()
    last = json.loads(events[-1]) if events else {}
    pose = last.get('pose', ())
    staging = staging_target()['rear_axle_pose_m_rad']
    command = {}
    with (previous/'drive_commands.csv').open(encoding='utf-8', newline='') as stream:
        for command in csv.DictReader(stream):
            pass
    if (old['widths_m'] != specification['widths_m'] or last.get('kind') != 'campaign_finished'
            or len(pose) != 3 or not all(math.isfinite(value) for value in pose)
            or math.dist(pose[:2], staging[:2]) > .025 or abs(wrap(pose[2]-staging[2])) > math.radians(7.)
            or summary.get('recording_drops') != 0 or summary.get('motion_sensor_drops') != 0
            or command.get('motion_applied_mode') != 'brake' or command.get('actuation_allowed') != '0'):
        raise ValueError('The previous run must show a settled, braked return to staging in this layout')
    specification['resume'] = dict(index=-1, pose=pose, frame_side=0, previous=str(previous), completed=[])
    return specification


def start_from_open_finish(specification, previous, *, frame_side=0, transfer_only=False):
    """Use the last official run's settled pose as a prior for fresh onboard fitting."""
    owner = json.loads((previous/'localization-owner.json').read_text(encoding='utf-8'))
    motion = json.loads((previous/'motion-owner.json').read_text(encoding='utf-8'))
    with (previous/'drive.csv').open(encoding='utf-8', newline='') as stream:
        finish = next((row for row in csv.DictReader(stream) if row['smart_parking_state'] == 'free_race_done'
                       and (not transfer_only or row.get('race_full_gate_pass_count') == '3')), None)
    case = specification['cases'][0]
    stopped = owner['otos_outputs'][-5:]
    if (finish is None or finish['startup_direction'] not in ('CLOCK', 'COUNTER')
            or (not transfer_only and (case['side_index'] != 0 or finish['startup_direction'] != case['direction']))
            or motion.get('simulated_outputs') is not False or motion.get('sensor_drops') != 0
            or motion.get('recorder_drops') != 0 or motion.get('shutdown_error')
            or len(stopped) != 5 or stopped[0][0] < float(finish['t'])
            or not all(math.hypot(*row[4:6]) <= .025 and abs(row[6]) <= math.radians(6.) for row in stopped)):
        raise ValueError('The saved official finish does not supply a stationary start for this transfer')
    direction = finish['startup_direction']
    pose = (pose_after_motion_shutdown(previous, {'t': float(finish['t'])}, frame_side)
            if transfer_only else stopped[-1][1:4])
    plan_return(pose, direction, case, tuple(specification['widths_m'][s] for s in SECTIONS))
    specification['resume'] = dict(index=-1, pose=pose, frame_side=frame_side, previous=str(previous), completed=[],
                                   source_direction=direction)
    if transfer_only:
        specification['transfer_only'] = True
    return specification


def start_from_start_box(specification, previous):
    old = json.loads((previous/'campaign.json').read_text(encoding='utf-8'))
    report = json.loads((previous/'summary.json').read_text(encoding='utf-8'))
    events = (previous/'campaign-events.jsonl').read_text(encoding='utf-8').splitlines()
    finish = json.loads(events[-1]) if events else {}
    motion = json.loads((previous/'motion-owner.json').read_text(encoding='utf-8'))
    with (previous/'drive_commands.csv').open(encoding='utf-8', newline='') as stream:
        command = {}
        for command in csv.DictReader(stream):
            pass
    first = specification['cases'][0]
    previous_case = old['cases'][-1]
    pose = finish.get('pose', ())
    if (not report.get('complete') or not report.get('capture_verified') or not old.get('return_to_start')
            or old['widths_m'] != specification['widths_m'] or previous_case['direction'] != first['direction']
            or finish.get('kind') != 'campaign_finished' or len(pose) != 3 or not all(map(math.isfinite, pose))
            or motion.get('simulated_outputs') is not False or motion.get('shutdown_error')
            or command.get('motion_applied_mode') != 'brake' or command.get('actuation_allowed') != '0'):
        raise ValueError('The saved campaign must have a verified braked start box in the same driving direction')
    anchor = previous_case['rear_axle_pose_m_rad']
    if math.dist(pose[:2], anchor[:2]) > .025 or abs(wrap(pose[2]-anchor[2])) > math.radians(7.):
        raise ValueError('The saved finish does not match the previous start box')
    if tuple(anchor) != tuple(first['rear_axle_pose_m_rad']):
        widths = tuple(specification['widths_m'][key] for key in SECTIONS)
        plan_return(pose, first['direction'], first, widths)
    side = previous_case['side_index']
    specification['resume'] = dict(index=-1, pose=pose, frame_side=side,
                                   previous=str(previous), completed=[])
    return specification


def start_from_transfer_stop(specification, previous, *, transfer_only=False):
    """Reacquire for a new trial from a verified braked stop."""
    old = json.loads((previous/'campaign.json').read_text(encoding='utf-8'))
    motion = json.loads((previous/'motion-owner.json').read_text(encoding='utf-8'))
    owner = json.loads((previous/'localization-owner.json').read_text(encoding='utf-8'))
    lines = (previous/'campaign-events.jsonl').read_text(encoding='utf-8').splitlines()
    stop = json.loads(lines[-1]) if lines else {}
    propulsion_requested = False
    last_brake = None
    with (previous/'drive_commands.csv').open(encoding='utf-8', newline='') as stream:
        command = {}
        for command in csv.DictReader(stream):
            propulsion_requested |= (command.get('actuation_allowed') == '1'
                                     and command.get('motion_applied_mode') == 'drive_brake')
            if command.get('actuation_allowed') == '0' and command.get('motion_applied_mode') == 'brake':
                last_brake = command
    # A terminal wall hold can land between a control tick and the asynchronous
    # brake write. The clean hardware shutdown also writes brake and neutral.
    brake_confirmed = ((command.get('actuation_allowed') == '0' and command.get('motion_applied_mode') == 'brake')
                       or abs(stop.get('t', -1.)-motion.get('last_control_tick', 0.)) <= .060)
    reason = stop.get('reason')
    case = specification['cases'][0]
    endpoint_stop = (reason == 'open_transfer_endpoint_error' and transfer_only and old.get('transfer_only')
                     and old['cases'][0]['id'] == case['id']
                     and old.get('resume', {}).get('source_direction') == case['direction'])
    known_transfer_stop = stop.get('kind') == 'held' and (
        reason == 'open_transfer_start_zone_unqualified' or endpoint_stop
        or (reason == 'wall_stopping_margin' and stop.get('phase') == 'forward_return'))
    known_start_box_stop = (len(lines) == 1 and stop.get('kind') == 'held' and stop.get('index') == 0
                            and reason == 'open_campaign_start_mismatch' and not propulsion_requested
                            and not old.get('resume') and old['cases'][0]['id'] == case['id'])
    console = (previous.parent/'console.log').read_text(encoding='utf-8') if (previous.parent/'console.log').is_file() else ''
    known_race_stop = (stop.get('kind') == 'trial_started' and stop.get('case') == case['id']
                       and command.get('reason') == 'blocked'
                       and command.get('actuation_allowed') == '0'
                       and command.get('motion_applied_mode') == 'brake'
                       and 'Open campaign timed out in race' in console)
    known_timeout = (transfer_only and old.get('transfer_only') and old['cases'][0]['id'] == case['id']
                     and old.get('resume', {}).get('source_direction') == case['direction']
                     and 'Open campaign timed out in transfer' in console
                     and last_brake is command and command.get('reason') in TRANSFER_WAIT_REASONS | {
                         'competition_estimator: Fusion map support stale',
                         'competition_estimator: Fusion covariance exceeds pilot bound',
                     })
    if known_timeout:
        stop = dict(t=float(command['t']), index=-1)
    if (old['widths_m'] != specification['widths_m']
            or not (known_transfer_stop or known_race_stop or known_start_box_stop or known_timeout)
            or motion.get('simulated_outputs') is not False or motion.get('shutdown_exitcode') != 0
            or motion.get('shutdown_join_timed_out') is not False or motion.get('sensor_drops') != 0
            or motion.get('trace_drops') != 0 or motion.get('shutdown_error')
            or not brake_confirmed):
        raise ValueError('The transfer does not have a verified hardware brake and shutdown')
    raw, drops = load_capture(previous)
    tail = raw.get('otos', ())[-3:]
    rows = owner.get('otos_outputs', ())[-5:]
    if (drops or len(tail) != 3 or len(rows) != 5 or rows[0][0] < stop['t']
            or not all(row['admitted_to_control'] and row['received_t'] > float(command['t'])
                       and math.hypot(*row['velocity_mps_dps'][:2]) <= .030
                       and abs(row['velocity_mps_dps'][2]) <= 6. for row in tail)
            or not all(math.isfinite(value) for value in rows[-1][1:4])):
        raise ValueError('The transfer lacks raw rest evidence and a finite LiDAR pose after braking')
    index = stop['index']
    if index >= 0:
        previous_side = old['cases'][index]['side_index']
    else:
        previous_side = old['resume']['frame_side']
    pose = rotate_pose(rows[-1][1:4], previous_side)
    x, y, _ = pose
    side = min(range(4), key=(y, x, 3.-y, 3.-x).__getitem__)
    widths = tuple(specification['widths_m'][key] for key in SECTIONS)
    if known_timeout or endpoint_stop:
        local = rotate_pose(pose, -side % 4)
        heading = math.pi if case['direction'] == 'CLOCK' else 0.
        if abs(wrap(local[2]-heading)) > math.radians(20.):
            raise ValueError('The stopped heading does not match the previous transfer direction')
    if reason == 'open_transfer_start_zone_unqualified' and not specification.get('start_landing_margin'):
        # Recover farther into the middle strip. Preserve ordinary start
        # placements so the campaign still exercises its existing edge cases.
        give_narrow_start_landing_margin(case)
    if gap(pose, island(widths)) < RETURN_MARGIN:
        raise ValueError('The stopped pose has insufficient clearance for a checked return')
    plan_return(pose, case['direction'], case, widths)
    specification['resume'] = dict(index=-1, pose=pose, frame_side=side, previous=str(previous), completed=[])
    if transfer_only:
        specification['transfer_only'] = True
        specification['resume']['source_direction'] = case['direction']
    return specification


def runtime_command(output, specification, drive, *, maintained_enable=False, lab_max_duty=None,
                    verify_speed=False, inward_route=False, verification_duty=.66, corner_radius=.29,
                    outline_commit=0., trial_speed=1.20, exit_lead_ms=0., gyro_lidar_trial=False,
                    otos_recovery_trial=False, negative_trim_limit=.05, corner_speed_tune=False,
                    open_release_profile=False):
    official = specification is None
    profile = ['--official-run'] if official else ['--lab-open-campaign', str(specification)]
    if open_release_profile:
        profile.append('--open-release-profile')
    if maintained_enable:
        profile.append('--lab-maintained-enable')
    if gyro_lidar_trial:
        profile.append('--lab-open-gyro-lidar')
    if otos_recovery_trial:
        profile.append('--lab-open-otos-recovery')
    if official or verify_speed:
        profile.extend(('--drivebase-current-forward-limit-mps', str(trial_speed),
                        '--drivebase-target-model-max-duty', str(verification_duty),
                        '--drivebase-target-model-duty-margin', '.08'))
    elif lab_max_duty is not None:
        profile.extend(('--drivebase-target-model-max-duty', str(lab_max_duty)))
    if official or inward_route:
        profile.extend(('--free-race-outer-lane-m', '.30', '--free-race-layout-inside-lane-m', '.68',
                        '--free-race-layout-corner-radius-m', str(corner_radius)))
    if outline_commit:
        profile.extend(('--free-race-outline-commit-offset-m', str(outline_commit),
                        '--no-navigation-fixed-route-recovery-connector'))
    if exit_lead_ms:
        profile.extend(('--free-race-exit-lead-ms', str(exit_lead_ms)))
    if negative_trim_limit != .05:
        profile.extend(('--drivebase-target-model-negative-trim-limit', str(negative_trim_limit)))
    if corner_speed_tune:
        profile.extend(('--lab-open-corner-speed-feedback', '--drive-command-steering-speed-min-mps', str(trial_speed)))
    return [sys.executable, '-B', str(ROOT/'src/tests/perception_web_test.py'),
            *profile, '--direct-competition-control',
            '--free-race-native-discovery', '--free-race-stationary-start-lane',
            '--race-mode', 'auto', '--navigation-direction', 'auto',
            '--competition-start-delay-s', str(START_DELAY_S),
            '--free-race-speed-mps', str(trial_speed), '--free-race-lookahead-m', '.38',
            '--drive-command-max-speed-mps', str(trial_speed), '--deadman-source', 'physical',
            '--no-reset-tracking', '--no-web-portal', '--no-camera-color',
            '--integration-native-capture', str(output/'acquisition.npz'),
            '--drive-debug-log', str(output/'drive.csv'), '--log-root', str(output/'robot'),
            '--enable-drive-control' if drive else '--no-drive-control']


def speed_evidence(samples, start, finish, target=1.20):
    peak, longest, began, previous = 0., 0., None, None
    low, high = round(target-.05, 2), round(target+.05, 2)
    for sample in samples:
        t = sample['received_t']
        if t < start:
            continue
        if t > finish:
            break
        x, y = sample['velocity_mps_dps'][:2]
        speed = math.hypot(x, y)
        peak = max(peak, speed)
        if sample.get('admitted_to_control') and low <= speed <= high:
            if began is None or t-previous > .025:
                began = t
            longest = max(longest, t-began)
        else:
            began = None
        previous = t
    duration_key = 'sustained_' + f'{target:.2f}'.replace('.', 'p') + 's'
    return dict(measured_peak_mps=peak, speed_verified=longest >= .40, **{duration_key: longest})


def race_control_evidence(path, starts, stops):
    """Measure the applied-motion window between launch and the scripted finish."""
    traces = {}
    with path.open(encoding='utf-8', newline='') as stream:
        rows = list(csv.DictReader(stream))
    for case, start in starts.items():
        if case not in stops:
            continue
        trial = [row for row in rows if start <= float(row['t']) <= stops[case]]
        launch = next((i for i, row in enumerate(trial)
                       if row['actuation_allowed'] == '1' and float(row['motion_applied_duty'] or 0.) > 0.), None)
        finish = next((i for i, row in enumerate(trial) if row['reason'] == 'free_race_finish_stop'), None)
        if launch is None or finish is None or finish <= launch:
            continue
        moving = trial[launch:finish]
        leases = [float(row['mission_lease_remaining_ms']) for row in moving if row['mission_lease_remaining_ms']]
        map_ages = [float(row['steering_tracking_map_age_s']) for row in moving if row['steering_tracking_map_age_s']]
        brakes = Counter(row['reason'] for row in moving if row['motion_applied_mode'] == 'brake')
        speed = max(float(row['target_mps'] or 0.) for row in moving)
        traces[case] = dict(motion_rows=len(moving), unplanned_brake_rows=dict(brakes),
                            max_commanded_speed_mps=speed,
                            max_motion_trace_gap_ms=1000.*max(
                                (float(b['t'])-float(a['t']) for a, b in zip(moving, trial[launch+1:finish+1])),
                                default=math.inf),
                            min_watchdog_remaining_ms=min(leases, default=None),
                            max_steering_map_age_ms=1000.*max(map_ages) if map_ages else None)
        plan_ages = [1000.*(float(row['t'])-float(row['command_source_t'])) for row in moving
                     if row.get('command_source') == 'navigation' and row.get('command_source_t')
                     and row['actuation_allowed'] == '1' and float(row['target_mps'] or 0.) > 0.]
        if plan_ages:
            traces[case]['consumed_navigation_age_ms'] = stats(plan_ages)
            traces[case]['navigation_ticks_at_or_above_40ms'] = sum(age >= 40. for age in plan_ages)
    return traces


def corner_evidence(samples, start, finish):
    speeds, yaw_rates, lateral = [], [], []
    for row in samples:
        if row['received_t'] < start:
            continue
        if row['received_t'] > finish:
            break
        if not row.get('admitted_to_control'):
            continue
        x, y, yaw = row['velocity_mps_dps']
        speed = math.hypot(x, y)
        if math.isfinite(speed) and math.isfinite(yaw) and speed >= .35 and abs(yaw) >= 40.:
            speeds.append(speed)
            yaw_rates.append(abs(yaw))
            lateral.append(speed*math.radians(abs(yaw)))
    return dict(samples=len(speeds), speed_mps=stats(speeds),
                yaw_rate_deg_s=stats(yaw_rates), lateral_acceleration_mps2=stats(lateral))


def audit(output, specification, *, runtime_status=None):
    events_path = output/'campaign-events.jsonl'
    events = []
    resume = specification.get('resume') or {}
    prior_trials = resume.get('completed', [])
    transfer_only = specification.get('transfer_only', False)
    report = dict(requested=0 if transfer_only else len(specification['cases'])-len(prior_trials),
                  capture_verified=False)
    if transfer_only:
        report['destination'] = specification['cases'][0]['id']
    if resume:
        report.update(resumed_from=resume['previous'], previously_completed_trials=prior_trials)
    streams, motion = {}, {}
    try:
        if events_path.exists():
            for line in events_path.read_text(encoding='utf-8').splitlines():
                row = json.loads(line)
                if not math.isfinite(row['t']) or not isinstance(row['kind'], str):
                    raise ValueError('Invalid campaign event')
                events.append(row)
    except (ValueError, TypeError, KeyError, OSError) as exc:
        report['events_error'] = str(exc)
    kinds = Counter(row['kind'] for row in events)
    report['events'] = dict(kinds)
    try:
        streams, drops = load_capture(output)
        motion = json.loads((output/'motion-owner.json').read_text(encoding='utf-8'))
        report['recording'] = {name: dict(frames=len(rows), interval_ms=stats(
            [1000*(b['received_t']-a['received_t']) for a,b in zip(rows, rows[1:])])) for name,rows in streams.items()}
        started = next((row.get('trigger_t') or row['t'] for row in events
                        if row['kind'] in ('trial_started', 'transfer_resumed')), None)
        finished = next((row['t'] for row in events if row['kind'] == 'campaign_finished'), None)
        covers = (started is not None and finished is not None and started < finished
                  and {'otos', 'lidar_ros'}.issubset(streams))
        if covers:
            for name, rows in streams.items():
                limit = CAPTURE_GAP_LIMIT_MS[name]
                active = [row['received_t'] for row in rows if started <= row['received_t'] <= finished]
                edges = [started, *active, finished]
                max_gap = 1000*max(b-a for a,b in zip(edges, edges[1:]))
                report['recording'][name].update(active_frames=len(active), active_max_gap_ms=max_gap,
                                                 active_gap_limit_ms=limit)
                covers &= bool(active) and max_gap <= limit
        sensor_drops = motion.get('sensor_drops')
        report.update(recording_drops=drops, motion_sensor_drops=sensor_drops,
                      capture_verified=covers and drops == 0 and sensor_drops == 0 and not motion.get('shutdown_error'))
    except (ValueError, KeyError, OSError) as exc:
        report['recording_error'] = str(exc)
    trial_ids = [] if transfer_only else [
        case['id'] for case in specification['cases'][len(prior_trials):]]
    mission_events = [row for row in events if row['kind'] in ('trial_started', 'trial_finished', 'campaign_finished')]
    expected = [(kind, case) for case in trial_ids for kind in ('trial_started', 'trial_finished')]
    expected.append(('campaign_finished', None))
    report['complete'] = ('events_error' not in report and kinds['held'] == 0 and report['capture_verified']
                          and kinds['transfer_resumed'] == int(bool(resume))
                          and [(row['kind'], row.get('case')) for row in mission_events] == expected
                          and all(a['t'] < b['t'] for a,b in zip(mission_events, mission_events[1:])))
    report['trial_timings'] = [dict(case=row['case'], **row['race_timing']) for row in mission_events
                               if row['kind'] == 'trial_finished' and row.get('race_timing')]
    if specification.get('verify_speed'):
        report['speed_verification_duty_ceiling'] = specification.get('verify_speed_duty', .66)
        starts = {row['case']:row['t'] for row in mission_events if row['kind'] == 'trial_started'}
        stops = {row['case']:row['t'] for row in mission_events if row['kind'] == 'trial_finished'}
        speed_target = specification.get('trial_speed_mps', 1.20)
        report['speed_verification'] = [dict(case=case, **speed_evidence(streams.get('otos', ()), start, stops[case], speed_target))
                                        for case,start in starts.items() if case in stops]
        report['complete'] &= len(report['speed_verification']) == report['requested'] and all(
            value['speed_verified'] for value in report['speed_verification'])
        try:
            control = race_control_evidence(output/'drive_commands.csv', starts, stops)
        except (ValueError, KeyError, OSError) as exc:
            report['control_trace_error'] = str(exc)
            control = {}
        report['race_control'] = control
        report['corner_response'] = {case: corner_evidence(streams.get('otos', ()), start, stops[case])
                                     for case, start in starts.items() if case in stops}
        cases = specification['cases']
        directions = sorted({case['direction'] for case in cases})
        widths = sorted({case['relative_widths_m'][0] for case in cases})
        timed_laps = {row['case']: row.get('full_gate_pass_count') for row in report['trial_timings']}
        report['six_run_onboard_verified'] = (
            report['complete'] and not prior_trials and len(cases) == 6
            and directions == ['CLOCK', 'COUNTER'] and widths == [.60, 1.]
            and motion.get('simulated_outputs') is False and motion.get('trace_drops') == 0
            and runtime_status == 0 and len(control) == 6
            and all(timed_laps.get(case) == 3 and not row['unplanned_brake_rows']
                    and 0. < row['max_commanded_speed_mps'] <= 1.50
                    and row['max_motion_trace_gap_ms'] <= 60.
                    and row['min_watchdog_remaining_ms'] is not None and row['min_watchdog_remaining_ms'] > 0.
                    and row['max_steering_map_age_ms'] is not None and row['max_steering_map_age_ms'] <= 300.
                    for case, row in control.items()))
    if specification.get('inward_route'):
        report['race_geometry'] = dict(narrow_lane_m=.30, wide_lane_m=.68,
                                       corner_radius_m=specification.get('corner_radius_m', .29))
    (output/'summary.json').write_text(json.dumps(report, indent=2)+'\n', encoding='utf-8')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--drive', action='store_true', help='After the motor-inhibited sensor check, arm the physical start button')
    parser.add_argument('--official', action='store_true', help='Run one autonomous competition mission with the physical start button and native logging')
    parser.add_argument('--open-release-profile', action='store_true', help='Select the 1.40 m/s Open Challenge profile for the competition start')
    parser.add_argument('--maintained-enable', action='store_true',
                        help='Explicitly start a lab run with the hardware enable on. Opening it stops the run.')
    parser.add_argument('--resume-transfer', type=Path, help='Continue an interrupted lab transfer from its saved run directory')
    parser.add_argument('--recovery-pose', type=float, nargs=3, metavar=('X_M', 'Y_M', 'HEADING_DEG'),
                        help='Use a fresh field pose as the LiDAR fit prior for a return after the final race')
    parser.add_argument('--retry-from-transfer-stop', action='store_true',
                        help='Reposition from a verified return stop and run a fresh copy of the completed trial')
    parser.add_argument('--from-staging', type=Path, help='Use a previously recorded lab finish at the staging point')
    parser.add_argument('--from-start-box', type=Path, help='Requalify the previous campaign’s settled start box with live LiDAR')
    parser.add_argument('--from-transfer-stop', type=Path, help='Reacquire a saved braked transfer before new trials')
    parser.add_argument('--from-open-finish', type=Path,
                        help='Reposition using a fresh LiDAR fit near the official run’s saved finish pose')
    parser.add_argument('--transfer-only-from', choices=SECTIONS, metavar='FINISH_FRAME_SIDE',
                        help='Land in one start box after an official finish without starting a race')
    parser.add_argument('--layout-widths', nargs=4, type=float, choices=(.60, 1.), metavar='M',
                        help='Transfer layout gaps in south, west, north, east order')
    parser.add_argument('--single-transfer-preflight', action='store_true',
                        help='Use the transfer owner’s live stationary check without a separate simulated run')
    parser.add_argument('--return-to-start', action='store_true', help='Finish the test in the final race’s start box')
    parser.add_argument('--corner-radius', type=float, default=.29)
    parser.add_argument('--trial-speed', type=float, choices=(1.00, 1.20, 1.40, 1.42), help='Lab race speed, including the corners')
    parser.add_argument('--gyro-lidar-test', action='store_true', help='Keep OTOS translation out of the 1.00 m/s trial')
    parser.add_argument('--otos-recovery-test', action='store_true', help='Try sample-based OTOS recovery and a 165 ms bridge')
    parser.add_argument('--outline-commit', type=float, default=0.)
    parser.add_argument('--exit-lead-ms', type=float, default=0., help='Small pose preview where path curvature falls')
    parser.add_argument('--lab-max-duty', type=float, help='Change the lab duty ceiling while holding the 1.20 m/s speed cap')
    parser.add_argument('--verify-speed', action='store_true', help='Use the 1.20 m/s velocity profile and verify it on measured OTOS speed')
    parser.add_argument('--verify-speed-duty', type=float, help='Trial duty ceiling for the measured 1.20 m/s profile')
    parser.add_argument('--negative-trim-limit', type=float, help='Trial limit for learned downward duty correction')
    parser.add_argument('--corner-speed-tune', action='store_true',
                        help='Use bounded OTOS speed blending and request the trial speed through corners')
    parser.add_argument('--inward-route', action='store_true', help='Test the inward shifted Open lanes and the smaller corner radius')
    parser.add_argument('--one-next', action='store_true', help='Run just the next timed trial after a resumed lab transfer')
    parser.add_argument('--runs', type=int, choices=range(1, 7), help='Number of lab trials (default: 2)')
    parser.add_argument('--start-case', action='append', help='Select legal start boxes in trial order')
    parser.add_argument('--start-landing-margin', action='store_true', help='Allow for measured docking error in narrow start strips')
    parser.add_argument('--seed', type=int, help='Seed for the randomized lab start targets')
    args = parser.parse_args()
    if args.official and not args.drive:
        parser.error('--official requires --drive')
    if args.open_release_profile and not args.official:
        parser.error('--open-release-profile requires --official')
    if args.transfer_only_from and (not (args.from_open_finish or args.from_transfer_stop)
                                    or not args.start_case or len(args.start_case) != 1
                                    or args.verify_speed or args.return_to_start):
        parser.error('--transfer-only-from requires a verified stop and one target start box')
    if args.layout_widths and not args.transfer_only_from:
        parser.error('--layout-widths is for between-race transfers')
    if args.single_transfer_preflight and not args.transfer_only_from:
        parser.error('--single-transfer-preflight applies only to between-race transfers')
    widths = tuple(args.layout_widths) if args.layout_widths else WIDTHS
    if args.official and (args.runs is not None or args.seed is not None or args.from_staging or args.lab_max_duty is not None
                          or args.verify_speed or args.inward_route or args.from_open_finish or args.from_start_box
                          or args.trial_speed or args.return_to_start or args.exit_lead_ms or args.retry_from_transfer_stop
                          or args.start_case or args.start_landing_margin or args.gyro_lidar_test
                          or args.otos_recovery_test or args.from_transfer_stop or args.negative_trim_limit is not None
                          or args.corner_speed_tune):
        parser.error('--official does not take lab trial or placement settings')
    if args.maintained_enable and (args.official or not args.drive):
        parser.error('--maintained-enable requires a driven lab shakedown')
    if sum(bool(item) for item in (args.from_open_finish, args.from_staging, args.from_start_box,
                                  args.from_transfer_stop, args.resume_transfer)) > 1:
        parser.error('Choose one source for the initial position')
    if args.resume_transfer and (args.official or args.runs is not None or args.seed is not None):
        parser.error('--resume-transfer uses the interrupted lab configuration')
    if args.start_case and (args.resume_transfer or len(args.start_case) > len(cases_for_shape(widths, 0, 'core'))
                            or args.runs not in (None, len(args.start_case))):
        parser.error('--start-case selects distinct legal starts and must match --runs if specified')
    if args.recovery_pose is not None and (not args.resume_transfer or args.retry_from_transfer_stop or args.one_next):
        parser.error('--recovery-pose requires return-only recovery after the final race')
    if args.retry_from_transfer_stop and (not args.resume_transfer or args.one_next):
        parser.error('--retry-from-transfer-stop requires a saved transfer and schedules a fresh trial')
    if args.lab_max_duty is not None and not .40 <= args.lab_max_duty <= .55:
        parser.error('--lab-max-duty must be between 0.40 and 0.55')
    if args.verify_speed and args.lab_max_duty is not None:
        parser.error('--verify-speed selects its own drivebase profile')
    if args.negative_trim_limit is not None and (not args.verify_speed or not .05 <= args.negative_trim_limit <= .12):
        parser.error('--negative-trim-limit requires --verify-speed and a limit between 0.05 and 0.12')
    if args.corner_speed_tune and (args.trial_speed != 1.40 or not args.verify_speed):
        parser.error('--corner-speed-tune requires a verified 1.40 m/s Open trial')
    if (args.trial_speed or 1.20) > 1.20 and not (args.verify_speed and args.inward_route and args.outline_commit):
        parser.error('Faster lab trials require speed verification and the outline-based route')
    if args.exit_lead_ms and (not args.outline_commit or not 0. < args.exit_lead_ms <= 30.):
        parser.error('--exit-lead-ms requires the outline policy and a preview of at most 30 ms')
    if args.gyro_lidar_test and (args.trial_speed != 1.00 or not args.verify_speed or args.otos_recovery_test):
        parser.error('--gyro-lidar-test requires --trial-speed 1.00 and --verify-speed')
    if args.trial_speed == 1.00 and not args.gyro_lidar_test:
        parser.error('--trial-speed 1.00 is reserved for --gyro-lidar-test')
    duty_limit = {1.00: .66, 1.20: .70, 1.40: .76, 1.42: .82}[args.trial_speed or 1.20]
    if args.verify_speed_duty is not None and (not args.verify_speed or not .66 <= args.verify_speed_duty <= duty_limit):
        parser.error(f'--verify-speed-duty requires --verify-speed and a ceiling between 0.66 and {duty_limit:.2f}')
    if args.one_next and not args.resume_transfer:
        parser.error('--one-next requires a resumed transfer')
    if not sys.platform.startswith('linux'):
        parser.error('Run this launcher in the Pi terminal with its normal ROS environment')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    env = open_runtime_environment(release_timing=not args.official or args.open_release_profile)
    if args.transfer_only_from:
        env['CARLTRON_OPEN_TRANSFER_DIRECT_WALL_SUPPORT'] = '1'
    config = None
    if args.official:
        print('Competition runtime. An already active physical start input is accepted when ready. Otherwise press it once. Ctrl+C closes the recording after the settled finish.', flush=True)
    else:
        spec = (resume_shakedown(args.resume_transfer.resolve()) if args.resume_transfer else
                shakedown(20261129 if args.seed is None else args.seed, args.runs or 2,
                          start_cases=args.start_case or (), widths=widths))
        if args.start_landing_margin and not spec.get('start_landing_margin'):
            if spec.get('resume'):
                parser.error('Set the landing margin before starting a block')
            for case in spec['cases']:
                give_narrow_start_landing_margin(case)
            spec['start_landing_margin'] = True
        if args.recovery_pose is not None:
            resume = spec['resume']
            case = spec['cases'][-1]
            widths = tuple(spec['widths_m'][key] for key in SECTIONS)
            x, y, heading = args.recovery_pose
            pose = (x, y, wrap(math.radians(heading)))
            if (resume['completed'] != [row['id'] for row in spec['cases']] or not spec.get('return_to_start')
                    or not all(math.isfinite(value) for value in pose) or gap(pose, island(widths)) < RETURN_MARGIN):
                raise ValueError('The new pose must be clear on a finished campaign that is returning to its start box')
            plan_return(pose, case['direction'], case, widths)
            resume.update(pose=pose, frame_side=case['side_index'], completed_turns=0, turn_dock=None,
                          recover_turn=False, resume_landing=False, resume_corner=False)
        if args.retry_from_transfer_stop:
            resume = spec['resume']
            if (len(spec['cases']) != 1 or resume['index'] != 0 or not spec.get('return_to_start')
                    or resume['completed'] != [spec['cases'][0]['id']] or resume['recover_turn']):
                raise ValueError('Retry requires one completed timed trial and a verified stop on its return')
            resume.update(index=-1, completed=[])
        if args.from_staging:
            spec = start_from_staging(spec, args.from_staging.resolve())
        if args.from_open_finish:
            spec = start_from_open_finish(spec, args.from_open_finish.resolve(),
                                          frame_side=SECTIONS.index(args.transfer_only_from) if args.transfer_only_from else 0,
                                          transfer_only=bool(args.transfer_only_from))
        if args.from_start_box:
            spec = start_from_start_box(spec, args.from_start_box.resolve())
        if args.from_transfer_stop:
            spec = start_from_transfer_stop(spec, args.from_transfer_stop.resolve(),
                                            transfer_only=bool(args.transfer_only_from))
        if args.trial_speed is not None:
            spec['trial_speed_mps'] = args.trial_speed
        if args.gyro_lidar_test:
            spec['gyro_lidar_trial'] = True
        if args.otos_recovery_test:
            spec['otos_recovery_trial'] = True
        if args.verify_speed:
            spec['verify_speed'] = True
        if args.verify_speed_duty is not None:
            spec['verify_speed_duty'] = args.verify_speed_duty
        if args.negative_trim_limit is not None:
            spec['negative_trim_limit'] = args.negative_trim_limit
        if args.corner_speed_tune:
            spec['corner_speed_tune'] = True
        if args.inward_route:
            spec['inward_route'] = True
            spec['corner_radius_m'] = args.corner_radius
        if args.outline_commit:
            spec['outline_commit_m'] = args.outline_commit
        if args.exit_lead_ms:
            spec['exit_lead_ms'] = args.exit_lead_ms
        if args.return_to_start:
            spec['return_to_start'] = True
        if args.one_next:
            stop = spec['resume']['index']+2
            if stop > len(spec['cases']):
                parser.error('The saved transfer has no next timed trial')
            spec['cases'] = spec['cases'][:stop]
        config = output/'campaign.json'
        config.write_text(json.dumps(spec, indent=2)+'\n', encoding='utf-8')
        if spec.get('resume'):
            print('Planning a transfer from the independently localized stop.', flush=True)
        else:
            x, y, h = spec['cases'][0]['rear_axle_pose_m_rad']
            print(f'Island X=0.60–2.00 m, Y=0.60–2.00 m. First rear axle near ({x:.3f}, {y:.3f}) m, {math.degrees(h):.0f}°.', flush=True)
        if not args.single_transfer_preflight:
            print('Checking LiDAR, OTOS, discovery and the raw recorder with propulsion inhibited.', flush=True)
            preflight_options = ['--transfer-preflight', str(config)] if spec.get('resume') else []
            if spec.get('gyro_lidar_trial'):
                preflight_options.append('--gyro-lidar-test')
            if spec.get('otos_recovery_trial'):
                preflight_options.append('--otos-recovery-test')
            subprocess.run([sys.executable, '-B', str(ROOT/'tools/measurement/check_open_native_stationary.py'),
                            str(output/'preflight'), *preflight_options], cwd=ROOT, env=env, check=True)
        if not args.drive:
            return 0
        start = ('The shakedown begins if the physical enable is on.' if args.maintained_enable
                 else 'Release the physical start input, then press it once.')
        print(f'{start} Stationary localization qualifies the route before propulsion. Ctrl+C stops the foreground run.', flush=True)
    command = runtime_command(output, config, True, maintained_enable=args.maintained_enable,
                              lab_max_duty=args.lab_max_duty,
                              verify_speed=bool(config and spec.get('verify_speed')),
                              verification_duty=spec.get('verify_speed_duty', .66) if config else .66,
                              inward_route=bool(config and spec.get('inward_route')),
                              corner_radius=spec.get('corner_radius_m', .29) if config else args.corner_radius,
                              outline_commit=spec.get('outline_commit_m', 0.) if config else args.outline_commit,
                              trial_speed=spec.get('trial_speed_mps', 1.20) if config else 1.20,
                              exit_lead_ms=spec.get('exit_lead_ms', 0.) if config else 0.,
                              gyro_lidar_trial=bool(config and spec.get('gyro_lidar_trial')),
                              otos_recovery_trial=bool(config and spec.get('otos_recovery_trial')),
                              negative_trim_limit=spec.get('negative_trim_limit', .05) if config else .05,
                              corner_speed_tune=bool(config and spec.get('corner_speed_tune')),
                              open_release_profile=args.open_release_profile)
    with subprocess.Popen(command, cwd=ROOT, env=env, start_new_session=True) as process:
        try:
            process.wait()
        except KeyboardInterrupt:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(20.)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
    if args.official:
        return process.returncode
    report = audit(output, spec, runtime_status=process.returncode)
    print(json.dumps(report, indent=2), flush=True)
    return int(process.returncode != 0 or not report['complete'])


if __name__ == '__main__':
    raise SystemExit(main())
