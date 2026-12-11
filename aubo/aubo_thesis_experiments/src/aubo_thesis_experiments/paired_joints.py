"""Data conventions shared by the paired ROS experiment and the offline plot."""

import csv
import json
import math

JOINTS = ('shoulder_joint', 'upperArm_joint', 'foreArm_joint',
          'wrist1_joint', 'wrist2_joint', 'wrist3_joint')
METHODS = ('nsg', 'rrt_connect')
FIELDS = ('time_s', 'source_stamp_ns') + tuple(
    f'{joint}_{series}_rad' for series in ('desired', 'actual') for joint in JOINTS)


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def save_json(path, data):
    with path.open('x', encoding='utf-8') as output:
        json.dump(data, output, ensure_ascii=False, indent=2, allow_nan=False)
        output.write('\n')


def ordered(names, positions):
    if len(names) != len(positions) or len(set(names)) != len(names) or not set(JOINTS) <= set(names):
        raise ValueError('missing, duplicate or malformed AUBO joint values')
    values = dict(zip(names, positions))
    result = tuple(values[name] for name in JOINTS)
    if not all(math.isfinite(value) for value in result):
        raise ValueError('nonfinite joint value')
    return result


def duration_ns(duration):
    return duration['secs'] * 1000000000 + duration['nsecs']


def controller_payload(trajectory):
    """Compare trajectories independent of controller joint ordering."""
    names = trajectory['joint_names']
    if set(names) != set(JOINTS):
        raise ValueError('expected the six AUBO arm joints')
    return tuple(
        (duration_ns(point['time_from_start']),) +
        tuple(ordered(names, point[field]) if point[field] else ()
              for field in ('positions', 'velocities', 'accelerations', 'effort'))
        for point in trajectory['points']
    )


def export_feedback(records, expected, destination):
    records = list(records)
    goals = [row['message'] for row in records if row['kind'] == 'goal']
    if len(goals) != 1:
        raise ValueError(f'expected one controller goal, recorded {len(goals)}')
    goal = goals[0]
    goal_id = goal['goal_id']['id']
    command = goal['goal']['trajectory']
    if not goal_id or controller_payload(command) != controller_payload(expected):
        raise ValueError('the controller goal differs from the stored timed trajectory')
    results = [row['message'] for row in records if row['kind'] == 'result'
               and row['message']['status']['goal_id']['id'] == goal_id]
    samples = {}
    for row in records:
        msg = row['message']
        if row['kind'] != 'feedback' or msg['status']['goal_id']['id'] != goal_id:
            continue
        feedback = msg['feedback']
        names = feedback['joint_names']
        stamp = duration_ns(feedback['header']['stamp'])
        elapsed = duration_ns(feedback['actual']['time_from_start'])
        if stamp <= 0 or elapsed < 0:
            continue
        desired = ordered(names, feedback['desired']['positions'])
        actual = ordered(names, feedback['actual']['positions'])
        sample = (elapsed, desired, actual)
        if stamp in samples and samples[stamp] != sample:
            raise ValueError('conflicting controller samples at the same timestamp')
        samples[stamp] = sample
    if len(samples) < 2:
        raise ValueError('fewer than two valid samples for the controller goal')
    rows = [(elapsed / 1e9, stamp, *desired, *actual)
            for stamp, (elapsed, desired, actual) in sorted(samples.items())]
    deltas = [current[0] - previous[0] for previous, current in zip(rows, rows[1:])]
    if min(deltas) <= 0.0:
        raise ValueError('controller elapsed time is not strictly increasing')
    with destination.open('x', newline='', encoding='utf-8') as output:
        writer = csv.writer(output)
        writer.writerow(FIELDS)
        writer.writerows(rows)
    return {
        'goal_id': goal_id, 'samples': len(rows), 'first_s': rows[0][0], 'last_s': rows[-1][0],
        'max_gap_s': max(deltas), 'controller_results': results,
        'rmse_rad': {joint: math.sqrt(sum((row[i + 2] - row[i + 8]) ** 2 for row in rows) / len(rows))
                     for i, joint in enumerate(JOINTS)},
    }
