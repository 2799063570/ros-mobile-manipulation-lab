"""Data conventions shared by the paired ROS experiment and the offline plot."""

from contextlib import contextmanager
import copy
import csv
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from .plot_style import ALGORITHM_COLORS, DATA_LINE, REFERENCE_LINE

JOINTS = ('shoulder_joint', 'upperArm_joint', 'foreArm_joint',
          'wrist1_joint', 'wrist2_joint', 'wrist3_joint')
METHODS = ('nsg', 'rrt_connect')
PLOT_TYPES = {'trajectory': '关节轨迹', 'joint_error': '关节位置误差', 'tcp_error': '末端位置误差'}
PLOT_FILES = {'trajectory': 'joint_comparison', 'joint_error': 'joint_position_error', 'tcp_error': 'tcp_position_error'}
DEFAULT_PLOT_WIDTH_MM = 170
PLOT_WIDTH_RANGE_MM = (140, 190)
PLOT_MAX_HEIGHT_MM = 230
# Minimum and default height for each two-column layout.
PLOT_HEIGHTS_MM = {'trajectory': (90, 105), 'joint_error': (90, 105), 'tcp_error': (70, 82)}
TCP_ERROR_FIELDS = ('x_error_mm', 'y_error_mm', 'z_error_mm', 'position_error_mm')
DEFAULT_VELOCITY_SCALE = 0.5
DEFAULT_ACCELERATION_SCALE = 0.4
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


def motion_payload(trajectory):
    points = controller_payload(trajectory)
    if (len(points) < 2 or points[0][0] < 0
            or any(a[0] >= b[0] for a, b in zip(points, points[1:]))):
        raise ValueError('invalid trajectory waypoint times')
    if any(not p[1] or not p[2] or not p[3] or p[4] for p in points):
        raise ValueError('time scaling requires positions, velocities and accelerations without effort')
    if any(abs(value) >= 1e-8 for point in (points[0], points[-1])
           for field in point[2:4] for value in field):
        raise ValueError('time scaling requires rest at both endpoints')
    return points


def stretch_motion(trajectory, points, lead_ns, motion_ns):
    result = copy.deepcopy(trajectory)
    first_ns = points[0][0]
    old_motion_ns = points[-1][0] - first_ns
    rate = old_motion_ns / motion_ns
    for point, (time_ns, *_) in zip(result['points'], points):
        offset = ((time_ns - first_ns) * motion_ns + old_motion_ns // 2) // old_motion_ns
        secs, nsecs = divmod(lead_ns + offset, 1_000_000_000)
        point['time_from_start'] = dict(secs=secs, nsecs=nsecs)
        point['velocities'] = [v * rate for v in point['velocities']]
        point['accelerations'] = [a * rate**2 for a in point['accelerations']]
    return result


def execution_duration(policy, method):
    if policy['policy'] == 'common_duration':
        return policy['command_duration_s']
    if policy['policy'] == 'nsg_only_slowdown':
        return policy['method_duration_s'][method]
    raise ValueError('unknown saved execution timing policy')


def synchronize_joint_trajectories(trajectories, minimum_duration_s=0.):
    """Stretch both motions to a shared duration including the start transition."""
    if not math.isfinite(minimum_duration_s) or minimum_duration_s < 0:
        raise ValueError('minimum execution duration must be finite and nonnegative')
    payloads = {method: motion_payload(path) for method, path in trajectories.items()}
    lead_ns = max(500_000_000, *(points[0][0] for points in payloads.values()))
    original_motion_ns = max(points[-1][0] - points[0][0] for points in payloads.values())
    motion_ns = max(original_motion_ns, round(minimum_duration_s * 1e9) - lead_ns)
    aligned = {method: stretch_motion(path, payloads[method], lead_ns, motion_ns)
               for method, path in trajectories.items()}
    return aligned, (lead_ns + motion_ns) / 1e9


def quintic_spline(payload):
    """Return motion times (seconds) and coefficients in normalized segment time."""
    import numpy as np

    time = np.array([row[0] - payload[0][0] for row in payload], dtype=float) / 1e9
    dt = np.diff(time)[:, None]
    q, v, a = (np.array([row[i] for row in payload]) for i in (1, 2, 3))
    v0, v1 = v[:-1] * dt, v[1:] * dt
    a0, a1 = a[:-1] * dt**2, a[1:] * dt**2
    delta = np.diff(q, axis=0)
    return time, np.stack((q[:-1], v0, a0 / 2,
                           10 * delta - 6 * v0 - 4 * v1 + .5 * a1 - 1.5 * a0,
                           -15 * delta + 8 * v0 + 7 * v1 - a1 + 1.5 * a0,
                           6 * delta - 3 * v0 - 3 * v1 + .5 * (a1 - a0)), axis=1)


def sample_quintic(time, coefficients, samples):
    import numpy as np

    index = np.clip(np.searchsorted(time, samples, side='right') - 1, 0, len(time) - 2)
    dt = (time[index + 1] - time[index])[:, None]
    u = ((samples - time[index])[:, None] / dt).clip(0., 1.)
    q0, c1, c2, c3, c4, c5 = coefficients[index].transpose(1, 0, 2)
    q = q0 + u * (c1 + u * (c2 + u * (c3 + u * (c4 + u * c5))))
    v = (c1 + u * (2 * c2 + u * (3 * c3 + u * (4 * c4 + u * 5 * c5)))) / dt
    a = (2 * c2 + u * (6 * c3 + u * (12 * c4 + u * 20 * c5))) / dt**2
    return q, v, a


def spline_polyline_deviation_bound(payload):
    """Bound distance in joint space from each spline segment to its waypoint chord."""
    import numpy as np

    positions, velocities, accelerations = (np.asarray([row[field] for row in payload])
                                             for field in (1, 2, 3))
    dt = np.diff([row[0] for row in payload])[:, None] / 1e9
    start, end = positions[:-1], positions[1:]
    # The quintic lies in the convex hull of its Bézier control points. Distance
    # to a line segment is convex, so the four interior points bound deviation.
    v0, v1 = velocities[:-1] * dt, velocities[1:] * dt
    a0, a1 = accelerations[:-1] * dt**2, accelerations[1:] * dt**2
    offsets = np.stack((v0 / 5, 2 * v0 / 5 + a0 / 20,
                        end - start - 2 * v1 / 5 + a1 / 20, end - start - v1 / 5), axis=1)
    chord = end - start
    length_squared = np.sum(chord**2, axis=1)
    progress = np.einsum('ijk,ik->ij', offsets, chord) / np.where(length_squared > 0., length_squared, 1.)[:, None]
    nearest = progress.clip(0., 1.)[:, :, None] * chord[:, None, :]
    return float(np.max(np.linalg.norm(offsets - nearest, axis=2)))


def tracking_timing_candidates(trajectory, robot_description, velocity_limits, acceleration_limits):
    """Yield fixed-duration clocks ordered by the strength of time redistribution."""
    import numpy as np

    source = motion_payload(trajectory)
    time, coefficients = quintic_spline(source)
    duration = time[-1]
    tcp = tcp_forward_kinematics(robot_description)
    progress = (np.arange(1024) + .5) / 1024
    q, v, _ = sample_quintic(time, coefficients, progress * duration)
    tcp_speed = (tcp(q + .001 * v) - tcp(q - .001 * v)) / .002
    squared = np.stack((np.sum(v**2, axis=1) / len(JOINTS), np.sum(tcp_speed**2, axis=1) * 1e6))
    energy = np.mean(squared, axis=1)
    if np.max(energy) == 0:
        return
    speed = np.stack((np.max(np.abs(v), axis=1), np.sqrt(squared[1])))
    peak = np.max(speed, axis=1)
    # For a fixed duration and a small tracking delay, the integrated squared
    # error scales with squared speed. Normalize joint and TCP costs independently.
    normalized = squared / np.maximum(energy[:, None], 1e-12)
    density = np.sqrt(np.mean(normalized, axis=0))
    frequency = np.pi * np.arange(1, 13)
    modes = np.cos(progress[:, None] * frequency)
    # A smooth clock has analytic first and second derivatives and preserves
    # the old start and end times. Filter out rapid changes in time allocation.
    weights = 2 * np.mean(density[:, None] * modes, axis=0) / np.mean(density)
    weights *= np.exp(-.5 * (.035 * frequency)**2)
    deviation = modes @ weights
    bound = np.max(np.abs(deviation)) + np.dot(frequency, np.abs(weights)) / (2 * len(progress))
    if bound < 1e-6:
        return
    # Subdivide the original spline for composition with the new clock. Keep
    # every original knot and avoid adding knots extremely close to one.
    step = min(.2, duration / 120)
    subdivisions = [min(512, math.ceil(dt / step)) for dt in np.diff(time)]
    samples = np.concatenate([np.linspace(start, end, count, endpoint=False)
                              for start, end, count in zip(time, time[1:], subdivisions)] + [time[-1:]])
    q, v, a = sample_quintic(time, coefficients, samples)
    phases = samples[:, None] * frequency / duration
    midpoints = (samples[1:] + samples[:-1]) / 2
    midpoint_phases = midpoints[:, None] * frequency / duration
    path_reference, _, _ = sample_quintic(time, coefficients, midpoints)
    names = [JOINTS.index(name) for name in trajectory['joint_names']]
    q[0], q[-1] = source[0][1], source[-1][1]
    v[[0, -1]] = a[[0, -1]] = 0.
    initial_jerk = spline_jerk_rms(trajectory)
    # A rest-to-rest quintic already minimizes integrated squared jerk for a
    # straight move. Flattening its speed trades some jerk for smaller tracking
    # error. Keep a relative budget independent of the comparison trajectory.
    jerk_budget = 4. * initial_jerk
    for max_change in (.9, .8, .7, .65, .6, .55, .5, .4, .3, .2, .1):
        strength = max_change / max(bound, .4)
        sample_rate = 1. + strength * deviation
        energy_new = np.mean(squared / sample_rate, axis=1)
        if np.any(energy_new > energy * (1. + 1e-8)) or np.all(energy_new >= energy * .998):
            continue
        peak_new = np.max(speed / sample_rate, axis=1)
        if np.any(peak_new > peak * (1. + 1e-8)):
            continue
        change = strength * weights
        time_new = samples + duration * (np.sin(phases) @ (change / frequency))
        rate = 1. + np.cos(phases) @ change
        rate_derivative = -np.sin(phases) @ (change * frequency) / duration
        velocities = v / rate[:, None]
        accelerations = (a - velocities * rate_derivative[:, None]) / rate[:, None]**2
        timestamps = source[0][0] + np.rint(time_new * 1e9).astype(np.int64)
        timestamps[0], timestamps[-1] = source[0][0], source[-1][0]
        dt = np.diff(timestamps)[:, None] / 1e9
        if np.any(dt <= 1e-7):
            continue
        # Bernstein control points bound the full quintic's derivatives between
        # knots, so local compression respects the original request's scaling.
        v0, v1 = velocities[:-1], velocities[1:]
        a0, a1 = accelerations[:-1], accelerations[1:]
        controls = np.stack((v0, v0 + a0 * dt / 4,
                             5 * np.diff(q, axis=0) / dt - 2 * (v0 + v1) + (a1 - a0) * dt / 4,
                             v1 - a1 * dt / 4, v1), axis=1)
        if (np.any(np.abs(controls) > velocity_limits) or
                np.any(4 * np.abs(np.diff(controls, axis=1)) / dt[:, None] > acceleration_limits)):
            continue
        candidate = copy.deepcopy(trajectory)
        candidate['points'] = []
        for ns, positions, velocity, acceleration in zip(timestamps, q[:, names], velocities[:, names],
                                                          accelerations[:, names]):
            secs, nsecs = divmod(int(ns), 1_000_000_000)
            candidate['points'].append(dict(positions=positions.tolist(), velocities=velocity.tolist(),
                                            accelerations=acceleration.tolist(), effort=[],
                                            time_from_start=dict(secs=secs, nsecs=nsecs)))
        jerk = spline_jerk_rms(candidate)
        if jerk > jerk_budget:
            continue
        # Spend the extra jerk budget only when both the RMS and peak costs
        # show a material benefit in joint space or at the TCP.
        if jerk > 1.2 * initial_jerk and (np.all(energy_new >= energy * .98**2) or
                                         np.all(peak_new >= peak * .95)):
            continue
        mapped_midpoints = midpoints + duration * (np.sin(midpoint_phases) @ (change / frequency))
        mapped, _, _ = sample_quintic(*quintic_spline(motion_payload(candidate)), mapped_midpoints)
        path_deviation = float(np.max(np.abs(mapped - path_reference)))
        if path_deviation > 1e-5:
            continue
        yield candidate, dict(clock_strength=float(strength),
                              midpoint_deviation_max_rad=path_deviation,
                              joint_speed_rms_rad_s=[float(x) for x in np.sqrt([energy[0], energy_new[0]])],
                              tcp_speed_rms_mm_s=[float(x) for x in np.sqrt([energy[1], energy_new[1]])],
                              joint_speed_peak_rad_s=[float(peak[0]), float(peak_new[0])],
                              tcp_speed_peak_mm_s=[float(peak[1]), float(peak_new[1])],
                              joint_jerk_rms_budget_rad_s3=jerk_budget,
                              joint_jerk_rms_rad_s3=[initial_jerk, jerk])


def spline_jerk_rms(trajectory):
    """RMS across joints and time of the controller spline jerk between its knots."""
    import numpy as np

    payload = controller_payload(trajectory)
    if len(payload) < 2 or any(not row[2] or not row[3] for row in payload):
        raise ValueError('invalid quintic segment for jerk analysis')
    time, coefficients = quintic_spline(payload)
    dt = np.diff(time)[:, None]
    if np.any(dt <= 0.):
        raise ValueError('invalid quintic segment for jerk analysis')
    # Three-point Gauss–Legendre integrates the squared quadratic jerk exactly.
    offset = math.sqrt(3 / 5) / 2
    quadrature = ((.5 - offset, 5 / 18), (.5, 4 / 9), (.5 + offset, 5 / 18))
    c3, c4, c5 = coefficients[:, 3:].transpose(1, 0, 2)
    squared = sum(weight * (6 * c3 + 24 * c4 * u + 60 * c5 * u**2)**2 for u, weight in quadrature)
    integral = np.sum(squared / dt**5)
    return math.sqrt(integral / (len(JOINTS) * time[-1]))


def reverse_joint_trajectory(trajectory, measured_start):
    """Reverse the timed spline, with an audited transition from measured rest."""
    payload = controller_payload(trajectory)
    if (len(payload) < 2 or payload[0][0] < 0
            or any(a[0] >= b[0] for a, b in zip(payload, payload[1:]))):
        raise ValueError('invalid forward trajectory times')
    if any(not row[2] or not row[3] or row[4] for row in payload):
        raise ValueError('return requires positions, velocities and accelerations without effort')
    if any(abs(value) >= 1e-8 for row in (payload[0], payload[-1])
           for field in row[2:4] for value in field):
        raise ValueError('return requires a trajectory that begins and ends at rest')

    reversed_path = copy.deepcopy(trajectory)
    reversed_path['header']['stamp'] = {'secs': 0, 'nsecs': 0}
    reversed_path['joint_names'] = list(JOINTS)
    points = []
    transition_ns = 500_000_000
    final_time = payload[-1][0]
    for time_ns, positions, velocity, acceleration, _ in reversed(payload):
        secs, nsecs = divmod(transition_ns + final_time - time_ns, 1_000_000_000)
        points.append(dict(positions=positions, velocities=[-v for v in velocity],
                           accelerations=acceleration, effort=[], time_from_start=dict(secs=secs, nsecs=nsecs)))
    points.insert(0, dict(positions=ordered(JOINTS, measured_start), velocities=[0.] * len(JOINTS),
                          accelerations=[0.] * len(JOINTS), effort=[], time_from_start=dict(secs=0, nsecs=0)))
    reversed_path['points'] = points
    return reversed_path


def last_return_source(pair):
    """Find the latest completed forward run that has no successful return."""
    completed = []
    for method in METHODS:
        for path in (pair / method / 'executions').glob('*/execution_status.json'):
            status = read_json(path)
            if status.get('success'):
                completed.append((status['started_wall'], method, path.parent.name))
    if not completed:
        return None
    _, method, run_id = max(completed)
    for path in (pair / method / 'returns').glob('*/execution_status.json'):
        status = read_json(path)
        if status.get('success') and status.get('forward_run_id') == run_id:
            return None
    return method, run_id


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


def pair_folders(directory):
    if (directory / 'pair.json').is_file():
        return [directory]
    pairs = [manifest.parent for manifest in directory.glob('*/pair.json') if manifest.is_file()]
    if not pairs:
        raise ValueError('请选择配对数据文件夹，或包含配对记录的导出目录')
    return sorted(pairs, key=lambda pair: pair.stat().st_mtime_ns, reverse=True)


def available_runs(pair):
    if not (pair / 'pair.json').is_file():
        raise ValueError('请选择包含 pair.json 的配对数据文件夹')
    methods = {}
    for method in METHODS:
        candidates = []
        for path in (pair / method / 'executions').glob('*/execution_status.json'):
            try:
                status = read_json(path)
                if not status.get('success') or not status.get('feedback_covers_motion'):
                    continue
                if not (path.parent / 'feedback.csv').is_file():
                    continue
                duration = float(status['command_duration_s'])
                if not math.isfinite(duration) or duration <= 0:
                    continue
                candidates.append((float(status['started_wall']), path.parent.name, duration))
            except (OSError, ValueError, KeyError, TypeError):
                continue
        methods[method] = [(run, duration) for _, run, duration in sorted(candidates, reverse=True)]
    if not any(methods.values()):
        raise ValueError('该配对目录没有反馈完整的正向执行记录')
    return methods


def load_run(pair, method, run_id):
    if not run_id or run_id in ('.', '..') or Path(run_id).name != run_id or '\\' in run_id:
        raise ValueError('each run ID must be one directory name')
    run = pair / method / 'executions' / run_id
    status = read_json(run / 'execution_status.json')
    if not status['success']:
        raise ValueError(f'{method}/{run_id}: the selected execution did not complete')
    if not status.get('feedback_covers_motion'):
        raise ValueError(f'{method}/{run_id}: feedback is missing near the beginning or end of the move')
    with (run / 'feedback.csv').open(newline='', encoding='utf-8') as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != list(FIELDS):
            raise ValueError(f'{method}/{run_id}: unexpected feedback schema')
        rows = [{key: float(row[key]) for key in FIELDS if key != 'source_stamp_ns'} for row in reader]
    if len(rows) < 2 or len(rows) != status['samples']:
        raise ValueError(f'{method}/{run_id}: missing feedback samples')
    if not all(math.isfinite(value) for row in rows for value in row.values()):
        raise ValueError(f'{method}/{run_id}: nonfinite feedback values')
    times = [row['time_s'] for row in rows]
    if times[0] < 0 or any(a >= b for a, b in zip(times, times[1:])):
        raise ValueError(f'{method}/{run_id}: invalid elapsed times')
    return rows


def joint_tracking_metrics(rows, joint):
    errors = [row[f'{joint}_actual_rad'] - row[f'{joint}_desired_rad'] for row in rows]
    return math.sqrt(sum(error**2 for error in errors) / len(errors)), max(map(abs, errors))


def tcp_forward_kinematics(robot_description):
    """Build a vectorized base_link-to-tcp_link position function in metres."""
    import numpy as np

    try:
        robot = ET.fromstring(robot_description)
    except (ET.ParseError, TypeError) as exc:
        raise ValueError('保存的机器人模型无效，无法计算末端位置误差。') from exc
    parents = {joint.find('child').get('link'): joint for joint in robot.findall('joint')}
    chain = []
    link = 'tcp_link'
    seen = set()
    while link != 'base_link':
        if link not in parents or link in seen:
            raise ValueError('保存的机器人模型没有从 base_link 到 tcp_link 的有效运动链。')
        seen.add(link)
        joint = parents[link]
        chain.append(joint)
        link = joint.find('parent').get('link')
    if ({joint.get('name') for joint in chain if joint.get('type') != 'fixed'} != set(JOINTS)
            or any(joint.get('type') not in ('fixed', 'revolute', 'continuous') for joint in chain)):
        raise ValueError('末端运动链与记录的六轴反馈不匹配。')

    def vector(element, attribute, default='0 0 0'):
        values = np.array([float(value) for value in (element.get(attribute, default) if element is not None
                                                     else default).split()])
        if values.shape != (3,) or not np.isfinite(values).all():
            raise ValueError('保存的机器人运动链包含无效坐标。')
        return values

    def rotation(axis, angles):
        x, y, z = axis
        skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        sin = np.sin(angles)[..., None, None]
        cos = np.cos(angles)[..., None, None]
        return cos * np.eye(3) + (1. - cos) * np.outer(axis, axis) + sin * skew

    transforms = []
    axes = np.eye(3)
    for joint in reversed(chain):
        origin = joint.find('origin')
        roll, pitch, yaw = vector(origin, 'rpy')
        orientation = rotation(axes[2], yaw) @ rotation(axes[1], pitch) @ rotation(axes[0], roll)
        index, axis = None, None
        if joint.get('type') != 'fixed':
            index = JOINTS.index(joint.get('name'))
            axis = vector(joint.find('axis'), 'xyz', '1 0 0')
            norm = np.linalg.norm(axis)
            if not norm:
                raise ValueError('保存的机器人模型包含无效关节轴。')
            axis /= norm
        transforms.append((vector(origin, 'xyz'), orientation, index, axis))

    def position_at(q):
        orientation = np.broadcast_to(np.eye(3), (*q.shape[:-1], 3, 3))
        position = np.zeros((*q.shape[:-1], 3))
        for xyz, rpy, index, axis in transforms:
            position += orientation @ xyz
            orientation = orientation @ rpy
            if index is not None:
                orientation = orientation @ rotation(axis, q[..., index])
        return position

    return position_at


def tcp_position_errors(data, robot_description):
    """Compute actual minus desired tcp_link position in base_link, in mm."""
    import numpy as np

    position_at = tcp_forward_kinematics(robot_description)
    errors = {}
    for method, rows in data.items():
        # Actual and desired joint samples share the recorded controller timestamp.
        q = np.array([[[row[f'{joint}_{series}_rad'] for joint in JOINTS] for series in ('actual', 'desired')]
                      for row in rows])
        position = position_at(q)
        delta = (position[:, 0] - position[:, 1]) * 1000.
        norm = np.linalg.norm(delta, axis=1)
        errors[method] = [dict(zip(('time_s', *TCP_ERROR_FIELDS), (row['time_s'], *offset, magnitude)))
                          for row, offset, magnitude in zip(rows, delta, norm)]
    return errors


def trajectory_metrics(pair, method, run_id, rows):
    """Describe the selected recording and its matched controller command."""
    root = pair / method
    run = root / 'executions' / run_id
    execution = read_json(run / 'execution_status.json')
    planning_path = root / 'planning_status.json'
    planning = read_json(planning_path) if planning_path.is_file() else {}
    errors = [joint_tracking_metrics(rows, joint) for joint in JOINTS]
    result = {
        'command_duration_s': execution['command_duration_s'],
        'planned_joint_length_rad': planning.get('planned_joint_length_rad'),
        'timed_joint_length_rad': None,
        'command_jerk_rms_rad_s3': None,
        'planning_wall_s': planning.get('client_wall_s'),
        'tracking_rmse_rad': math.sqrt(sum(rms**2 for rms, _ in errors) / len(JOINTS)),
        'tracking_peak_abs_rad': max(peak for _, peak in errors),
        'final_error_max_rad': execution.get('final_error_max_rad'),
        'samples': len(rows),
    }
    log = run / 'controller.jsonl'
    trajectory = None
    if log.is_file():
        with log.open(encoding='utf-8') as stream:
            for line in stream:
                row = json.loads(line)
                if row['kind'] == 'goal' and row['message']['goal_id']['id'] == execution.get('goal_id'):
                    trajectory = row['message']['goal']['trajectory']
                    break
    elif (root / 'timing.json').is_file():
        candidate = read_json(root / 'timing.json')['trajectory']['joint_trajectory']
        points = candidate['points']
        if points and abs(duration_ns(points[-1]['time_from_start']) / 1e9 - execution['command_duration_s']) < 1e-9:
            trajectory = candidate
    if trajectory is not None:
        positions = [point[1] for point in controller_payload(trajectory)]
        result['timed_joint_length_rad'] = sum(math.dist(a, b) for a, b in zip(positions, positions[1:]))
        result['command_jerk_rms_rad_s3'] = spline_jerk_rms(trajectory)
    return result


def split_gaps(rows):
    segments = [[]]
    for row in rows:
        last = segments[-1]
        if last and row['time_s'] - last[-1]['time_s'] > 0.25:
            segments.append([])
        segments[-1].append(row)
    return segments


def plot_size_mm(kind, width_mm=DEFAULT_PLOT_WIDTH_MM, height_mm=None):
    if kind not in PLOT_TYPES:
        raise ValueError(f'Unknown trajectory plot type: {kind}')
    min_width, max_width = PLOT_WIDTH_RANGE_MM
    min_height, default_height = PLOT_HEIGHTS_MM[kind]
    height_mm = default_height if height_mm is None else height_mm
    if not min_width <= width_mm <= max_width:
        raise ValueError(f'Plot width must be between {min_width} and {max_width} mm')
    if not min_height <= height_mm <= PLOT_MAX_HEIGHT_MM:
        raise ValueError(f'Plot height must be between {min_height} and {PLOT_MAX_HEIGHT_MM} mm')
    return width_mm, height_mm


@contextmanager
def joint_figure(data, language='auto', kind='trajectory', *, width_mm=DEFAULT_PLOT_WIDTH_MM, height_mm=None):
    width_mm, height_mm = plot_size_mm(kind, width_mm, height_mm)
    import matplotlib as mpl
    from matplotlib import font_manager
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.lines import Line2D
    from matplotlib.ticker import MaxNLocator

    available = {font.name for font in font_manager.fontManager.ttflist}
    # Older Matplotlib versions expose the first face of a CJK font collection.
    chinese_fonts = ('SimSun', '宋体', 'Songti SC', 'Noto Serif CJK SC', 'Source Han Serif SC', 'Noto Serif CJK JP')
    latin_fonts = ('Times New Roman', 'Liberation Serif', 'STIXGeneral')
    chinese_font = next((name for name in chinese_fonts if name in available), None)
    latin_font = next((name for name in latin_fonts if name in available), 'DejaVu Serif')
    chinese = language == 'zh' or (language == 'auto' and chinese_font is not None)
    if chinese and not chinese_font:
        raise ValueError('Install a Song-style font such as Noto Serif CJK, or select --language en')
    label_font = chinese_font if chinese else latin_font
    titles = (('肩关节', '上臂关节', '前臂关节', '腕关节一', '腕关节二', '腕关节三') if chinese
              else ('Shoulder', 'Upper arm', 'Forearm', 'Wrist 1', 'Wrist 2', 'Wrist 3'))
    quantities = ('期望角', '实测角') if chinese else ('Desired', 'Measured')
    axis_title = '执行时间（秒）' if chinese else 'Execution time (s)'
    names = {'nsg': 'NSG-RRT-Connect', 'rrt_connect': 'RRT-Connect'}
    styles = (REFERENCE_LINE, DATA_LINE) if kind == 'trajectory' else (DATA_LINE,)
    settings = {'font.family': latin_font, 'font.size': 9, 'axes.spines.top': False,
                'axes.spines.right': False, 'axes.linewidth': 0.6,
                'pdf.fonttype': 42, 'pdf.use14corefonts': False, 'mathtext.fontset': 'stix', 'savefig.bbox': None}
    with mpl.rc_context(settings):
        tcp = kind == 'tcp_error'
        series = JOINTS
        ylabel = 'Δq (rad)' if kind == 'joint_error' else 'rad'
        if tcp:
            series = TCP_ERROR_FIELDS
            ylabel = 'Δp (mm)'
            titles = (('基座 X 方向', '基座 Y 方向', '基座 Z 方向', '三维误差范数') if chinese
                      else ('Base X', 'Base Y', 'Base Z', '3D error norm'))
        fig = Figure(figsize=(width_mm / 25.4, height_mm / 25.4))
        FigureCanvasAgg(fig)
        rows = 2 if tcp else 3
        axes = fig.subplots(rows, 2, sharex=True)
        # Use millimetres for margins and gutters so changing the sheet size keeps text clear.
        left, right, bottom, top = 17, 3, 12, 14.5
        column_gap, row_gap = 18, 10
        axis_width = (width_mm - left - right - column_gap) / 2
        axis_height = (height_mm - bottom - top - (rows - 1) * row_gap) / rows
        fig.subplots_adjust(left=left / width_mm, right=1 - right / width_mm,
                            bottom=bottom / height_mm, top=1 - top / height_mm,
                            wspace=column_gap / axis_width, hspace=row_gap / axis_height)
        center = (width_mm + left - right) / (2 * width_mm)
        handles = [Line2D([], [], color=ALGORITHM_COLORS[method], linewidth=1.4, label=names[method])
                   for method in METHODS if method in data]
        if kind == 'trajectory':
            handles.extend(Line2D([], [], color='#333333', linestyle=style, linewidth=1.15, label=quantity)
                           for style, quantity in zip(styles, quantities))
        legend = fig.legend(handles=handles, loc='upper center', bbox_to_anchor=(center, 1 - 1 / height_mm),
                            ncol=len(handles), frameon=False, handlelength=2.2, columnspacing=1.5)
        if kind == 'trajectory':
            for text in legend.get_texts()[-len(quantities):]:
                text.set_fontfamily(label_font)
        x_max = max(rows[-1]['time_s'] for rows in data.values())
        for index, (axis, field, title) in enumerate(zip(axes.flat, series, titles)):
            for method in METHODS:
                if method not in data:
                    continue
                for segment in split_gaps(data[method]):
                    times = [row['time_s'] for row in segment]
                    if kind == 'trajectory':
                        curves = [[row[f'{field}_{quantity}_rad'] for row in segment]
                                  for quantity in ('desired', 'actual')]
                    elif tcp:
                        curves = [[row[field] for row in segment]]
                    else:
                        curves = [[row[f'{field}_actual_rad'] - row[f'{field}_desired_rad'] for row in segment]]
                    for values, style in zip(curves, styles):
                        axis.plot(times, values,
                                  color=ALGORITHM_COLORS[method], linestyle=style, linewidth=1.15,
                                  marker='.' if len(segment) == 1 else None, markersize=2)
            if kind != 'trajectory':
                axis.axhline(0., color='#75808b', linestyle=REFERENCE_LINE, linewidth=.8, zorder=1)
            if field == 'position_error_mm':
                axis.set_ylim(bottom=0.)
            axis.set_title(title, fontfamily=label_font, fontsize=10.5, pad=5)
            axis.text(0.0, 1.05, f'({chr(ord("a") + index)})', transform=axis.transAxes, va='bottom')
            axis.set_ylabel(r'$\Vert\Delta p\Vert$ (mm)' if field == 'position_error_mm' else ylabel, labelpad=3)
            axis.set_xlim(0, x_max * 1.015)
            axis.xaxis.set_major_locator(MaxNLocator(nbins=5))
            axis.yaxis.set_major_locator(MaxNLocator(nbins=4, min_n_ticks=3))
            axis.ticklabel_format(axis='y', useOffset=False, style='plain')
            axis.grid(color='#e1e6eb', linewidth=0.55)
            axis.set_axisbelow(True)
            axis.tick_params(labelsize=9, length=2.5, width=0.6)
        fig.text(center, 2 / height_mm, axis_title, ha='center', va='bottom',
                 fontfamily=label_font, fontsize=10.5)
        try:
            yield fig
        finally:
            fig.clear()


def save_figures(data, output, language, kind='trajectory', *, width_mm=DEFAULT_PLOT_WIDTH_MM, height_mm=None):
    with joint_figure(data, language, kind, width_mm=width_mm, height_mm=height_mm) as figure:
        for fmt, options in (('pdf', {}), ('png', {'dpi': 600}), ('tiff', {'dpi': 600})):
            if fmt in figure.canvas.get_supported_filetypes():
                figure.savefig(output / f'{PLOT_FILES[kind]}.{fmt}', format=fmt, **options)
