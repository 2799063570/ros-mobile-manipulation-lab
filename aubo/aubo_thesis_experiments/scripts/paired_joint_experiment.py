#!/usr/bin/env python3
"""Capture endpoints, plan a pair without motion, or execute one saved path."""

import argparse
import copy
import csv
import hashlib
import json
import math
import shutil
import threading
import time
from pathlib import Path
from tempfile import TemporaryDirectory

import actionlib
import genpy
import rospy
from actionlib_msgs.msg import GoalStatus
from control_msgs.msg import (FollowJointTrajectoryActionFeedback, FollowJointTrajectoryActionGoal,
                              FollowJointTrajectoryActionResult, FollowJointTrajectoryResult)
from moveit_msgs.msg import (Constraints, ExecuteTrajectoryAction, ExecuteTrajectoryGoal,
                             JointConstraint, MotionPlanRequest, MoveItErrorCodes, PlanningScene,
                             RobotTrajectory)
from sensor_msgs.msg import JointState
from nsg_rrt_minimal.srv import ValidateTrajectory

from aubo_thesis_experiments.paired_joints import (
    DEFAULT_ACCELERATION_SCALE, DEFAULT_VELOCITY_SCALE, JOINTS, METHODS,
    controller_payload, duration_ns, execution_duration, export_feedback, last_return_source, motion_payload,
    ordered, read_json, reverse_joint_trajectory, save_json, spline_polyline_deviation_bound,
    synchronize_joint_trajectories, tracking_timing_candidates,
)
from aubo_thesis_experiments.ros_codec import to_dict
from aubo_thesis_experiments.srv import PlanOnScene, RetimeOnScene, SnapshotScene

PREFIX = '/thesis_experiment/'
CONTROLLER = '/aubo_i5/aubo_i5_controller/follow_joint_trajectory'
ENDPOINT_TOLERANCE_RAD = 0.001
RESET_TOLERANCE_RAD = 0.005
MAX_RETIMED_PATH_DEVIATION_RAD = 0.02


def service(name, service_type):
    rospy.wait_for_service(PREFIX + name, timeout=10)
    return rospy.ServiceProxy(PREFIX + name, service_type)


def ros_message(message_type, data):
    message = message_type()
    genpy.message.fill_message_args(message, [data])
    return message


def distance(first, second):
    return max(abs(a - b) for a, b in zip(first, second))


def stationary_state(topic):
    samples = []
    lock = threading.Lock()

    def receive(msg):
        try:
            positions = ordered(msg.name, msg.position)
        except ValueError:
            return
        if msg.header.stamp.is_zero():
            return
        with lock:
            samples.append((time.monotonic(), msg, positions))

    subscriber = rospy.Subscriber(topic, JointState, receive, queue_size=20)
    try:
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and not rospy.is_shutdown():
            time.sleep(0.05)
            now = time.monotonic()
            with lock:
                window = [(msg, q) for receipt, msg, q in samples if now - receipt <= 0.5]
            if len(window) < 3:
                continue
            first, last = window[0][0], window[-1][0]
            age = (rospy.Time.now() - last.header.stamp).to_sec()
            if not 0 <= age <= 0.25 or (last.header.stamp - first.header.stamp).to_sec() < 0.25:
                continue
            q = window[-1][1]
            if all(distance(sample, q) <= 0.001 for _, sample in window):
                return last, q
    finally:
        subscriber.unregister()
    raise RuntimeError(f'no fresh stationary six-axis feedback on {topic}')


def snapshot():
    result = service('snapshot_scene', SnapshotScene)(10000)
    if not result.success or result.scene.is_diff:
        raise RuntimeError(f'could not capture a complete planning scene: {result.reason}')
    return result


def scene_geometry(scene):
    def without_header_time(value):
        if isinstance(value, list):
            return [without_header_time(item) for item in value]
        if isinstance(value, dict):
            return {key: without_header_time(item) for key, item in value.items()
                    if key not in ('stamp', 'seq')}
        return value

    return without_header_time({
        'world': scene['world'],
        'attached': scene['robot_state']['attached_collision_objects'],
        'transforms': scene['fixed_frame_transforms'],
        'allowed_collisions': scene['allowed_collision_matrix'],
        'padding': scene['link_padding'],
        'scale': scene['link_scale'],
    })


def set_start(request, state, q):
    request.start_state = copy.deepcopy(state)
    joint_state = request.start_state.joint_state
    ordered(joint_state.name, joint_state.position)
    replacements = dict(zip(JOINTS, q))
    joint_state.position = [replacements.get(name, value)
                            for name, value in zip(joint_state.name, joint_state.position)]
    joint_state.header.stamp = rospy.Time(0)
    joint_state.velocity = []
    joint_state.effort = []
    request.start_state.is_diff = False


def capture(args):
    msg, q = stationary_state(args.joint_states)
    save_json(args.output, {'joint_names': JOINTS, 'positions_rad': q,
                            'source_topic': args.joint_states, 'joint_state': to_dict(msg)})
    print(list(q))


def endpoint(path):
    data = read_json(path)
    return ordered(data['joint_names'], data['positions_rad'])


def check_endpoints(trajectory, start, goal, tolerance=ENDPOINT_TOLERANCE_RAD):
    if trajectory.multi_dof_joint_trajectory.points:
        raise ValueError('unexpected multi-DOF trajectory')
    joints = trajectory.joint_trajectory
    if set(joints.joint_names) != set(JOINTS) or len(joints.points) < 2:
        raise ValueError('expected a six-axis path with at least two points')
    first = ordered(joints.joint_names, joints.points[0].positions)
    last = ordered(joints.joint_names, joints.points[-1].positions)
    if max(distance(first, start), distance(last, goal)) > tolerance + 1e-9:
        raise ValueError('planner changed the common start or goal beyond tolerance')


def pin_endpoints(trajectory, start, goal):
    path = copy.deepcopy(trajectory)
    joints = path.joint_trajectory
    for point, target in ((joints.points[0], start), (joints.points[-1], goal)):
        by_name = dict(zip(JOINTS, target))
        point.positions = [by_name[name] for name in joints.joint_names]
    return path


def native_timed_path(trajectory):
    path = copy.deepcopy(trajectory)
    points = path.joint_trajectory.points
    for endpoint_point in (points[0], points[-1]):
        for field in (endpoint_point.velocities, endpoint_point.accelerations):
            if len(field) != len(JOINTS) or any(not math.isfinite(v) or abs(v) > 1e-8 for v in field):
                raise ValueError('native NSG trajectory must begin and end at rest')
    # Preserve the backend's certified quintic segments and allow a short
    # controller start transition from measured feedback after manual reset.
    lead = max(rospy.Duration(0), rospy.Duration(.2) - points[0].time_from_start)
    for point in points:
        point.time_from_start += lead
    return path


def path_csv(path, trajectory):
    joints = trajectory.joint_trajectory
    positions = [ordered(joints.joint_names, point.positions) for point in joints.points]
    with path.open('x', newline='', encoding='utf-8') as output:
        writer = csv.writer(output)
        writer.writerow(('waypoint', 'time_from_start_s', *[name + '_rad' for name in JOINTS]))
        for index, (point, q) in enumerate(zip(joints.points, positions)):
            writer.writerow((index, point.time_from_start.to_sec(), *q))
    return sum(math.dist(first, second) for first, second in zip(positions, positions[1:]))


def robot_config():
    return {name: rospy.get_param('/' + name) for name in
            ('robot_description', 'robot_description_semantic', 'robot_description_planning', 'ruckig')}


def joint_goal(target):
    return [Constraints(joint_constraints=[
        JointConstraint(joint_name=name, position=angle, tolerance_above=ENDPOINT_TOLERANCE_RAD,
                        tolerance_below=ENDPOINT_TOLERANCE_RAD, weight=1)
        for name, angle in zip(JOINTS, target)])]


def dynamics_audit(request, scene, trajectory):
    audit_scene = copy.deepcopy(scene)
    audit_scene.robot_state = request.start_state
    audit_path = copy.deepcopy(trajectory)
    joints = audit_path.joint_trajectory
    by_name = {name: index for index, name in enumerate(joints.joint_names)}
    for point in joints.points:
        for field in ('positions', 'velocities', 'accelerations'):
            values = getattr(point, field)
            setattr(point, field, [values[by_name[name]] for name in JOINTS])
    joints.joint_names = list(JOINTS)
    if joints.points[0].time_from_start > rospy.Duration(0):
        start = copy.deepcopy(joints.points[0])
        state = request.start_state.joint_state
        start.positions = ordered(state.name, state.position)
        start.velocities = start.accelerations = [0.] * len(JOINTS)
        start.time_from_start = rospy.Duration(0)
        joints.points.insert(0, start)
    rospy.wait_for_service('/nsg/validate_trajectory', timeout=10)
    return rospy.ServiceProxy('/nsg/validate_trajectory', ValidateTrajectory)(
        False, audit_scene, request.group_name, audit_path, 0.02, RESET_TOLERANCE_RAD)


def common_timing(request, scene, candidates, minimum_duration_s):
    joints = {method: data['trajectory']['joint_trajectory'] for method, data in candidates.items()}
    aligned, duration = synchronize_joint_trajectories(joints, minimum_duration_s)
    results = {}
    for method, reference in candidates.items():
        data = copy.deepcopy(reference['trajectory'])
        data['joint_trajectory'] = aligned[method]
        results[method] = audit_timing(method, request, scene, data)
    return results, duration


def audit_timing(method, request, scene, data):
    trajectory = ros_message(RobotTrajectory, data)
    collision = service('retime_on_scene', RetimeOnScene)(request, scene, trajectory, True)
    if not collision.success:
        raise RuntimeError(f'{method}: {collision.reason}')
    dynamics = dynamics_audit(request, scene, trajectory)
    if not dynamics.valid:
        raise RuntimeError(f'{method}: {dynamics.reason}')
    return dict(to_dict(collision), trajectory=data, dynamics_check=to_dict(dynamics))


def continuous_nsg_timing(request, scene, candidates, minimum_duration_s):
    """Try moving through native NSG knots before aligning the pair's clocks."""
    base = candidates['nsg']['trajectory']
    source = motion_payload(base['joint_trajectory'])
    rrt = motion_payload(candidates['rrt_connect']['trajectory']['joint_trajectory'])
    duration_ns_before = source[-1][0] - source[0][0]
    lead_ns = max(500_000_000, source[0][0], rrt[0][0])
    if (duration_ns_before <= max(rrt[-1][0] - rrt[0][0], round(minimum_duration_s * 1e9) - lead_ns) or
            not any(all(abs(value) <= 1e-8 for field in point[2:4] for value in field)
                    for point in source[1:-1])):
        return candidates, None

    started = time.monotonic()
    outcome = {'applied': False, 'original_command_s': source[-1][0] / 1e9}
    try:
        retime = service('retime_on_scene', RetimeOnScene)
        response = retime(request, scene, ros_message(RobotTrajectory, base), False)
        if not response.success:
            raise RuntimeError(response.reason)
        data = to_dict(response)
        timed = motion_payload(data['trajectory']['joint_trajectory'])
        if [point[1] for point in timed] != [point[1] for point in source]:
            raise ValueError('continuous timing changed the NSG waypoints')
        deviation = spline_polyline_deviation_bound(timed)
        if deviation > MAX_RETIMED_PATH_DEVIATION_RAD:
            raise ValueError(f'continuous spline may deviate by {deviation:.4f} rad')
        new_lead_ns = max(500_000_000, timed[0][0], rrt[0][0])
        if new_lead_ns + timed[-1][0] - timed[0][0] >= lead_ns + duration_ns_before:
            raise ValueError('continuous timing did not shorten the trajectory')
        outcome.update(applied=True, retimed_command_s=timed[-1][0] / 1e9,
                       polyline_deviation_bound_rad=deviation)
        return dict(candidates, nsg=data), outcome
    except (ValueError, RuntimeError, rospy.ROSException, rospy.ServiceException) as error:
        outcome['reason'] = str(error)
        return candidates, outcome
    finally:
        outcome['wall_s'] = time.monotonic() - started


def optimize_nsg_timing(aligned, request, scene, config):
    trajectory = aligned['nsg']['trajectory']
    limits = config['robot_description_planning'].get('joint_limits', {})
    outcome = {'applied': False, 'reason': 'no candidate improved speed cost within the timing constraints'}
    try:
        velocity = [limits[name]['max_velocity'] * request.max_velocity_scaling_factor for name in JOINTS]
        acceleration = [limits[name]['max_acceleration'] * request.max_acceleration_scaling_factor for name in JOINTS]
        if not all(math.isfinite(limit) and limit > 0 for limit in velocity + acceleration):
            raise ValueError('missing positive finite joint velocity/acceleration limits')
        for joints, metrics in tracking_timing_candidates(
                trajectory['joint_trajectory'], config['robot_description'], velocity, acceleration):
            updated = dict(trajectory, joint_trajectory=joints)
            try:
                audited = audit_timing('nsg', request, scene, updated)
            except RuntimeError as error:
                outcome['reason'] = str(error)
                continue
            return dict(aligned, nsg=audited), dict(metrics, applied=True)
    except (KeyError, ValueError, TypeError) as error:
        outcome['reason'] = str(error)
    return aligned, outcome


def write_pair_timing(root, statuses, candidates, request, scene, synchronize, config, minimum_duration_s=0.,
                      *, shorten=False, previous_continuous=None):
    if synchronize:
        originals = candidates
        try:
            if set(candidates) != set(METHODS):
                raise RuntimeError('common timing requires two valid trajectories')
            timed, continuous = candidates, previous_continuous
            if shorten and statuses['nsg'].get('timing_policy') == 'native_nsg' and not (
                    continuous and continuous['applied']):
                timed, continuous = continuous_nsg_timing(request, scene, candidates, minimum_duration_s)
            started = time.monotonic()
            try:
                aligned, duration = common_timing(request, scene, timed, minimum_duration_s)
            except (ValueError, RuntimeError) as error:
                if timed is candidates:
                    raise
                continuous.update(applied=False, reason=str(error))
                timed = candidates
                aligned, duration = common_timing(request, scene, timed, minimum_duration_s)
            common_wall_s = time.monotonic() - started
            if timed is not candidates:
                save_json(root / 'nsg' / 'native_timing.json', candidates['nsg'])
            originals = timed
            started = time.monotonic()
            aligned, tracking = optimize_nsg_timing(aligned, request, scene, config)
            tracking['wall_s'] = time.monotonic() - started
            policy = {'policy': 'common_duration', 'command_duration_s': duration,
                      'minimum_duration_s': minimum_duration_s, 'nsg_tracking_timing': tracking}
            if continuous is not None:
                policy['nsg_continuous_timing'] = continuous
            save_json(root / 'execution_timing.json', policy)
            for method in METHODS:
                statuses[method]['common_timing_and_audit_wall_s'] = common_wall_s
            candidates = aligned
        except (ValueError, RuntimeError, rospy.ROSException, rospy.ServiceException) as error:
            candidates = {}
            for status in statuses.values():
                status['ready'] = False
                status.setdefault('error', str(error))
        for method, original in originals.items():
            save_json(root / method / 'original_timing.json', original)
    for method, status in statuses.items():
        directory = root / method
        if method in candidates:
            timing = candidates[method]
            save_json(directory / 'timing.json', timing)
            trajectory = ros_message(RobotTrajectory, timing['trajectory'])
            status['timed_joint_length_rad'] = path_csv(directory / 'timed_waypoints.csv', trajectory)
            status['command_duration_s'] = trajectory.joint_trajectory.points[-1].time_from_start.to_sec()
        save_json(directory / 'planning_status.json', status)
    ready = {method: state['ready'] for method, state in statuses.items()}
    save_json(root / 'planning_status.json', ready)
    return all(ready.values())


def plan(args):
    start, goal = endpoint(args.start), endpoint(args.goal)
    if distance(start, goal) <= ENDPOINT_TOLERANCE_RAD:
        raise ValueError('start and goal must be distinct')
    if not all(math.isfinite(value) and 0 < value <= 1 for value in (args.velocity, args.acceleration)):
        raise ValueError('velocity and acceleration scaling must lie in (0, 1]')
    if not math.isfinite(args.planning_time) or args.planning_time <= 0:
        raise ValueError('planning time must be positive and finite')
    frozen = snapshot()
    if args.obstacles:
        from aubo_thesis_experiments.box_scene import verify_boxes
        verify_boxes(frozen.scene.world.collision_objects, read_json(args.obstacles), frozen.frame_id)
    request = MotionPlanRequest(group_name='aubo_i5', num_planning_attempts=1,
                                allowed_planning_time=args.planning_time,
                                max_velocity_scaling_factor=args.velocity,
                                max_acceleration_scaling_factor=args.acceleration)
    set_start(request, frozen.scene.robot_state, start)
    request.goal_constraints = joint_goal(goal)
    args.output.mkdir(parents=True, exist_ok=False)
    order = list(METHODS if args.first == METHODS[0] else reversed(METHODS))
    config = robot_config()
    save_json(args.output / 'pair.json', {
        'schema_version': 1, 'pair_id': args.output.name, 'joint_names': JOINTS, 'order': order,
        'start_rad': start, 'goal_rad': goal, 'request': to_dict(request),
        'start_capture': read_json(args.start), 'goal_capture': read_json(args.goal),
        'frame': frozen.frame_id, 'use_sim_time': rospy.get_param('/use_sim_time', False),
        'robot_config': config,
        'planning_config': rospy.get_param('/paired_planning'),
        'nsg_backend': 'native_moveit' if args.native_nsg else 'compute_neural_path',
        'nsg_native_config': rospy.get_param('/nsg_moveit_backend', None) if args.native_nsg else None,
        'nsg_metadata': rospy.get_param('/compute_neural_path/metadata', None),
        'endpoint_tolerance_rad': ENDPOINT_TOLERANCE_RAD, 'reset_tolerance_rad': RESET_TOLERANCE_RAD,
    })
    save_json(args.output / 'scene.json', to_dict(frozen.scene))
    save_json(args.output / 'obstacles.json', list(frozen.obs_flattened))
    if args.obstacles:
        save_json(args.output / 'experiment_boxes.json', read_json(args.obstacles))
    statuses, candidates = {}, {}
    for method in order:
        output = args.output / method
        output.mkdir()
        specific = copy.deepcopy(request)
        specific.planner_id = {'nsg': 'NSG-RRT-Connect', 'rrt_connect': 'RRTConnect'}[method]
        name = {'nsg': 'nsg_native_on_scene' if args.native_nsg else 'nsg_on_scene',
                'rrt_connect': 'rrt_on_scene'}[method]
        status = {'ready': False}
        try:
            planner = service(name, PlanOnScene)
            begin = time.monotonic()
            response = planner(specific, frozen.scene, frozen.frame_id, frozen.obs_flattened).motion_plan_response
            status.update(client_wall_s=time.monotonic() - begin, planner_time_s=response.planning_time,
                          error_code=response.error_code.val)
            save_json(output / 'plan.json', to_dict(response))
            if response.error_code.val != MoveItErrorCodes.SUCCESS:
                raise RuntimeError(f'planner returned MoveIt error {response.error_code.val}')
            check_endpoints(response.trajectory, start, goal)
            status['planned_joint_length_rad'] = path_csv(output / 'planned_waypoints.csv', response.trajectory)
            native_timing = method == 'nsg' and args.native_nsg
            candidate = (native_timed_path(response.trajectory) if native_timing
                         else pin_endpoints(response.trajectory, start, goal))
            status['timing_policy'] = 'native_nsg' if native_timing else 'moveit_adapters'
            retime = service('retime_on_scene', RetimeOnScene)
            begin = time.monotonic()
            retimed = retime(request, frozen.scene, candidate, native_timing)
            if native_timing:
                retimed.trajectory = candidate
            status['timing_and_audit_wall_s'] = time.monotonic() - begin
            if not retimed.success:
                save_json(output / 'timing.json', to_dict(retimed))
                raise RuntimeError(retimed.reason)
            tolerance = ENDPOINT_TOLERANCE_RAD if native_timing else 0.0
            check_endpoints(retimed.trajectory, start, goal, tolerance=tolerance)
            payload = controller_payload(to_dict(retimed.trajectory.joint_trajectory))
            if payload[0][0] < 0 or any(a[0] >= b[0] for a, b in zip(payload, payload[1:])):
                raise RuntimeError('invalid controller waypoint times')
            candidates[method] = to_dict(retimed)
            status['ready'] = True
        except (ValueError, RuntimeError, rospy.ROSException, rospy.ServiceException) as error:
            status['error'] = str(error)
        statuses[method] = status
    ready = write_pair_timing(args.output, statuses, candidates, request, frozen.scene, args.common_duration, config,
                             shorten=True)
    return 0 if ready else 2


def synchronize(args):
    pair = read_json(args.pair / 'pair.json')
    if pair['robot_config'] != robot_config():
        raise RuntimeError('robot model or dynamics limits changed since paired planning')
    if not math.isfinite(args.minimum_duration) or args.minimum_duration < 0:
        raise ValueError('minimum execution duration must be finite and nonnegative')
    timing_policy = args.pair / 'execution_timing.json'
    previous = read_json(timing_policy) if timing_policy.is_file() else None
    previous_duration = max(execution_duration(previous, method) for method in METHODS) if previous else 0.
    minimum_duration = args.minimum_duration if args.shorten else max(args.minimum_duration, previous_duration)
    continuous = previous.get('nsg_continuous_timing') if previous else None
    ready = read_json(args.pair / 'planning_status.json')
    candidates, statuses = {}, {}
    for method in METHODS:
        source = args.pair / method
        if not ready.get(method):
            raise RuntimeError(f'{method}: a valid timed trajectory is required')
        original = source / 'original_timing.json'
        timing = original if original.is_file() else source / 'timing.json'
        candidates[method] = read_json(timing)
        statuses[method] = read_json(source / 'planning_status.json')
    request = ros_message(MotionPlanRequest, pair['request'])
    scene = ros_message(PlanningScene, read_json(args.pair / 'scene.json'))
    if args.output.exists():
        raise FileExistsError(args.output)
    with TemporaryDirectory(prefix='.synchronize-', dir=args.output.parent) as directory:
        target = Path(directory) / args.output.name
        target.mkdir()
        pair.update(pair_id=args.output.name, source_pair_id=pair['pair_id'])
        save_json(target / 'pair.json', pair)
        for name in ('scene.json', 'obstacles.json', 'experiment_boxes.json'):
            path = args.pair / name
            if path.is_file():
                shutil.copy2(path, target / name)
        for method in METHODS:
            (target / method).mkdir()
            for name in ('plan.json', 'planned_waypoints.csv'):
                shutil.copy2(args.pair / method / name, target / method / name)
        if continuous and continuous['applied']:
            shutil.copy2(args.pair / 'nsg' / 'native_timing.json', target / 'nsg' / 'native_timing.json')
        if not write_pair_timing(target, statuses, candidates, request, scene,
                                 True, pair['robot_config'], minimum_duration, shorten=args.shorten,
                                 previous_continuous=continuous):
            raise RuntimeError(' / '.join(f'{name}: {status["error"]}' for name, status in statuses.items()
                                          if not status['ready']))
        target.rename(args.output)
    return 0


class ControllerLog:
    def __init__(self, namespace, output):
        self.lock = threading.Lock()
        self.output = output
        self.armed = False
        self.subscriptions = [
            rospy.Subscriber(namespace + '/' + kind, message, self.receive, callback_args=kind, queue_size=500)
            for kind, message in (('goal', FollowJointTrajectoryActionGoal),
                                  ('feedback', FollowJointTrajectoryActionFeedback),
                                  ('result', FollowJointTrajectoryActionResult))
        ]

    def receive(self, msg, kind):
        with self.lock:
            if self.armed:
                self.output.write(json.dumps({'kind': kind, 'message': to_dict(msg)}) + '\n')
                self.output.flush()

    def arm(self):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            if all(item.get_num_connections() for item in self.subscriptions):
                with self.lock:
                    self.armed = True
                return
            time.sleep(0.05)
        raise RuntimeError('controller goal, feedback or result topic is disconnected')

    def close(self):
        with self.lock:
            self.armed = False
        for item in self.subscriptions:
            item.unregister()


def execute(args):
    if rospy.get_param('/use_sim_time', False):
        raise RuntimeError('the real-workcell execution entry requires wall-clock ROS time')
    pair = read_json(args.pair / 'pair.json')
    ready = read_json(args.pair / 'planning_status.json')
    returning = args.return_from is not None
    required = (args.method,) if args.allow_unpaired or returning else METHODS
    if pair['use_sim_time'] or not all(ready.get(method) for method in required):
        raise RuntimeError('the requested real-workcell candidates must pass planning and timing')
    if robot_config() != pair['robot_config']:
        raise RuntimeError('robot model or dynamics limits changed since paired planning')
    timing_bytes = (args.pair / args.method / 'timing.json').read_bytes()
    timing_sha256 = hashlib.sha256(timing_bytes).hexdigest()
    if args.preview_sha256 and timing_sha256 != args.preview_sha256:
        raise RuntimeError('trajectory changed after preview, reload and preview again')
    timed = json.loads(timing_bytes)
    trajectory = ros_message(RobotTrajectory, timed['trajectory'])
    timing_policy = args.pair / 'execution_timing.json'
    audited_timing = timing_policy.is_file()
    native_timing = args.method == 'nsg' and pair.get('nsg_backend') == 'native_moveit'
    tolerance = ENDPOINT_TOLERANCE_RAD if native_timing else 0.0
    check_endpoints(trajectory, pair['start_rad'], pair['goal_rad'], tolerance=tolerance)
    if audited_timing:
        policy = read_json(timing_policy)
        end_time = trajectory.joint_trajectory.points[-1].time_from_start.to_sec()
        if abs(end_time - execution_duration(policy, args.method)) > 1e-9:
            raise RuntimeError('trajectory does not match the audited execution duration')
    planned_scene = read_json(args.pair / 'scene.json')
    request = ros_message(MotionPlanRequest, pair['request'])
    start, goal = pair['start_rad'], pair['goal_rad']
    if returning:
        if last_return_source(args.pair) != (args.method, args.return_from):
            raise RuntimeError('return requires the latest successful forward run with no successful return')
        start = ordered(trajectory.joint_trajectory.joint_names, trajectory.joint_trajectory.points[-1].positions)
        goal = pair['start_rad']
        request.goal_constraints = joint_goal(goal)
    output = args.pair / args.method / ('returns' if returning else 'executions') / args.run_id
    output.mkdir(parents=True, exist_ok=False)
    status = {'success': False, 'controller': args.controller, 'started_wall': time.time(),
              'stage': 'preflight', 'goal_sent': False, 'timing_sha256': timing_sha256}
    if returning:
        status['forward_run_id'] = args.return_from
    try:
        current = snapshot()
        if scene_geometry(to_dict(current.scene)) != scene_geometry(planned_scene):
            raise RuntimeError('live collision scene changed since paired planning')
        before, q = stationary_state(args.joint_states)
        if distance(q, start) > RESET_TOLERANCE_RAD:
            raise RuntimeError('arm is outside the forward endpoint tolerance' if returning
                               else 'arm is outside the paired start tolerance; reset on site')
        if returning:
            reversed_path = reverse_joint_trajectory(timed['trajectory']['joint_trajectory'], q)
            trajectory.joint_trajectory = ros_message(type(trajectory.joint_trajectory), reversed_path)
        expected = to_dict(trajectory.joint_trajectory)
        set_start(request, current.scene.robot_state, q)
        checked = service('retime_on_scene', RetimeOnScene)(request, current.scene, trajectory, True)
        review = {'scene': to_dict(current.scene), 'joint_state': to_dict(before),
                  'request': to_dict(request), 'check': to_dict(checked)}
        if returning:
            save_json(output / 'return_trajectory.json', to_dict(trajectory))
        if (returning or audited_timing) and checked.success:
            audit = dynamics_audit(request, current.scene, trajectory)
            review['dynamics_check'] = to_dict(audit)
        save_json(output / 'execution_check.json', review)
        if not checked.success:
            raise RuntimeError(checked.reason)
        if (returning or audited_timing) and not audit.valid:
            raise RuntimeError(audit.reason)
        client = actionlib.SimpleActionClient(args.execute_action, ExecuteTrajectoryAction)
        if not client.wait_for_server(rospy.Duration(5)):
            raise RuntimeError('MoveIt ExecuteTrajectory action is unavailable')
        raw_path = output / 'controller.jsonl'
        with raw_path.open('x', encoding='utf-8') as raw:
            recorder = ControllerLog(args.controller, raw)
            sent = False
            acknowledged = False
            try:
                recorder.arm()
                _, q_now = stationary_state(args.joint_states)
                if distance(q_now, q) > 0.001 or distance(q_now, start) > RESET_TOLERANCE_RAD:
                    raise RuntimeError('arm moved after trajectory review')
                fresh = snapshot()
                if scene_geometry(to_dict(fresh.scene)) != scene_geometry(to_dict(current.scene)):
                    raise RuntimeError('live collision scene changed after trajectory review')
                if rospy.get_param('/move_group/trajectory_execution/execution_velocity_scaling', 1.0) != 1.0:
                    raise RuntimeError('MoveIt execution velocity scaling must be 1.0 for an exact replay')
                duration = trajectory.joint_trajectory.points[-1].time_from_start.to_sec()
                sent = True
                status['stage'] = 'send_goal'
                client.send_goal(ExecuteTrajectoryGoal(trajectory=trajectory))
                status.update(stage='await_result', goal_sent=True)
                acknowledged = client.wait_for_result(rospy.Duration(duration * 2 + 10))
                if not acknowledged:
                    raise RuntimeError('MoveIt trajectory execution timed out')
                result = client.get_result()
                status['moveit_action_state'] = client.get_state()
                status['moveit_result'] = to_dict(result)
                time.sleep(0.3)
            finally:
                try:
                    if sent and not acknowledged:
                        client.cancel_goal()
                        status['cancel_requested'] = True
                        status['cancel_result_received'] = client.wait_for_result(rospy.Duration(2))
                finally:
                    recorder.close()
        status['stage'] = 'feedback_export'
        with raw_path.open(encoding='utf-8') as stream:
            feedback = export_feedback((json.loads(line) for line in stream),
                                       expected, output / 'feedback.csv')
        status.update(feedback)
        status['command_duration_s'] = duration
        status['feedback_covers_motion'] = feedback['first_s'] <= 0.25 and feedback['last_s'] >= duration - 0.25
        results = feedback['controller_results']
        status['stage'] = 'verify_result'
        if (status['moveit_action_state'] != GoalStatus.SUCCEEDED or result is None or
                result.error_code.val != MoveItErrorCodes.SUCCESS or len(results) != 1 or
                results[0]['status']['status'] != GoalStatus.SUCCEEDED or
                results[0]['result']['error_code'] != FollowJointTrajectoryResult.SUCCESSFUL):
            raise RuntimeError('MoveIt and the matched controller goal did not both report success')
        status['stage'] = 'final_state'
        after, end = stationary_state(args.joint_states)
        status['final_joint_state'] = to_dict(after)
        status['final_error_max_rad'] = distance(end, goal)
        if returning and status['final_error_max_rad'] > RESET_TOLERANCE_RAD:
            raise RuntimeError('return finished outside the paired start tolerance')
        status.update(success=True, stage='completed')
    except KeyboardInterrupt:
        status['error'] = 'operator interrupted the execution command'
        return 130
    except (ValueError, RuntimeError, rospy.ROSException, rospy.ServiceException) as error:
        status['error'] = str(error)
        rospy.logerr('%s', error)
    finally:
        status['ended_wall'] = time.time()
        save_json(output / 'execution_status.json', status)
    return 0 if status['success'] else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    capture_parser = commands.add_parser('capture', help='record a stationary pose without commanding motion')
    capture_parser.add_argument('--joint-states', default='/joint_states')
    capture_parser.add_argument('--output', type=Path, required=True)
    plan_parser = commands.add_parser('plan', help='freeze the scene and plan both paths without motion')
    plan_parser.add_argument('--start', type=Path, required=True)
    plan_parser.add_argument('--goal', type=Path, required=True)
    plan_parser.add_argument('--output', type=Path, required=True)
    plan_parser.add_argument('--velocity', type=float, default=DEFAULT_VELOCITY_SCALE)
    plan_parser.add_argument('--acceleration', type=float, default=DEFAULT_ACCELERATION_SCALE)
    plan_parser.add_argument('--planning-time', type=float, default=5)
    plan_parser.add_argument('--first', choices=METHODS, default=METHODS[0])
    plan_parser.add_argument('--native-nsg', action='store_true')
    plan_parser.add_argument('--common-duration', action='store_true', help='Use the same audited command duration for both paths')
    plan_parser.add_argument('--obstacles', type=Path, help='Expected experiment boxes from the workbench')
    sync_parser = commands.add_parser('synchronize', help='Create a new pair with matched execution times without planning or moving')
    sync_parser.add_argument('pair', type=Path)
    sync_parser.add_argument('--output', type=Path, required=True)
    sync_parser.add_argument('--minimum-duration', type=float, default=0.,
                             help='Minimum common command duration in seconds')
    sync_parser.add_argument('--shorten', action='store_true',
                             help='Recompute the shortest audited common time without the previous duration floor')
    execute_parser = commands.add_parser('execute', help='request real motion for one saved candidate')
    execute_parser.add_argument('pair', type=Path)
    execute_parser.add_argument('method', choices=METHODS)
    execute_parser.add_argument('--run-id', required=True)
    execute_parser.add_argument('--preview-sha256', help='require the exact timing file previewed in RViz')
    execute_parser.add_argument('--joint-states', default='/joint_states')
    execute_parser.add_argument('--controller', default=CONTROLLER)
    execute_parser.add_argument('--execute-action', default='/execute_trajectory')
    execute_parser.add_argument('--allow-unpaired', action='store_true', help='Execute a ready path if the other planner failed')
    execute_parser.add_argument('--return-from', help='Reverse the latest successful forward run back to the paired start')
    args = parser.parse_args(rospy.myargv()[1:])
    if args.command == 'execute':
        for flag, run_id in (('--run-id', args.run_id), ('--return-from', args.return_from)):
            if run_id is not None and (not run_id or run_id in ('.', '..') or
                                       Path(run_id).name != run_id or '\\' in run_id):
                parser.error(flag + ' must be one directory name')
    rospy.init_node('paired_joint_experiment', anonymous=True, disable_signals=args.command == 'execute')
    try:
        return {'capture': capture, 'plan': plan, 'synchronize': synchronize, 'execute': execute}[args.command](args) or 0
    except (OSError, ValueError, RuntimeError, rospy.ROSException, rospy.ServiceException) as error:
        parser.exit(2, f'{error}\n')


if __name__ == '__main__':
    raise SystemExit(main())
