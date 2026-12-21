#!/usr/bin/env python3
"""Passive ROS logger: never publishes motion commands or calls start services."""
import csv
import hashlib
import json
import math
import os
import platform
import subprocess
import threading
import time
from collections import deque
from pathlib import Path
import rospy
from dynamic_reconfigure.msg import Config
from diagnostic_msgs.msg import DiagnosticArray
from rosgraph_msgs.msg import Log
from std_msgs.msg import String
from control_msgs.msg import (FollowJointTrajectoryActionFeedback, FollowJointTrajectoryActionGoal,
                              FollowJointTrajectoryActionResult)
from moveit_msgs.msg import DisplayTrajectory
from aubo_sorting_core.msg import ExperimentAudit
from aubo_perception.msg import DetectedObjectArray
from sensor_msgs.msg import CameraInfo
from aubo_thesis_experiments.ros_codec import to_dict

def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1024*1024), b''):
            h.update(chunk)
    return h.hexdigest()

class Recorder:
    FLOW_FIELDS = frozenset((
        'controller_connected', 'feedback_source', 'feedback_sample_age_ms',
        'feedback_age_max_ms', 'feedback_timeout_ms', 'jtc_adaptive_queue',
        'feedback_ignored_push_samples_total', 'send_max_ms', 'diagnosis_max_ms',
        'feedback_timeout_latched', 'feedback_query_failures_total', 'feedback_query_max_ms',
        'tcp_info_valid', 'tcp_connections', 'tcp_retransmissions_window', 'tcp_max_rtt_ms',
        'queue_oldest_command_age_ms', 'queue_current_points', 'mac_current_points',
        'mac_data_interrupt_warning_samples', 'stream_fault_latched', 'send_failures',
        'diagnosis_failures', 'controller_loop_period_max_ms'))
    ONLINE_FIELDS = ('detection_model', 'planning_pipeline', 'planner_id',
                     'velocity_scaling', 'acceleration_scaling')

    def __init__(self):
        configured_output = rospy.get_param('~output_dir')
        # Launchers for formal experiments rely on the original full stream.
        mode = rospy.get_param('~record_mode', 'full')
        if mode not in ('compact', 'full'):
            raise ValueError('record_mode must be compact or full')
        manifest = {'schema_version':1, 'record_mode':mode, 'started_wall':time.time(), 'python':platform.python_version(),
                    'metadata':rospy.get_param('~metadata', {}),
                    'task_parameters':rospy.get_param('/color_sorting_task', {}),
                    'use_sim_time':rospy.get_param('/use_sim_time', False),
                    'sha256':{}, 'git':{}}
        # A blank run ID in the real-cell launch means roslaunch generated it
        # on the task. Never read the clock a second time in this process.
        metadata = manifest['metadata']
        if metadata.get('run_id') == '':
            run_id = manifest['task_parameters'].get('experiment_run_id')
            if not run_id:
                raise ValueError('Missing generated experiment_run_id')
            metadata['run_id'] = run_id
            rospy.set_param('~metadata/run_id', run_id)
        if configured_output:
            output = Path(configured_output).expanduser()
        elif metadata.get('run_id'):
            output = Path.home()/'aubo_experiments'/'sorting'/metadata['run_id']/'jsonl'
        else:
            raise ValueError('Missing output directory and run ID')
        design = rospy.get_param('~chapter5_design', '')
        trial_id = rospy.get_param('~trial_id', '')
        if design or trial_id:
            from aubo_thesis_experiments.chapter5 import read_trial
            trial = read_trial(Path(design), trial_id)
            if trial['condition'] != manifest['metadata'].get('condition'):
                raise ValueError('Recorder condition differs from task sheet: ' + trial_id)
            manifest['planned_trial'] = trial
            manifest['sha256'][design] = sha256_file(design)
        # Exclusive creation prevents accidental mixing with an earlier batch.
        try:
            output.mkdir(parents=True, exist_ok=False)
        except FileExistsError:
            rospy.logfatal(
                '实验记录路径已存在，已停止记录以保护原数据 (run_id=%s, 路径=%s)。'
                '请指定新的 output_dir，或在实机分拣时省略 run_id 和 output_dir 自动生成新目录。',
                metadata.get('run_id', ''), output)
            raise
        if not configured_output:
            # RQt follows this parameter to open the current run.
            rospy.set_param('~output_dir', str(output))
        self.lock, self.output = threading.Lock(), output
        self.file = (output/'events.jsonl').open('x', encoding='utf-8')
        self.trajectory_file = self.audit_file = self.queue_file = None
        if mode == 'full':
            self.trajectory_file = (output/'trajectories.jsonl').open('x', encoding='utf-8')
            self.audit_file = (output/'audits.jsonl').open('x', encoding='utf-8')
            self.queue_file = (output/'queue_snapshots.jsonl').open('x', encoding='utf-8')
            for key in ('robot_description','robot_description_semantic','robot_description_planning'):
                value = rospy.get_param('/'+key, None)
                (output/(key+'.json')).write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')
        files = list(rospy.get_param('~hash_files', []))
        if manifest['metadata'].get('yolo11n_model_path'):
            files.append(manifest['metadata']['yolo11n_model_path'])
        for path in files:
            manifest['sha256'][path] = sha256_file(os.path.expanduser(path))
        for repo in rospy.get_param('~repositories', []):
            revision = subprocess.check_output(['git','-C',repo,'rev-parse','HEAD'], universal_newlines=True).strip()
            dirty = subprocess.check_output(['git','-C',repo,'status','--porcelain','--untracked-files=no'], universal_newlines=True).strip()
            manifest['git'][repo] = {'revision':revision, 'tracked_changes':dirty}
        (output/'manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding='utf-8')
        self.camera_saved = False
        self.flow_history = deque(maxlen=5)
        self.monitor_motion = rospy.get_param('~monitor_motion', False)
        self.full_feedback = mode == 'full'
        self.tracking = {}
        self.recent_goals = {}
        self.pending_rejections = deque(maxlen=3)
        self.hardware_fault_saved = False
        self.age_warning = False
        feedback_topic = rospy.get_param('~feedback_topic','/aubo_i5/aubo_i5_controller/follow_joint_trajectory/feedback')
        self.subscribers = [
            rospy.Subscriber('/sorting/experiment_events', String, self.event, queue_size=200),
            rospy.Subscriber(rospy.get_param('~result_topic', feedback_topic.rsplit('/',1)[0]+'/result'),
                             FollowJointTrajectoryActionResult, self.controller_result, queue_size=20),
            rospy.Subscriber(rospy.get_param('~camera_info_topic','/workspace_camera/color/camera_info'), CameraInfo, self.camera_info, queue_size=1)]
        flow_topic = rospy.get_param('~flow_diagnostics_topic', '')
        if flow_topic:
            self.subscribers.append(rospy.Subscriber(flow_topic, DiagnosticArray, self.flow_diagnostics, queue_size=5))
        if self.monitor_motion:
            self.subscribers.append(rospy.Subscriber(feedback_topic.rsplit('/',1)[0]+'/goal',
                FollowJointTrajectoryActionGoal, self.controller_goal, queue_size=3))
            # The driver can shut down before an action result is published.
            self.subscribers.append(rospy.Subscriber('/rosout', Log, self.hardware_log, queue_size=100))
        if self.full_feedback or self.monitor_motion:
            self.subscribers.append(rospy.Subscriber(feedback_topic, FollowJointTrajectoryActionFeedback,
                                                     self.feedback, queue_size=200))
        if mode == 'full':
            self.subscribers.extend([
                rospy.Subscriber('/sorting/experiment_trajectory', DisplayTrajectory, self.trajectory, queue_size=20),
                rospy.Subscriber('/sorting/experiment_audit', ExperimentAudit, self.audit, queue_size=5),
                rospy.Subscriber('/sorting/target_cache', String, self.queue_snapshot, queue_size=50),
                rospy.Subscriber(rospy.get_param('~detections_topic','/sorting/detections'), DetectedObjectArray, self.detections, queue_size=20)])
        self.config_file = None
        self.last_config = None
        if rospy.get_param('~record_online_parameters', False):
            self.config_file = (output/'algorithm_history.csv').open('x', newline='', encoding='utf-8')
            self.config_csv = csv.writer(self.config_file)
            self.config_csv.writerow(('received_wall', *self.ONLINE_FIELDS))
            self.config_file.flush()
            self.subscribers.append(rospy.Subscriber('/color_sorting_task/parameter_updates',
                                                     Config, self.configuration, queue_size=20))
        rospy.on_shutdown(self.close)
        rospy.loginfo('Passive experiment recording (%s) to %s', mode, output)

    def configuration(self, msg):
        # Use server-confirmed settings, not the editable values in the panel.
        params = {p.name: p.value for p in msg.strs + msg.doubles}
        values = tuple(params.get(key) for key in self.ONLINE_FIELDS)
        with self.lock:
            if self.config_file.closed or values == self.last_config:
                return
            self.config_csv.writerow((time.time(), *values))
            self.config_file.flush()
            self.last_config = values

    def write(self, record, target=None):
        record['received_wall'] = time.time()
        with self.lock:
            f = target or self.file
            if not f.closed:
                f.write(json.dumps(record, ensure_ascii=False, allow_nan=False, separators=(',', ':'))+'\n')
                f.flush()

    def event(self, msg):
        try:
            record = json.loads(msg.data)
            if not isinstance(record, dict):
                raise ValueError('experiment event must be a JSON object')
            self.write(record)
        except (ValueError, TypeError) as error: rospy.logerr('Invalid experiment event: %s', error)

    def trajectory(self, msg):
        self.write({'kind':'planned_trajectory', 'ros_stamp':rospy.Time.now().to_sec(),
                    'message':to_dict(msg)}, self.trajectory_file)

    def queue_snapshot(self, msg):
        receipt = rospy.Time.now().to_sec()
        try:
            snapshot = json.loads(msg.data)
            if not isinstance(snapshot, dict):
                raise ValueError('queue snapshot must be a JSON object')
            if snapshot.get('schema_version') == 2 and isinstance(snapshot.get('targets'), dict):
                self.write({'kind': 'queue_snapshot', 'ros_stamp': receipt,
                            'snapshot': snapshot}, self.queue_file)
        except (ValueError, TypeError) as error:
            rospy.logwarn_throttle(5, 'Invalid queue snapshot: %s', error)

    def detections(self, msg):
        self.write({'kind':'detections', 'source_stamp':msg.header.stamp.to_sec(),
                    'observation_valid':msg.observation_valid, 'frame_id':msg.header.frame_id,
                    'objects':[{'class_name':o.class_name or o.color, 'confidence':o.confidence,
                                'xyz':[o.pose.position.x,o.pose.position.y,o.pose.position.z],
                                'yaw_rad':o.grasp_angle, 'width_m':o.grasp_width,
                                'depth_valid':o.depth_valid, 'geometry_valid':o.grasp_geometry_valid} for o in msg.objects]})

    def audit(self, msg):
        record = to_dict(msg); record['kind'] = 'trajectory_audit'
        self.write(record, self.audit_file)

    def feedback(self, msg):
        has_error = len(msg.feedback.joint_names) == len(msg.feedback.error.positions)
        if self.monitor_motion and has_error and msg.feedback.joint_names:
            self.track_error(msg)
        if not self.full_feedback:
            return
        self.write({'kind':'joint_feedback' if has_error else 'joint_feedback_sample','goal_id':msg.status.goal_id.id,
                    'source_stamp':msg.feedback.header.stamp.to_sec(),
                    'desired_positions':list(msg.feedback.desired.positions),
                    'actual_positions':list(msg.feedback.actual.positions),
                    'actual_velocities':list(msg.feedback.actual.velocities),
                    'joint_names':list(msg.feedback.joint_names),'error_positions':list(msg.feedback.error.positions)})

    def track_error(self, msg):
        goal = msg.status.goal_id.id
        errors = msg.feedback.error.positions
        if not goal or not all(map(math.isfinite, errors)):
            return
        axis = max(range(len(errors)), key=lambda i: abs(errors[i]))
        error = abs(errors[axis])
        joint = msg.feedback.joint_names[axis]
        with self.lock:
            # Bound incomplete goals, including late feedback after an action result.
            if goal not in self.tracking and len(self.tracking) >= 4:
                del self.tracking[next(iter(self.tracking))]
            entry = self.tracking.setdefault(goal, {'samples': 0})
            entry['samples'] += 1
            previous = entry.get('peak_abs_rad', -1)
            if error > previous:
                entry.update(peak_abs_rad=error, joint=joint, stamp=msg.feedback.header.stamp.to_sec())
                velocities = msg.feedback.desired.velocities
                entry['desired_rad_s'] = (velocities[axis] if len(velocities) == len(errors)
                                          and math.isfinite(velocities[axis]) else None)
                # The diagnostic window and the action are asynchronous.
                # Preserve the timestamp, and never attach a stale window.
                entry.pop('nearby_flow', None)
                if self.flow_history:
                    flow = self.flow_history[-1]
                    if 0 <= entry['stamp'] - flow['source_stamp'] <= 0.5:
                        entry['nearby_flow'] = {k: flow[k] for k in (
                            'source_stamp', 'jtc_adaptive_queue', 'feedback_source',
                            'feedback_age_max_ms', 'feedback_query_max_ms', 'queue_oldest_command_age_ms',
                            'mac_current_points', 'tcp_retransmissions_window') if k in flow}
        # Advisory only. Do not change trajectory timing or controller tolerances.
        if previous < 0.12 <= error:
            rospy.logwarn('关节跟踪误差预警 %s %.4f rad，当前动作结束后请暂停分拣并检查反馈和积压', joint, error)

    def hardware_log(self, msg):
        if msg.name != '/aubo_i5/aubo_hw_node' or msg.level < Log.ERROR:
            return
        with self.lock:
            if self.hardware_fault_saved:
                return
            self.hardware_fault_saved = True
            samples = list(self.flow_history)
            tracking = {goal: dict(values) for goal, values in self.tracking.items()}
        cause = 'hardware_error'
        if '有效关节反馈年龄' in msg.msg:
            cause = 'feedback_timeout'
        elif 'path error' in msg.msg or '轨迹执行失败 (-4)' in msg.msg:
            cause = 'path_tolerance'
        self.write({'kind':'hardware_fault', 'cause':cause, 'message':msg.msg[:1024],
                    'source_stamp':msg.header.stamp.to_sec(), 'recent_flow_diagnostics':samples,
                    'recent_tracking':tracking})

    def flow_diagnostics(self, msg):
        for status in msg.status:
            if status.name != 'Aubo hardware motion flow':
                continue
            sample = {kv.key: kv.value for kv in status.values if kv.key in self.FLOW_FIELDS}
            sample.update(source_stamp=msg.header.stamp.to_sec(), level=status.level)
            with self.lock:
                self.flow_history.append(sample)
            if self.monitor_motion:
                try:
                    age = float(sample.get('feedback_age_max_ms', sample.get('feedback_sample_age_ms', '-1')))
                    limit = float(sample['feedback_timeout_ms'])
                except (KeyError, ValueError):
                    continue
                if 0 < limit and age >= 0.75 * limit and not self.age_warning:
                    self.age_warning = True
                    rospy.logwarn_throttle(5, '关节反馈延迟预警 %.1f / %.1f ms，请暂停分拣检查反馈链路', age, limit)
                elif 0 <= age < 0.5 * limit:
                    self.age_warning = False

    def controller_goal(self, msg):
        # A rejection can arrive before the goal on the other TCP connection.
        key = msg.goal_id.id
        if not key:
            return
        with self.lock:
            if key not in self.pending_rejections:
                self.recent_goals[key] = msg.goal.trajectory
                if len(self.recent_goals) > 3:
                    self.recent_goals.pop(next(iter(self.recent_goals)))
                return
            self.pending_rejections.remove(key)
        self.write_rejected_path(key, msg.goal.trajectory)

    def write_rejected_path(self, key, path):
        try:
            self.write({'kind': 'controller_rejected_trajectory', 'goal_id': key,
                        'trajectory': to_dict(path)})
        except ValueError as exc:
            self.write({'kind': 'controller_rejected_trajectory', 'goal_id': key,
                        'serialization_error': str(exc)})

    def controller_result(self, msg):
        result = {'kind':'controller_result','source_stamp':msg.header.stamp.to_sec(),
                  'goal_id':msg.status.goal_id.id,'action_status':msg.status.status,
                  'error_code':msg.result.error_code,'error_string':msg.result.error_string}
        with self.lock:
            tracking = self.tracking.pop(result['goal_id'], None)
            path = self.recent_goals.pop(result['goal_id'], None)
            rejected = msg.status.status == msg.status.REJECTED
            if rejected and path is None and self.monitor_motion and result['goal_id']:
                self.pending_rejections.append(result['goal_id'])
        if tracking:
            result['sampled_tracking'] = tracking
        if msg.result.error_code != 0 or msg.status.status in (msg.status.ABORTED, msg.status.REJECTED):
            with self.lock:
                samples = list(self.flow_history)
            if samples:
                result['recent_flow_diagnostics'] = samples
        self.write(result)
        if rejected and path is not None:
            self.write_rejected_path(result['goal_id'], path)

    def camera_info(self, msg):
        with self.lock:
            if self.camera_saved: return
            (self.output/'camera_info.json').write_text(json.dumps(
                to_dict(msg), indent=2), encoding='utf-8')
            self.camera_saved = True

    def close(self):
        with self.lock:
            for stream in (self.file, self.trajectory_file, self.audit_file, self.queue_file, self.config_file):
                if stream is not None:
                    stream.close()

if __name__ == '__main__':
    rospy.init_node('thesis_experiment_recorder'); Recorder(); rospy.spin()
