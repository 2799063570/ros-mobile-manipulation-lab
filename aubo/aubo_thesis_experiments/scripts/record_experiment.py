#!/usr/bin/env python3
"""Passive ROS logger: never publishes motion commands or calls start services."""
import csv
import hashlib
import json
import os
import platform
import subprocess
import threading
import time
from pathlib import Path
import rospy
from dynamic_reconfigure.msg import Config
from std_msgs.msg import String
from control_msgs.msg import FollowJointTrajectoryActionFeedback, FollowJointTrajectoryActionResult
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
    ONLINE_FIELDS = ('detection_model', 'planning_pipeline', 'planner_id',
                     'velocity_scaling', 'acceleration_scaling')

    def __init__(self):
        output = Path(os.path.expanduser(rospy.get_param('~output_dir')))
        # Launchers for formal experiments rely on the original full stream.
        mode = rospy.get_param('~record_mode', 'full')
        if mode not in ('compact', 'full'):
            raise ValueError('record_mode must be compact or full')
        manifest = {'schema_version':1, 'record_mode':mode, 'started_wall':time.time(), 'python':platform.python_version(),
                    'metadata':rospy.get_param('~metadata', {}),
                    'task_parameters':rospy.get_param('/color_sorting_task', {}),
                    'use_sim_time':rospy.get_param('/use_sim_time', False),
                    'sha256':{}, 'git':{}}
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
        output.mkdir(parents=True, exist_ok=False)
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
        feedback_topic = rospy.get_param('~feedback_topic','/aubo_i5/aubo_i5_controller/follow_joint_trajectory/feedback')
        self.subscribers = [
            rospy.Subscriber('/sorting/experiment_events', String, self.event, queue_size=200),
            rospy.Subscriber(rospy.get_param('~result_topic', feedback_topic.rsplit('/',1)[0]+'/result'),
                             FollowJointTrajectoryActionResult, self.controller_result, queue_size=20),
            rospy.Subscriber(rospy.get_param('~camera_info_topic','/workspace_camera/color/camera_info'), CameraInfo, self.camera_info, queue_size=1)]
        if mode == 'full':
            self.subscribers.extend([
                rospy.Subscriber('/sorting/experiment_trajectory', DisplayTrajectory, self.trajectory, queue_size=20),
                rospy.Subscriber('/sorting/experiment_audit', ExperimentAudit, self.audit, queue_size=5),
                rospy.Subscriber('/sorting/target_cache', String, self.queue_snapshot, queue_size=50),
                rospy.Subscriber(rospy.get_param('~detections_topic','/sorting/detections'), DetectedObjectArray, self.detections, queue_size=20),
                rospy.Subscriber(feedback_topic, FollowJointTrajectoryActionFeedback, self.feedback, queue_size=200)])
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
        self.write({'kind':'joint_feedback' if has_error else 'joint_feedback_sample','goal_id':msg.status.goal_id.id,
                    'source_stamp':msg.feedback.header.stamp.to_sec(),
                    'desired_positions':list(msg.feedback.desired.positions),
                    'actual_positions':list(msg.feedback.actual.positions),
                    'actual_velocities':list(msg.feedback.actual.velocities),
                    'joint_names':list(msg.feedback.joint_names),'error_positions':list(msg.feedback.error.positions)})

    def controller_result(self, msg):
        self.write({'kind':'controller_result','source_stamp':msg.header.stamp.to_sec(),
                    'goal_id':msg.status.goal_id.id,'action_status':msg.status.status,
                    'error_code':msg.result.error_code,'error_string':msg.result.error_string})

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
