"""Exercise the passive logger without a ROS master or hardware."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import record_experiment as rec


class RecorderTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/'session'
        self.params = {'~output_dir': str(self.path), '~record_online_parameters': True}
        patches = patch.multiple(rec.rospy, get_param=lambda k, d=None: self.params.get(k, d),
                                 set_param=self.params.__setitem__,
                                 Subscriber=lambda topic, *args, **kwargs: topic,
                                 loginfo=lambda *args: None, on_shutdown=self.addCleanup)
        patches.start()
        self.addCleanup(patches.stop)

    def test_compact_subscriptions_and_output(self):
        self.params['~record_mode'] = 'compact'
        logger = rec.Recorder()
        self.assertEqual({t.split('/')[-1] for t in logger.subscribers},
                         {'experiment_events', 'result', 'camera_info', 'parameter_updates'})
        logger.event(rec.String(data='{"kind":"attempt_begin","attempt_id":"trial:1"}'))
        logger.controller_result(rec.FollowJointTrajectoryActionResult())
        logger.camera_info(rec.CameraInfo())
        logger.close()
        self.assertEqual({p.name for p in self.path.iterdir()},
                         {'manifest.json', 'events.jsonl', 'camera_info.json', 'algorithm_history.csv'})
        events = (self.path/'events.jsonl').read_text().splitlines()
        self.assertEqual([json.loads(line)['kind'] for line in events], ['attempt_begin', 'controller_result'])
        self.assertEqual(json.loads((self.path/'manifest.json').read_text())['record_mode'], 'compact')
        self.params['~metadata'] = {'run_id': '2'}
        with patch.object(rec.rospy, 'logfatal') as fatal, self.assertRaises(FileExistsError):
            rec.Recorder()
        message, *args = fatal.call_args.args
        self.assertIn('run_id=2', message % tuple(args))
        self.assertIn(str(self.path), message % tuple(args))
        self.assertEqual((self.path/'events.jsonl').read_text().splitlines(), events)

    def test_compact_rejected_path_matches_goal_in_either_callback_order(self):
        self.params.update({'~record_mode':'compact', '~monitor_motion':True})
        logger = rec.Recorder()
        self.assertTrue(any(t.endswith('/goal') for t in logger.subscribers))
        for name, reject, late in [('ok', False, False), ('a', True, False), ('b', True, True)]:
            goal = rec.FollowJointTrajectoryActionGoal()
            goal.goal_id.id = name
            goal.goal.trajectory.joint_names = [name]
            result = rec.FollowJointTrajectoryActionResult()
            result.status.goal_id.id = name
            result.status.status = result.status.REJECTED if reject else result.status.SUCCEEDED
            if not late:
                logger.controller_goal(goal)
            logger.controller_result(result)
            if late:
                logger.controller_goal(goal)
        logger.close()
        rows = map(json.loads, (self.path/'events.jsonl').read_text().splitlines())
        paths = [(r['goal_id'], r['trajectory']['joint_names']) for r in rows
                 if r['kind'] == 'controller_rejected_trajectory']
        self.assertEqual(paths, [('a', ['a']), ('b', ['b'])])

    def test_only_failed_result_keeps_bounded_hardware_history(self):
        self.params.update({'~record_mode':'compact', '~flow_diagnostics_topic':'/test_flow'})
        logger = rec.Recorder()
        self.assertIn('/test_flow', logger.subscribers)
        for i in range(7):
            msg = rec.DiagnosticArray()
            msg.header.stamp.secs = i
            msg.status = [DiagnosticStatus(name='Aubo hardware motion flow',
                          values=[KeyValue('feedback_sample_age_ms', str(i)), KeyValue('extra', 'ignored')])]
            logger.flow_diagnostics(msg)
        result = rec.FollowJointTrajectoryActionResult()
        result.status.status = result.status.SUCCEEDED
        logger.controller_result(result)
        result.status.status = result.status.ABORTED
        result.result.error_code = -4
        logger.controller_result(result)
        logger.close()
        good, bad = map(json.loads, (self.path/'events.jsonl').read_text().splitlines())
        self.assertNotIn('recent_flow_diagnostics', good)
        history = bad['recent_flow_diagnostics']
        self.assertEqual([s['source_stamp'] for s in history], [2,3,4,5,6])
        self.assertEqual(history[-1]['feedback_sample_age_ms'], '6')
        self.assertNotIn('extra', history[-1])

    def test_generated_run_id_is_shared_by_recorder_and_review(self):
        run = 'sorting-20261214085359'
        self.params.update({'~output_dir': '', '~metadata': {'run_id': '', 'scene_id': 'fixed_cell'},
                            '/color_sorting_task': {'experiment_run_id': run}})
        with patch.object(Path, 'home', return_value=self.path):
            logger = rec.Recorder()
            logger.close()
        directory = self.path/'aubo_experiments'/'sorting'/run/'jsonl'
        self.assertEqual(self.params['~output_dir'], str(directory))
        self.assertEqual(self.params['~metadata/run_id'], run)
        manifest = json.loads((directory/'manifest.json').read_text())
        self.assertEqual(manifest['metadata']['run_id'], manifest['task_parameters']['experiment_run_id'])
        self.assertEqual(manifest['metadata']['scene_id'], 'fixed_cell')

    def test_compact_motion_peak_and_warning_are_per_goal(self):
        self.params.update({'~record_mode':'compact', '~monitor_motion':True})
        logger = rec.Recorder()
        self.assertIn('/rosout', logger.subscribers)
        self.assertEqual(sum(topic.endswith('/feedback') for topic in logger.subscribers), 1)
        msg = rec.FollowJointTrajectoryActionFeedback()
        msg.status.goal_id.id = 'arm-7'
        flow = rec.DiagnosticArray()
        flow.header.stamp.secs = 1
        flow.status = [DiagnosticStatus(name='Aubo hardware motion flow',
                       values=[KeyValue('jtc_adaptive_queue', 'true')])]
        logger.flow_diagnostics(flow)
        msg.feedback.header.stamp.secs = 1
        msg.feedback.header.stamp.nsecs = 80000000
        msg.feedback.joint_names = ['shoulder_joint', 'wrist3_joint']
        msg.feedback.desired.velocities = [.1, -.3]
        with patch.object(rec.rospy, 'logwarn') as warn:
            for value in (.02, -.12, -.14, float('nan'), .04):
                msg.feedback.error.positions = [.01, value]
                logger.feedback(msg)
            warn.assert_called_once()
        result = rec.FollowJointTrajectoryActionResult()
        result.status.goal_id.id = 'arm-7'
        logger.controller_result(result)
        logger.close()
        peak = json.loads((self.path/'events.jsonl').read_text())['sampled_tracking']
        self.assertEqual(peak['samples'], 4)
        self.assertEqual(peak['peak_abs_rad'], .14)
        self.assertEqual(peak['joint'], 'wrist3_joint')
        self.assertEqual(peak['desired_rad_s'], -.3)
        self.assertEqual(peak['nearby_flow']['jtc_adaptive_queue'], 'true')
        self.assertFalse(logger.tracking)

    def test_timeout_saved_without_action_result_and_later_errors_do_not_mask_it(self):
        self.params.update({'~record_mode':'compact', '~monitor_motion':True})
        logger = rec.Recorder()
        flow = rec.DiagnosticArray()
        flow.status = [DiagnosticStatus(name='Aubo hardware motion flow',
                       values=[KeyValue('feedback_age_max_ms','154'), KeyValue('feedback_timeout_ms','200')])]
        with patch.object(rec.rospy, 'logwarn_throttle') as warn:
            logger.flow_diagnostics(flow)
            logger.flow_diagnostics(flow)
            warn.assert_called_once()
        msg = rec.Log(name='/unrelated', level=rec.Log.ERROR, msg='unrelated')
        logger.hardware_log(msg)
        msg.name = '/aubo_i5/aubo_hw_node'
        msg.msg = '[AuboHW] 有效关节反馈年龄 201.1 ms 超过 200.0 ms'
        logger.hardware_log(msg)
        msg.msg = '控制已停止'
        logger.hardware_log(msg)
        logger.close()
        fault = json.loads((self.path/'events.jsonl').read_text())
        self.assertEqual(fault['cause'], 'feedback_timeout')
        self.assertEqual(fault['kind'], 'hardware_fault')
        self.assertEqual(fault['recent_flow_diagnostics'][-1]['feedback_age_max_ms'], '154')

    def test_generated_id_respects_custom_directory(self):
        self.params.update({'~metadata': {'run_id': ''},
                            '/color_sorting_task': {'experiment_run_id': 'sorting-20261214085359'}})
        logger = rec.Recorder()
        self.assertEqual(logger.output, self.path)
        logger.close()

    def test_missing_auto_id_fails_before_creating_directory(self):
        self.params['~metadata'] = {'run_id': ''}
        with self.assertRaisesRegex(ValueError, 'experiment_run_id'):
            rec.Recorder()
        self.assertFalse(self.path.exists())

    def test_unspecified_mode_keeps_full_data_for_other_launchers(self):
        logger = rec.Recorder()
        for topic in ('experiment_trajectory', 'experiment_audit', 'target_cache', 'detections'):
            self.assertIn('/sorting/' + topic, logger.subscribers)
        self.assertTrue(any(t.endswith('/feedback') for t in logger.subscribers))
        for name in ('trajectories.jsonl', 'audits.jsonl', 'queue_snapshots.jsonl', 'robot_description.json'):
            self.assertTrue((self.path/name).is_file())
        logger.close()

    def test_invalid_mode_does_not_consume_run_id(self):
        self.params['~record_mode'] = 'typo'
        with self.assertRaises(ValueError):
            rec.Recorder()
        self.assertFalse(self.path.exists())
