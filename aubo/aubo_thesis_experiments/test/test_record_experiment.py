"""Exercise the passive logger without a ROS master or hardware."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import record_experiment as rec


class RecorderTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/'session'
        self.params = {'~output_dir': str(self.path), '~record_online_parameters': True}
        patches = patch.multiple(rec.rospy, get_param=lambda k, d=None: self.params.get(k, d),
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
        with self.assertRaises(FileExistsError):
            rec.Recorder()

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
