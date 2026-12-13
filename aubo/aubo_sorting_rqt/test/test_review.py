"""Local operator labels, independent of ROS and of the robot control process."""
import csv
import json
import os
import tempfile
import unittest
from pathlib import Path

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from aubo_sorting_rqt.review import QApplication, ReviewWindow
from aubo_sorting_rqt.review_data import ReviewLog, MARKERS, durations, read_labels
from aubo_sorting_rqt.review_plots import rates, outcomes

APP = QApplication.instance() or QApplication([])


class ReviewTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.events = self.folder / 'events.jsonl'
        self.events.touch()

    def add(self, ident, kind, stage='', status='running', time=2):
        event = dict(run_id='demo', instance_id=11, attempt_id=ident, kind=kind,
                     stage=stage, status=status, wall_stamp=time, description='can')
        with self.events.open('a') as f:
            f.write(json.dumps(event)+'\n')

    def test_incomplete_line_and_same_instance_retry(self):
        log = ReviewLog(self.folder)
        self.add('demo:1','attempt_begin')
        self.add('demo:1','attempt_end',status='controller_success')
        with self.events.open('a') as f:
            f.write('{"kind":"attempt_begin",')
        log.poll()
        self.assertEqual(len(log.attempts), 1)
        self.assertFalse(log.labels)
        with self.events.open('a') as f:
            f.write('"attempt_id":"demo:2","run_id":"demo","wall_stamp":7,"instance_id":11,"description":"can"}\n')
        log.poll()
        self.assertEqual(len(log.attempts), 2)
        log.mark('demo:1',1,'0')
        with self.assertRaises(ValueError):
            log.mark('demo:1',2,'1')
        self.assertEqual(read_labels(log.label_path), {'demo:1':('', '0','')})
        for i,v in enumerate(('1','1','1')):
            log.mark('demo:2',i,v)
        log.export(self.folder/'results')
        with (self.folder/'results/attempt_annotations.csv').open(encoding='utf-8-sig') as f:
            rows = list(csv.DictReader(f))
        self.assertEqual([r['attempt_id'] for r in rows], ['demo:2'])
        self.assertEqual(ReviewLog(self.events).labels, log.labels)

    def test_skips_and_failures_are_distinct_and_reproducible(self):
        self.add('', 'target_skipped','PREGRASP','unreachable')
        log = ReviewLog(self.events)
        log.poll()
        self.assertFalse(log.attempts)
        self.assertEqual(log.failure_counts()['unreachable'],1)
        for key in ('planner','grasp','place','unknown'):
            self.add(key,'attempt_begin')
            self.add(key,'progress','PREGRASP')
            if key=='planner':
                self.add(key,'failure','PLANNING_FAILED')
            self.add(key,'attempt_end',status='controller_failure')
        log.poll()
        self.assertEqual(log.failure_type('unknown'),'')
        log.mark('grasp',1,'0')
        log.mark('place',1,'1')
        log.mark('place',2,'0')
        self.assertEqual(log.failure_counts(),dict(unreachable=1,planning_failed=1,grasp_failed=1,placement_failed=1))
        log.save_compact(self.folder/'copy')
        replay=ReviewLog(self.folder/'copy')
        replay.poll()
        self.assertEqual(replay.failure_counts(),log.failure_counts())
        replay.export(self.folder/'csv')
        with (self.folder/'csv/failures.csv').open(encoding='utf-8-sig') as f:
            rows=list(csv.DictReader(f))
        self.assertEqual(len(rows),4)
        self.assertEqual(rows[0]['attempt_id'],'')
        self.assertEqual(rows[1]['stage'],'PREGRASP')
        log.mark('place',2,'1')
        self.assertEqual(log.failure_counts()['placement_failed'],0)

    def test_outcomes_and_intervals(self):
        vals = [('1','1','1'), ('1','1','0'), ('1','0','0'), ('0','1','1'), ('','1','')]
        self.assertEqual(outcomes(vals), [1,1,1,1,1])
        self.assertEqual(rates(vals), [(4,5),(2,4)])
        self.add('a','attempt_begin')
        for i,m in enumerate(MARKERS[:-1]):
            self.add('a','progress',m,time=i+3)
        self.add('a','attempt_end',status='controller_failure',time=10)
        log = ReviewLog(self.events)
        log.poll()
        self.assertEqual(durations(log.attempts['a']), (1,1,1,1,1,None))

    def test_legacy_history_before_first_attempt_and_compact_copy(self):
        self.add('', 'progress', 'READY')
        with self.events.open('a') as f:
            for kind in ('detections', 'joint_feedback', 'joint_feedback_sample', 'controller_result'):
                f.write(json.dumps(dict(kind=kind, received_wall=3, action_status=3, error_code=0))+'\n')
        (self.folder/'algorithm_history.csv').write_text('detection_model,planner_id\ngc_yolo,RRTConnect\n')
        (self.folder/'manifest.json').write_text('{"metadata":{"run_id":"demo"}}')
        win = ReviewWindow(self.folder)
        self.addCleanup(win.close)
        self.assertEqual(win.tabs.currentWidget().findChild(type(win.history)), win.history)
        self.assertEqual(win.history.rowCount(), 2)
        self.assertIn('GC-YOLO', win.info.text())
        self.assertEqual(win.table.rowCount(), 0)
        win.log.export(self.folder/'stats')
        with (self.folder/'stats/key_events.csv').open(encoding='utf-8-sig') as f:
            self.assertEqual([r['kind'] for r in csv.DictReader(f)], ['progress','controller_result'])
        dest = self.folder/'snapshot'
        self.add('demo:1','attempt_begin',time=4)
        with self.assertRaises(ValueError):
            win.log.save_compact(dest)
        self.add('demo:1','failure', 'planning',time=5)
        self.add('demo:1','attempt_end',status='controller_failure',time=6)
        win.refresh()
        win.mark('demo:1',1,'0')
        original = self.events.read_bytes()
        win.log.save_compact(dest)
        with self.assertRaises(FileExistsError):
            win.log.save_compact(dest)
        self.assertEqual(self.events.read_bytes(), original)
        log = ReviewLog(dest)
        self.assertTrue(log.poll())
        self.assertEqual(log.manifest['record_mode'], 'compact')
        self.assertEqual(log.manifest['metadata']['run_id'], 'demo')
        self.assertEqual(log.events, win.log.events)
        self.assertEqual(log.labels, win.log.labels)
        self.assertEqual(log.attempts, win.log.attempts)
        self.assertEqual(log.algorithm, win.log.algorithm)

    def test_existing_row_persists_and_cannot_overwrite_stale_review(self):
        self.add('a','attempt_begin')
        win = ReviewWindow(self.events)
        self.addCleanup(win.close)
        control = win.table.cellWidget(0,6)
        control.setCurrentIndex(1)
        control.activated.emit(1)
        self.add('a','attempt_end',status='controller_success')
        self.add('b','attempt_begin')
        win.refresh()
        self.assertEqual(win.table.rowCount(),2)
        self.assertEqual(control.currentData(),'1')
        self.assertEqual(win.table.cellWidget(1,6).currentData(),'')
        other = ReviewLog(self.folder)
        other.poll()
        other.mark('a',1,'0')
        win.mark('a',1,'1')
        self.assertEqual(control.currentData(),'0')
        self.assertIn('未保存',win.status.text())
