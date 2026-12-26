"""All examples in this test are synthetic, with no hardware or ROS connection."""
from pathlib import Path
import hashlib
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE/'src'))
sys.path.insert(0, str(PACKAGE/'test'))
from test_replay import fixture
from aubo_thesis_experiments.paired_joints import JOINTS, read_json
from aubo_thesis_experiments.replay_review import (
    append_note, compare, create_batch, rebuild, rows, schedule_for, trace_file, trial_state)


class Review(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)/'trial'
        create_batch(self.root, 1, 0, 2, 7)
        self.plan = schedule_for(self.root)

    def test_no_backfilling_from_table(self):
        baseline = compare([], 'pilot', 'all_usable')
        self.assertEqual(len(baseline), 14)
        self.assertEqual(sum(x['candidate_match_4dp'] is True for x in baseline), 12)
        self.assertTrue(all(x['candidate_max_div_sqrt2'] is None for x in baseline if x['joint']=='all_joints'))
        self.assertTrue(all(x['new_rmse'] is None and x['delta_max'] is None for x in baseline))

    def test_mixed_trial_report(self):
        run = fixture(self.root, self.plan[0], [-.03, 0, .04])
        fixture(self.root, self.plan[1], [0, .006, .006])
        fixture(self.root, self.plan[2], [], False)
        raw = run/'controller.jsonl'
        before = hashlib.sha256(raw.read_bytes()).digest()
        append_note(self.root, self.plan[2], 'fixture error')
        append_note(self.root, None, 'evidence pending')
        report = rebuild(self.root, 'pilot')
        self.assertEqual(read_json(report/'review.json')['source'], 'pilot')
        self.assertIn('evidence pending', (report/'formulas.txt').read_text(encoding='utf-8'))
        result = rows(report/'table8_comparison.csv')
        self.assertEqual(len(result), 28)
        x = next(r for r in result if r['method']=='nsg' and r['joint']==JOINTS[0] and r['cohort']=='paired')
        self.assertAlmostEqual(float(x['new_rmse']), (.0025/3)**.5)
        self.assertAlmostEqual(float(x['delta_max']), .04-.0322)
        failures = rows(report/'exceptions.csv')
        self.assertEqual([r['outcome'] for r in failures], ['failed', 'missing'])
        self.assertEqual(failures[0]['observations'], 'fixture error')
        self.assertEqual(trial_state(self.root, self.plan[2])[0], '执行流程失败')
        for fname in ('outcomes.png', 'joint_errors.pdf', 'run_rmse.png'):
            self.assertTrue((report/fname).is_file())
        self.assertTrue(trace_file(self.root, self.plan[0])[0].is_file())
        self.assertEqual(before, hashlib.sha256(raw.read_bytes()).digest())

    def test_batch_and_ledger(self):
        self.assertEqual(len(self.plan), 4)
        with self.assertRaises(FileExistsError):
            create_batch(self.root, 1, 0, 3, 2)
        with self.assertRaises(ValueError):
            append_note(self.root, self.plan[0], '  ')
        self.assertEqual(trial_state(self.root, self.plan[0])[0], '待执行')

    def test_workbench_launcher(self):
        launch = ET.parse(PACKAGE/'launch/replay_workbench.launch').getroot()
        self.assertEqual(len(launch.findall('node')), 0)
        include = launch.find('include')
        opts = {a.get('name'):a.get('value') for a in include.findall('arg')}
        self.assertEqual(opts, dict(start_camera='false', start_detection='false', replay_review='true'))
        self.assertIn('experiment_workbench.launch', include.get('file'))
        self.assertIn('scripts/replay_workbench.py', (PACKAGE/'CMakeLists.txt').read_text(encoding='utf8'))


if __name__ == '__main__':
    unittest.main()
