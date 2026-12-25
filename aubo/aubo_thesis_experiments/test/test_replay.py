"""Small artificial fixtures, never used as physical measurements."""
import csv
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from aubo_thesis_experiments.paired_joints import JOINTS, METHODS, save_json
from aubo_thesis_experiments.replay import (PLAN, analyze, describe, load_schedule,
                                             make_schedule, recover_feedback, write_table)


def stamp(n):
    return dict(secs=n//1000000000, nsecs=n%1000000000)


def records(path):
    with path.open(encoding='utf-8', newline='') as f:
        return list(csv.DictReader(f))


def fixture(root, item, errors, success=True):
    pair = root / item['pair_id']
    planner = pair / item['method']
    run = planner / 'executions' / item['run_id']
    run.mkdir(parents=True)
    if not (pair / 'pair.json').exists():
        save_json(pair / 'pair.json', dict(pair_id=pair.name, use_sim_time=False))
    if not success:
        save_json(run / 'execution_status.json', dict(success=False, error='fixture failure'))
        return run
    duration = 400000000
    point = dict(time_from_start=stamp(duration), positions=[0]*6, velocities=[], accelerations=[], effort=[])
    traj = dict(joint_names=JOINTS, points=[point])
    if not (planner / 'timing.json').exists():
        save_json(planner / 'timing.json', dict(trajectory=dict(joint_trajectory=traj)))
    goal = dict(id='/'.join([pair.name, planner.name, run.name]))
    status = dict(goal_id=goal, status=3)
    result = dict(status=status, result=dict(error_code=0))
    log = [dict(kind='goal', message=dict(goal_id=goal, goal=dict(trajectory=traj)))]
    for i, error in enumerate(errors):
        t = i*duration//(len(errors)-1)
        fb = dict(header=dict(stamp=stamp(1000000000+t)), joint_names=JOINTS,
                  actual=dict(positions=[error]+[0]*5, time_from_start=stamp(t)),
                  desired=dict(positions=[0]*6))
        log.append(dict(kind='feedback', message=dict(status=status, feedback=fb)))
    log.append(dict(kind='result', message=result))
    (run / 'controller.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in log), encoding='utf-8')
    save_json(run / 'execution_status.json',
              dict(success=True, feedback_covers_motion=True, samples=len(errors), goal_id=goal['id'],
                   moveit_action_state=3, moveit_result=dict(error_code=dict(val=1)),
                   controller_results=[result], command_duration_s=duration/1e9))
    return run


class TestReplay(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.schedule = self.root / 'schedule.csv'
        self.plan = list(make_schedule(1, 0, 2))
        write_table(self.schedule, PLAN, self.plan)
        self.out = self.root / 'results'

    def test_schedule(self):
        plan = list(make_schedule())
        self.assertEqual(len(plan), 60)
        self.assertEqual(sum(r['method'] == 'nsg' for r in plan[::2]), 15)
        self.assertEqual(plan, list(make_schedule()))
        self.assertEqual(self.plan, load_schedule(self.schedule))
        other = self.root / 'duplicate.csv'
        write_table(other, PLAN, self.plan*2)
        with self.assertRaisesRegex(ValueError, 'duplicate'):
            load_schedule(other)

    def test_independent_statistics(self):
        x = describe([-3., 0., 4.])
        self.assertAlmostEqual(x['rmse_rad'], math.sqrt(25/3))
        self.assertEqual(x['max_abs_rad'], 4.)
        self.assertAlmostEqual(x['mae_rad'], 7/3)
        self.assertFalse(x['sqrt2_compatible_4dp'])
        self.assertTrue(describe([1., 0.])['sqrt2_compatible_4dp'])
        self.assertIsNone(describe([0., 0.])['peak_over_rmse'])
        self.assertEqual(describe(range(1, 21))['p95_abs_rad'], 19)

    def test_recovery_pairing_and_weighting(self):
        for row, values in zip(self.plan, [[-3, 0, 4], [1]*3, [], [0]*5]):
            fixture(self.root, row, values, bool(values))
        report = analyze(self.root, self.schedule, self.out, figures=False)
        self.assertEqual(report['methods']['rrt_connect']['outcomes'], dict(success=1, failed=1))
        self.assertEqual(report['methods']['nsg']['paired'], 1)
        self.assertEqual(records(self.out/'trials.csv')[2]['reason'], 'fixture failure')
        table = {(r['cohort'], r['method'], r['joint']):r for r in records(self.out/'table8.csv')}
        summary = table['all_usable','nsg',JOINTS[0]]
        self.assertAlmostEqual(float(summary['rmse_rad']), math.sqrt(25/8))
        self.assertAlmostEqual(float(summary['run_rmse_mean_rad']), math.sqrt(25/3)/2)
        self.assertAlmostEqual(float(table['paired','nsg','all_joints']['rmse_rad']), math.sqrt(25/18))
        self.assertEqual(float(records(self.out/'example_errors.csv')[0]['shoulder_joint_error_rad']), -3)
        with self.assertRaises(FileExistsError):
            analyze(self.root, self.schedule, self.out, figures=False)

    def test_missing_gap_and_invalid_log(self):
        fixture(self.root, self.plan[0], [1, 2])
        run = fixture(self.root, self.plan[1], [1]*3)
        (run / 'controller.jsonl').write_text('invalid', encoding='utf-8')
        analyze(self.root, self.schedule, self.out, figures=False)
        trials = records(self.out/'trials.csv')
        self.assertIn('gap', trials[0]['reason'])
        self.assertIn('JSONDecodeError', trials[1]['reason'])
        self.assertEqual(trials[2]['outcome'], 'missing')
        self.assertFalse(records(self.out/'table8.csv'))

    def test_recovery_without_status_does_not_count_as_success(self):
        run = fixture(self.root, self.plan[0], [1, 2, 3])
        (run/'execution_status.json').rename(run/'archived.json')
        info = recover_feedback(run, self.root/'single')
        self.assertNotIn('success', info)
        self.assertEqual(info['samples'], 3)
        analyze(self.root, self.schedule, self.out, figures=False)
        self.assertEqual(records(self.out/'trials.csv')[0]['outcome'], 'incomplete')
        self.assertFalse(records(self.out/'table8.csv'))

    def test_reject_duplicate_and_csv_mismatch(self):
        a = fixture(self.root, self.plan[0], [1, 2, 3])
        b = fixture(self.root, self.plan[-1], [1, 2, 3])
        for name in ('execution_status.json', 'controller.jsonl'):
            (b/name).write_bytes((a/name).read_bytes())
        analyze(self.root, self.schedule, self.out, figures=False)
        self.assertIn('duplicate', records(self.out/'trials.csv')[0]['reason'])
        self.assertFalse(records(self.out/'table8.csv'))
        source = next(self.out.rglob('feedback.csv')).read_text()
        (a/'feedback.csv').write_text(source.replace('1200000000', '1200000001'))
        analyze(self.root, self.schedule, self.root/'again', figures=False)
        self.assertIn('differs', records(self.root/'again/trials.csv')[0]['reason'])

    def test_csv_requires_explicit_opt_in_and_valid_clock(self):
        item = self.plan[0]
        run = fixture(self.root, item, [1]*3)
        analyze(self.root, self.schedule, self.out, figures=False)
        feedback = run/'feedback.csv'
        feedback.write_bytes(next(self.out.rglob('feedback.csv')).read_bytes())
        (run/'controller.jsonl').rename(run/'archived.jsonl')
        for enabled in (True, False):
            report = analyze(self.root, self.schedule, self.root/str(enabled), allow_csv=enabled, figures=False)
            self.assertEqual(report['methods']['nsg']['usable'], int(enabled))
        feedback.write_text(feedback.read_text().replace('1200000000', '1000000000'))
        report = analyze(self.root, self.schedule, self.root/'clock', allow_csv=True, figures=False)
        self.assertEqual(report['methods']['nsg']['usable'], 0)


if __name__ == '__main__':
    unittest.main()
