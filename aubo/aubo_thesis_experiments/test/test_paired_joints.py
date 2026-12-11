import copy
import csv
import io
import unittest
from contextlib import nullcontext
from pathlib import Path
from unittest.mock import Mock

from aubo_thesis_experiments.paired_joints import JOINTS, export_feedback


def stamp(seconds, nanos=0):
    return {'secs': seconds, 'nsecs': nanos}


def controller_log():
    positions = tuple(range(len(JOINTS)))
    points = [{'positions': positions, 'velocities': [0] * 6, 'accelerations': [0] * 6,
               'effort': [], 'time_from_start': stamp(1)}]
    trajectory = {'joint_names': JOINTS, 'points': points}
    received = {'joint_names': JOINTS[::-1], 'points': [
        dict(points[0], positions=positions[::-1])]}
    goal = {'kind': 'goal', 'message': {'goal_id': {'id': 'run'}, 'goal': {'trajectory': received}}}

    def feedback(nanos, goal_id='run'):
        return {'kind': 'feedback', 'message': {'status': {'goal_id': {'id': goal_id}},
                'feedback': {'header': {'stamp': stamp(100, nanos)}, 'joint_names': JOINTS[::-1],
                             'desired': {'positions': positions[::-1]},
                             'actual': {'positions': [q + 0.125 for q in positions[::-1]],
                                        'time_from_start': stamp(0, nanos)}}}}

    status = {'goal_id': {'id': 'run'}, 'status': 3}
    result = {'kind': 'result', 'message': {'status': status, 'result': {'error_code': 0}}}
    # Topic callbacks can arrive out of order. Another goal's feedback cannot
    # be mixed into the selected run even when its sample time is valid.
    return trajectory, [feedback(200000000), goal, feedback(0, 'prior'), feedback(100000000), result]


class PairedFeedbackTest(unittest.TestCase):
    def test_matches_goal_and_reorders_joints(self):
        trajectory, records = controller_log()
        output = Mock(spec=Path)
        stream = io.StringIO()
        output.open.return_value = nullcontext(stream)
        metrics = export_feedback(iter(records), trajectory, output)
        stream.seek(0)
        rows = list(csv.DictReader(stream))
        self.assertEqual([float(row['time_s']) for row in rows], [0.1, 0.2])
        self.assertEqual(float(rows[0]['shoulder_joint_desired_rad']), 0)
        self.assertEqual(float(rows[0]['wrist3_joint_actual_rad']), 5.125)
        self.assertAlmostEqual(metrics['rmse_rad']['foreArm_joint'], 0.125)
        self.assertEqual(len(metrics['controller_results']), 1)

    def test_refuses_changed_controller_payload_or_ambiguous_goal(self):
        trajectory, records = controller_log()
        updated = copy.deepcopy(trajectory)
        updated['points'][0]['time_from_start'] = stamp(2)
        output = Mock(spec=Path)
        with self.assertRaisesRegex(ValueError, 'differs'):
            export_feedback(records, updated, output)
        with self.assertRaisesRegex(ValueError, 'recorded 2'):
            export_feedback(records + [records[1]], trajectory, output)
        output.open.assert_not_called()

    def test_refuses_backward_elapsed_clock(self):
        trajectory, records = controller_log()
        records[0]['message']['feedback']['actual']['time_from_start'] = stamp(0, 1)
        output = Mock(spec=Path)
        with self.assertRaisesRegex(ValueError, 'increasing'):
            export_feedback(records, trajectory, output)
        output.open.assert_not_called()


if __name__ == '__main__':
    unittest.main()
