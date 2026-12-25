import copy
import csv
import io
import json
import math
from tempfile import TemporaryDirectory
import unittest
from contextlib import nullcontext
from pathlib import Path
from unittest.mock import Mock

from aubo_thesis_experiments.paired_joints import (
    JOINTS, duration_ns, execution_duration, export_feedback, reverse_joint_trajectory, save_json, spline_jerk_rms,
    joint_figure, spline_polyline_deviation_bound,
    synchronize_joint_trajectories, tcp_position_errors, tracking_timing_candidates, trajectory_metrics,
)


def stamp(seconds, nanos=0):
    return {'secs': seconds, 'nsecs': nanos}


def tcp_test_model():
    links = ['base_link', *[f'link_{n}' for n in range(len(JOINTS))], 'tcp_link']
    joints = [
        f'<joint name="{name}" type="revolute"><parent link="{parent}"/><child link="{child}"/>'
        '<axis xyz="0 0 1"/></joint>'
        for name, parent, child in zip(JOINTS, links, links[1:])
    ]
    joints.append(f'<joint name="tool" type="fixed"><parent link="{links[-2]}"/><child link="tcp_link"/>'
                  '<origin xyz="1 0 0"/></joint>')
    return '<robot name="test">' + ''.join(f'<link name="{link}"/>' for link in links) + ''.join(joints) + '</robot>'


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
    def test_planner_color_matches_legend_for_single_and_reversed_input(self):
        row = {f'{joint}_{kind}_rad': 0. for joint in JOINTS for kind in ('desired', 'actual')}
        samples = [dict(row, time_s=t) for t in (0., .05)]
        expected = {'NSG-RRT-Connect': '#C52F3E', 'RRT-Connect': '#2166AC'}
        for methods in [('rrt_connect', 'nsg'), ('nsg',), ('rrt_connect',)]:
            with joint_figure({m: samples for m in methods}, 'en') as fig:
                legend = fig.legends[0]
                labels = [text.get_text() for text in legend.get_texts()][:len(methods)]
                colors = [expected[label] for label in labels]
                self.assertEqual([line.get_color() for line in legend.get_lines()][:len(methods)], colors)
                self.assertEqual([line.get_linestyle() for line in legend.get_lines()[-2:]], ['--', '-'])
                for axis in fig.axes:
                    self.assertEqual([line.get_linestyle() for line in axis.lines], ['--', '-'] * len(methods))
                    self.assertEqual([line.get_color() for line in axis.lines],
                                     [c for c in colors for _ in ('desired', 'actual')])
            with joint_figure({m: samples for m in methods}, 'en', 'joint_error') as fig:
                for axis in fig.axes:
                    self.assertEqual([line.get_linestyle() for line in axis.lines], ['-'] * len(methods) + ['--'])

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

    def test_return_reverses_time_and_velocity_and_keeps_acceleration(self):
        points = [
            {'positions': [q] * 6, 'velocities': [v] * 6, 'accelerations': [a] * 6,
             'effort': [], 'time_from_start': t}
            for q, v, a, t in ((0, 0, 0, stamp(0, 200_000_000)), (1, .1, .2, stamp(1)),
                               (2, 0, 0, stamp(3)))
        ]
        original = {'header': {'stamp': stamp(23)}, 'joint_names': JOINTS, 'points': points}
        returned = reverse_joint_trajectory(original, [1.999] * 6)
        back = returned['points']
        self.assertEqual([p['positions'][0] for p in back], [1.999, 2, 1, 0])
        self.assertEqual([duration_ns(p['time_from_start']) for p in back],
                         [0, 500_000_000, 2_500_000_000, 3_300_000_000])
        self.assertEqual(back[2]['velocities'], [-.1] * 6)
        self.assertEqual(back[2]['accelerations'], (.2,) * 6)
        self.assertEqual(original['header']['stamp'], stamp(23))
        original['points'][-1]['velocities'] = [.01] * 6
        with self.assertRaisesRegex(ValueError, 'ends at rest'):
            reverse_joint_trajectory(original, [1.999] * 6)

    def test_synchronize_stretches_motion_and_derivatives(self):
        first = {'joint_names': JOINTS, 'points': [
            dict(positions=[q] * 6, velocities=[v] * 6, accelerations=[a] * 6, effort=[],
                 time_from_start=stamp(seconds, 200_000_000))
            for seconds, q, v, a in ((0, 0, 0, 0), (1, 1, .3, .1), (2, 2, 0, 0))
        ]}
        second = copy.deepcopy(first)
        second['points'][1]['time_from_start'] = stamp(2, 200_000_000)
        second['points'][2]['time_from_start'] = stamp(4, 200_000_000)
        paths, duration = synchronize_joint_trajectories({'nsg': first, 'rrt_connect': second})
        self.assertEqual(duration, 4.5)
        self.assertEqual(paths['nsg']['points'][0]['time_from_start'], stamp(0, 500_000_000))
        self.assertEqual(paths['nsg']['points'][-1]['time_from_start'], stamp(4, 500_000_000))
        self.assertEqual(paths['nsg']['points'][-1]['time_from_start'],
                         paths['rrt_connect']['points'][-1]['time_from_start'])
        self.assertEqual(paths['nsg']['points'][1]['positions'], first['points'][1]['positions'])
        self.assertEqual(paths['nsg']['points'][1]['velocities'], [.15] * 6)
        self.assertEqual(paths['nsg']['points'][1]['accelerations'], [.025] * 6)
        self.assertAlmostEqual(spline_jerk_rms(paths['nsg']), spline_jerk_rms(first) / 8)
        self.assertEqual(first['points'][1]['time_from_start'], stamp(1, 200_000_000))
        paths, duration = synchronize_joint_trajectories({'nsg': first, 'rrt_connect': second}, 6.0)
        self.assertEqual(duration, 6.0)
        self.assertTrue(all(path['points'][-1]['time_from_start'] == stamp(6) for path in paths.values()))

    def test_tracking_clock_improves_speed_cost_at_fixed_duration(self):
        path = {'joint_names': JOINTS[::-1], 'points': [
            dict(positions=[0.] * 5 + [q], velocities=[0.] * 6, accelerations=[0.] * 6, effort=[],
                 time_from_start=stamp(t, 500_000_000))
            for t, q in ((0, 0.), (3, .6), (10, .8))
        ]}
        model = tcp_test_model()
        timed, metrics = next(tracking_timing_candidates(path, model, [1.] * 6, [1.] * 6))
        self.assertEqual(timed['joint_names'], path['joint_names'])
        self.assertEqual(timed['points'][0], path['points'][0])
        self.assertEqual(timed['points'][-1], path['points'][-1])
        original_knot = next(p for p in timed['points'] if p['positions'] == path['points'][1]['positions'])
        self.assertGreater(duration_ns(original_knot['time_from_start']), 3_500_000_000)
        for metric in ('joint_speed_rms_rad_s', 'tcp_speed_rms_mm_s', 'joint_jerk_rms_rad_s3'):
            baseline, optimized = metrics[metric]
            self.assertLess(optimized, baseline)
        self.assertLess(metrics['midpoint_deviation_max_rad'], 1e-7)
        self.assertFalse(any(tracking_timing_candidates(path, model, [.001] * 6, [1.] * 6)))

    def test_tracking_clock_reduces_straight_move_peak_with_bounded_jerk(self):
        path = {'joint_names': JOINTS, 'points': [
            dict(positions=[q, 0., 0., 0., 0., 0.], velocities=[0.] * 6,
                 accelerations=[0.] * 6, effort=[], time_from_start=stamp(t, 500_000_000))
            for t, q in ((0, 0.), (30, 3.))
        ]}
        timed, metrics = next(tracking_timing_candidates(path, tcp_test_model(), [.25] * 6, [.2] * 6))
        self.assertEqual(timed['points'][0], path['points'][0])
        self.assertEqual(timed['points'][-1], path['points'][-1])
        peak_before, peak_after = metrics['joint_speed_peak_rad_s']
        self.assertLess(peak_after, .8 * peak_before)
        rms_before, rms_after = metrics['joint_speed_rms_rad_s']
        self.assertLess(rms_after, .92 * rms_before)
        jerk_before, jerk_after = metrics['joint_jerk_rms_rad_s3']
        self.assertAlmostEqual(jerk_after, spline_jerk_rms(timed))
        self.assertLessEqual(jerk_after, 4. * jerk_before)

    def test_polyline_bound_detects_transverse_motion_between_waypoints(self):
        zero = (0.,) * len(JOINTS)
        end = (1.,) + zero[1:]
        self.assertEqual(spline_polyline_deviation_bound([
            (0, zero, zero, zero, ()), (1_000_000_000, end, zero, zero, ())]), 0.)
        transverse = (0., .15) + zero[2:]
        self.assertAlmostEqual(spline_polyline_deviation_bound([
            (0, zero, zero, zero, ()), (1_000_000_000, end, transverse, zero, ())]), .06)

    def test_previous_nonuniform_duration_policy_can_still_be_loaded(self):
        policy = {'policy': 'nsg_only_slowdown', 'method_duration_s': {'nsg': 3., 'rrt_connect': 2.5}}
        self.assertEqual(execution_duration(policy, 'rrt_connect'), 2.5)

    def test_metrics_use_command_for_selected_goal_instead_of_saved_timing(self):
        with TemporaryDirectory() as directory:
            pair = Path(directory)
            method = pair / 'nsg'
            run = method / 'executions' / 'trial'
            run.mkdir(parents=True)
            save_json(run / 'execution_status.json', {'goal_id': 'selected', 'command_duration_s': 2.,
                                                    'final_error_max_rad': .001})
            save_json(method / 'planning_status.json', {'planned_joint_length_rad': 1., 'client_wall_s': .03})

            def command(displacement):
                return {'joint_names': JOINTS, 'points': [
                    {'positions': [q] * 6, 'velocities': [0.] * 6, 'accelerations': [0.] * 6,
                     'effort': [], 'time_from_start': stamp(t)}
                    for q, t in ((0., 0), (displacement, 2))]}

            unrelated = command(2.)
            selected = command(.5)
            save_json(method / 'timing.json', {'trajectory': {'joint_trajectory': unrelated}})
            events = [{'kind': 'goal', 'message': {'goal_id': {'id': goal}, 'goal': {'trajectory': trajectory}}}
                      for goal, trajectory in (('another-goal', unrelated), ('selected', selected))]
            (run / 'controller.jsonl').write_text(''.join(json.dumps(event) + '\n' for event in events))
            rows = [{f'{joint}_{field}_rad': value for joint in JOINTS
                     for field, value in (('actual', .1), ('desired', 0.))}]
            metrics = trajectory_metrics(pair, 'nsg', 'trial', rows)
            self.assertAlmostEqual(metrics['timed_joint_length_rad'], .5 * len(JOINTS)**.5)
            self.assertAlmostEqual(metrics['command_jerk_rms_rad_s3'], spline_jerk_rms(selected))
            self.assertAlmostEqual(metrics['tracking_rmse_rad'], .1)
            self.assertEqual(metrics['planned_joint_length_rad'], 1.)

    def test_tcp_error_uses_actual_minus_desired_in_base_frame(self):
        row = {f'{joint}_{kind}_rad': (math.pi / 2 if joint == JOINTS[0] and kind == 'actual' else 0.)
               for joint in JOINTS for kind in ('desired', 'actual')}
        row['time_s'] = .2
        error = tcp_position_errors({'nsg': [row]}, tcp_test_model())['nsg'][0]
        self.assertAlmostEqual(error['x_error_mm'], -1000.)
        self.assertAlmostEqual(error['y_error_mm'], 1000.)
        self.assertAlmostEqual(error['z_error_mm'], 0.)
        self.assertAlmostEqual(error['position_error_mm'], 1000. * math.sqrt(2))


if __name__ == '__main__':
    unittest.main()
