"""Expand ROS launch configurations without a master, camera or driver."""
from pathlib import Path
import unittest

from roslaunch.config import load_config_default

ENTRY = Path(__file__).resolve().parents[1] / 'launch' / 'experiment.launch'


def expand(*args):
    config = load_config_default([(str(ENTRY), list(args))], None,
                                 verbose=False, assign_machines=False)
    return [node.name for node in config.nodes], {k: p.value for k, p in config.params.items()}


class ExperimentLaunchTest(unittest.TestCase):
    def test_default_vision_and_planning_wait_without_robot(self):
        nodes, params = expand()
        self.assertCountEqual(nodes, ['realsense2_camera_manager', 'realsense2_camera',
                                     'thesis_detection', 'thesis_experiment_workbench',
                                     'thesis_trajectory_auditor', 'paired_planning'])
        self.assertEqual(params['/thesis_detection/device'], '0')
        self.assertTrue(params['/paired_planning/wait_for_moveit'])
        self.assertTrue(params['/thesis_trajectory_auditor/wait_for_moveit'])

    def test_vision_only_reuses_camera(self):
        nodes, params = expand('exp:=1', 'start_camera:=false', 'start_paired_planning:=false',
                               'device:=cpu', 'image_topic:=/existing/rgb')
        self.assertCountEqual(nodes, ['thesis_detection', 'thesis_experiment_workbench'])
        self.assertEqual(params['/thesis_detection/device'], 'cpu')
        self.assertEqual(params['/thesis_experiment_workbench/image_topic'], '/existing/rgb')

    def test_planning_cell_does_not_start_sorter_or_duplicate_camera(self):
        for detection in (True, False):
            nodes, params = expand('exp:=1', 'start_robot:=true', 'start_detection:='+str(detection))
            for node in ('aubo_hw_node', 'move_group', 'nsg_moveit_backend', 'paired_planning'):
                self.assertEqual(nodes.count(node), 1)
            for node in ('color_sorting_task', 'inspire_gripper', 'thesis_experiment_recorder'):
                self.assertNotIn(node, nodes)
            self.assertEqual(nodes.count('realsense2_camera'), int(detection))
            self.assertEqual(nodes.count('thesis_detection'), int(detection))
            self.assertEqual(params['/thesis_experiment_workbench/planning_first'], not detection)

    def test_sorting_preserves_parameters_and_requires_manual_start(self):
        nodes, params = expand('exp:=2', 'scene_id:=near', 'record_mode:=full',
                               'auto_start:=true', 'auto_move_to_observation:=true')
        for node in ('aubo_hw_node', 'color_sorting_task', 'thesis_experiment_recorder'):
            self.assertEqual(nodes.count(node), 1)
        self.assertNotIn('thesis_detection', nodes)
        self.assertNotIn('paired_planning', nodes)
        self.assertEqual(params['/thesis_experiment_recorder/record_mode'], 'full')
        self.assertEqual(params['/color_sorting_task/experiment_scene_id'], 'near')
        self.assertRegex(params['/color_sorting_task/experiment_run_id'], r'^sorting-\d{14}$')
        self.assertFalse(params['/color_sorting_task/auto_start'])
        self.assertFalse(params['/color_sorting_task/auto_move_to_observation'])

    def test_invalid_selection_does_not_launch(self):
        for exp in ('0', '3', 'true', 'abc'):
            with self.assertRaisesRegex(ValueError, 'exp 必须为 1 或 2'):
                expand('exp:='+exp)
