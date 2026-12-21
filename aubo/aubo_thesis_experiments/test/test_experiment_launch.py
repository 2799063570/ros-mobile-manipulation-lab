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

    def test_pregrasp_audit_settings_are_limited_to_pilot_by_default(self):
        retries = '/color_sorting_task/pregrasp_audit_retries'
        distance = '/move_group/planning_pipelines/ompl/ompl/maximum_waypoint_distance'
        _, params = expand('exp:=2')
        self.assertEqual(params[retries], 2)
        self.assertEqual(params['/ultralytics_yolo/confidence'], .60)
        self.assertEqual(params['/grasp_geometry/minimum_probability'], .60)
        self.assertEqual(params['/color_sorting_task/inspire_force_by_class/can'], 250)
        self.assertEqual(params['/color_sorting_task/inspire_force'], 200)
        self.assertEqual(params['/color_sorting_task/inspire_vision_timeout'], 3.)
        self.assertEqual(params[distance], 0.0)
        self.assertEqual(params['/move_group/planning_pipelines/ompl/aubo_i5/longest_valid_segment_fraction'], .005)
        self.assertTrue(params['/color_sorting_task/revalidate_trajectories'])
        self.assertEqual(params['/color_sorting_task/trajectory_audit_step'], .02)
        _, params = expand('exp:=2', 'condition:=S2')
        self.assertEqual(params[retries], 0)
        self.assertNotIn(distance, params)
        _, params = expand('exp:=2', 'pregrasp_audit_retries:=0', 'start_robot:=false')
        self.assertEqual(params[retries], 0)
        self.assertNotIn(distance, params)

    def test_numeric_sorting_ids_match_recorder_strings(self):
        _, params = expand('exp:=2', 'run_id:=2', 'scene_id:=003')
        for field, expected in [('run_id', '2'), ('scene_id', '003')]:
            self.assertEqual(params['/color_sorting_task/experiment_' + field], expected)
            self.assertEqual(params['/thesis_experiment_recorder/metadata/' + field], expected)

    def test_experiment_stops_with_panel_task_or_recorder(self):
        for rqt in (True, False):
            config = load_config_default([(str(ENTRY), ['exp:=2', 'rqt:='+str(rqt)])],
                                         None, verbose=False, assign_machines=False)
            nodes = {n.name: n.required for n in config.nodes}
            self.assertTrue(nodes['color_sorting_task'])
            self.assertTrue(nodes['thesis_experiment_recorder'])
            self.assertEqual('sorting_panel' in nodes, rqt)
            if rqt:
                self.assertTrue(nodes['sorting_panel'])

    def test_invalid_selection_does_not_launch(self):
        for exp in ('0', '3', 'true', 'abc'):
            with self.assertRaisesRegex(ValueError, 'exp 必须为 1 或 2'):
                expand('exp:='+exp)

    def test_arm_backends_are_exclusive_and_preserve_moveit_settings(self):
        for backend, package, executable in [
                ('ros_control', 'aubo_ros_control', 'aubo_hw_node'),
                ('official', 'aubo_official_controller', 'aubo_joint_trajectory_action')]:
            args = ['exp:=2', 'arm_backend:='+backend, 'robot_ip:=192.0.2.3']
            config = load_config_default([(str(ENTRY), args)], None,
                                         verbose=False, assign_machines=False)
            hardware = [n for n in config.nodes if n.name == 'aubo_hw_node']
            self.assertEqual([(n.package, n.type, n.required) for n in hardware],
                             [(package, executable, True)])
            self.assertEqual(sum(n.name == 'controller_spawner' for n in config.nodes),
                             int(backend == 'ros_control'))
            params = {k: p.value for k, p in config.params.items()}
            self.assertEqual(params['/aubo_i5/aubo_hw_node/server_host'], '192.0.2.3')
            self.assertEqual(params['/thesis_experiment_recorder/metadata/arm_backend'], backend)
            self.assertEqual(params['/color_sorting_task/velocity_scaling'], .5)
            self.assertEqual(params['/robot_description_planning/joint_limits/shoulder_joint/max_velocity'], .35)
            self.assertFalse(params['/color_sorting_task/auto_start'])
            self.assertFalse(params['/color_sorting_task/auto_move_to_observation'])
        nodes, params = expand('exp:=2', 'arm_backend:=official', 'start_robot:=false')
        self.assertNotIn('aubo_hw_node', nodes)
        self.assertNotIn('controller_spawner', nodes)
        self.assertEqual(params['/thesis_experiment_recorder/metadata/arm_backend'], 'external')

    def test_invalid_arm_backend_and_hybrid_fail_before_startup(self):
        with self.assertRaisesRegex(ValueError, 'arm_backend'):
            expand('exp:=2', 'arm_backend:=typo')
        with self.assertRaisesRegex(ValueError, 'official'):
            expand('exp:=2', 'arm_backend:=official', 'hybrid_control_enabled:=true')
