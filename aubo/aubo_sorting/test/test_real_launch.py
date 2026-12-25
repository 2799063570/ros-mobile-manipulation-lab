"""Check the real launch graph without connecting to hardware."""
import unittest

import roslaunch
import roslaunch.rlutil


def resolve(name='sorting_real.launch', *args):
    path = roslaunch.rlutil.resolve_launch_arguments(['aubo_sorting', name])[0]
    config = roslaunch.config.ROSLaunchConfig()
    roslaunch.xmlloader.XmlLoader().load(
        path, config,
        argv=list(args), verbose=False)
    return config


class RealLaunchTest(unittest.TestCase):
    def test_camera_and_detector_online_settings(self):
        import os
        import tempfile
        from unittest.mock import patch
        from aubo_perception.camera_profile import save_profile
        with tempfile.TemporaryDirectory() as folder, patch.dict(os.environ, {'ROS_HOME':folder}):
            save_profile('1280x720')
            for args, dims in [((), (1280,720,1280,720)),
                               (('camera_resolution:=1920x1080',), (1920,1080,1280,720))]:
                params=resolve('eye_to_hand_can_sorting_real.launch', *args).params
                self.assertEqual(tuple(params['/camera/realsense2_camera/'+k].value for k in
                     ('color_width','color_height','depth_width','depth_height')), dims)
                self.assertTrue(params['/ultralytics_yolo/follow_camera'].value)
                self.assertTrue(params['/color_sorting_task/online_detection'].value)
                self.assertEqual(params['/color_sorting_task/sorting_confidence'].value,.6)
                self.assertEqual(params['/grasp_geometry/detector_settings_service'].value,
                                 '/ultralytics_yolo/configure_detection')
            fixed=resolve('eye_to_hand_can_sorting_real.launch','yolo_engine:=demo.engine').params
            self.assertEqual(fixed['/grasp_geometry/detector_settings_service'].value,
                             '/tensorrt_yolo/configure_detection')
            self.assertNotIn('/ultralytics_yolo/follow_camera',fixed)

    def test_payload_retries_use_distinct_planner_and_leave_normal_sampling_alone(self):
        launch='eye_to_hand_can_sorting_real.launch'
        retries='/color_sorting_task/transfer_audit_retries'
        params=resolve(launch).params
        self.assertEqual(params[retries].value, 2)
        self.assertEqual(params['/move_group/planning_plugin'].value, 'ompl_interface/OMPLPlanner')
        self.assertIn('RRTConnectPayload', params['/move_group/aubo_i5/planner_configs'].value)
        self.assertEqual(params['/move_group/aubo_i5/longest_valid_segment_fraction'].value, .005)
        self.assertEqual(params['/move_group/planner_configs/RRTConnectPayload/longest_valid_segment_fraction'].value, .0005)
        for option in ('experiment_enabled:=true', 'continuous_sorting:=false', 'start_robot:=false', 'transfer_audit_retries:=0'):
            self.assertEqual(resolve(launch,option).params[retries].value, 0)

    def test_feedback_timeout_preview(self):
        keys = ['/aubo_i5/aubo_hw_node/timeout_replan', '/color_sorting_task/timeout_replan']
        for backend in ('ros_control', 'official'):
            graph = resolve('eye_to_hand_yolo_sorting_real.launch', 'arm_backend:='+backend)
            self.assertTrue(all(graph.params[k].value is True for k in keys))
            hardware = [n for n in graph.nodes if n.name == 'aubo_hw_node']
            self.assertEqual(len(hardware), 1)
            self.assertTrue(hardware[0].required)
            self.assertFalse(hardware[0].respawn)
            self.assertEqual(graph.params['/aubo_i5/aubo_hw_node/feedback_timeout'].value, .2)
        disabled = resolve('eye_to_hand_yolo_sorting_real.launch', 'timeout_replan:=false')
        self.assertTrue(all(disabled.params[k].value is False for k in keys))
        for flag in ('start_robot:=false', 'start_task:=false'):
            graph = resolve('sorting_real.launch', flag)
            self.assertFalse(any(k in graph.params for k in keys))

    def test_external_yolo_continuously_sorts_the_real_cell(self):
        config = resolve('eye_to_hand_yolo_sorting_real.launch')
        params = {key: value.value for key, value in config.params.items()}
        self.assertTrue(params['/color_sorting_task/continuous_sorting'])
        self.assertEqual(params['/color_sorting_task/sort_classes'], ['bottle', 'can', 'box'])
        self.assertEqual(params['/color_sorting_task/observation_named_target'], 'real_sort_ready')
        self.assertEqual(params['/color_sorting_task/work_ready_named_target'], 'real_sort_ready')
        self.assertEqual(params['/color_sorting_task/finish_named_target'], 'real_observe')
        self.assertEqual(params['/color_sorting_task/table_center'], [-.0442, -.6707, -.09715])
        self.assertEqual(params['/color_sorting_task/minimum_place_z'], .18)
        self.assertEqual(params['/grasp_geometry/height_mode'], 'depth')
        self.assertEqual(params['/grasp_geometry/object_height_source'], 'bounded_depth')
        self.assertTrue(params['/color_sorting_task/allow_stacked_objects'])
        self.assertEqual(params['/color_sorting_task/queue_selection_policy'], 'top_first')
        self.assertEqual(params['/color_sorting_task/grasp_height_reference'], 'surface')
        self.assertEqual(params['/color_sorting_task/grasp_surface_inset'], .01)
        self.assertEqual(params['/color_sorting_task/stacked_grasp_offset_z'], 0.)
        self.assertEqual(params['/color_sorting_task/stacked_support_min_height'], .02)
        self.assertEqual(params['/color_sorting_task/queue_reserved_anomaly_confirmations'], 3)
        self.assertEqual(params['/color_sorting_task/queue_reserved_recovery_observations'], 3)
        self.assertEqual(params['/color_sorting_task/queue_reserved_recheck_timeout'], 2.)
        self.assertEqual(params['/color_sorting_task/queue_occlusion_clear_frames'], 3)
        self.assertEqual(params['/grasp_geometry/minimum_object_height'], .005)
        self.assertEqual(params['/grasp_geometry/maximum_object_height'], .30)
        self.assertEqual(params['/color_sorting_task/target_cache_min_observations'], 8)
        self.assertEqual(params['/color_sorting_task/queue_empty_min_frames'], 5)
        self.assertEqual(params['/color_sorting_task/queue_empty_confirmation'], 2.)
        self.assertLess(params['/color_sorting_task/queue_empty_confirmation'],
                        params['/color_sorting_task/detection_timeout'])
        self.assertGreaterEqual(params['/color_sorting_task/queue_reserved_max_age'],
                                params['/color_sorting_task/queue_max_age'])
        for category in ('bottle', 'can', 'box'):
            self.assertEqual(params['/color_sorting_task/place_targets/'+category],
                             params['/publish_sorting_containers/place_targets/'+category])
            size = params['/publish_sorting_containers/containers/'+category+'/outer_size']
            radius = (size[0]**2+size[1]**2)**.5/2
            self.assertGreater(params['/color_sorting_task/queue_place_exclusion_radius'], radius)
        names = {node.name for node in config.nodes}
        self.assertTrue({'publish_camera_stand', 'real_sorting_table', 'publish_sorting_containers'} <= names)
        self.assertFalse(params['/color_sorting_task/auto_start'])
        self.assertFalse(params['/color_sorting_task/auto_move_to_observation'])

    def test_external_yolo_forwards_driver_settings_when_reusing_hardware(self):
        config = resolve('eye_to_hand_yolo_sorting_real.launch',
                         'start_robot:=false', 'start_gripper:=false', 'rviz:=false',
                         'camera_serial_no:=D435I_TEST_SERIAL',
                         'velocity_scaling:=0.12', 'acceleration_scaling:=0.08')
        params = {key: value.value for key, value in config.params.items()}
        self.assertFalse(any(node.type in ('aubo_hw_node', 'move_group', 'robot_state_publisher')
                             for node in config.nodes))
        self.assertTrue(params['/color_sorting_task/continuous_sorting'])
        self.assertEqual(params['/camera/realsense2_camera/serial_no'], 'D435I_TEST_SERIAL')
        self.assertEqual(params['/color_sorting_task/velocity_scaling'], .12)
        self.assertEqual(params['/color_sorting_task/acceleration_scaling'], .08)

    def test_real_can_launch_accepts_no_arguments(self):
        config = resolve('eye_to_hand_can_sorting_real.launch')
        params = {key: value.value for key, value in config.params.items()}
        names = {node.name for node in config.nodes}
        self.assertIn('ultralytics_yolo', names)
        self.assertNotIn('nsg_moveit_backend', names)
        self.assertNotIn('tensorrt_yolo', names)
        self.assertEqual(params['/publish_camera_stand/object_id'], 'camera_stand')
        self.assertEqual(len(params['/publish_camera_stand/parts']), 4)
        self.assertFalse(params['/color_sorting_task/auto_start'])
        self.assertFalse(params['/color_sorting_task/auto_move_to_observation'])
        self.assertTrue(params['/color_sorting_task/continuous_sorting'])
        self.assertEqual(params['/color_sorting_task/target_cache_min_observations'], 8)
        self.assertEqual(params['/color_sorting_task/queue_empty_min_frames'], 5)
        self.assertEqual(params['/color_sorting_task/queue_reserved_max_age'], 120.)
        self.assertEqual(params['/color_sorting_task/minimum_gripper_height'], .06)
        self.assertEqual(params['/color_sorting_task/inspire_open_tolerance'], 5)
        self.assertEqual(params['/ultralytics_yolo/confidence'], .60)
        self.assertEqual(params['/grasp_geometry/minimum_probability'], .60)
        self.assertEqual(params['/color_sorting_task/inspire_force'], 200)
        self.assertEqual(params['/color_sorting_task/inspire_force_by_class/can'], 250)
        self.assertEqual(params['/color_sorting_task/inspire_vision_timeout'], 3.)
        self.assertEqual(params['/color_sorting_task/inspire_min_closure'], 50)
        self.assertEqual(params['/color_sorting_task/inspire_max_drift'], 30)
        self.assertTrue(params['/color_sorting_task/inspire_verify_vision'])
        self.assertFalse(params['/color_sorting_task/inspire_hold'])
        self.assertEqual(params['/color_sorting_task/minimum_grasp_overlap'], 0.)
        self.assertEqual(params['/color_sorting_task/queue_tf_wait_timeout'], .15)
        self.assertLessEqual(params['/color_sorting_task/queue_tf_wait_timeout'],
                             params['/color_sorting_task/queue_frame_max_age'])

    def test_real_can_can_opt_in_to_nsg_with_stock_execution(self):
        config = resolve('eye_to_hand_can_sorting_real.launch', 'use_nsg:=true',
                         'nsg_device:=cuda', 'nsg_time_scale:=1.25', 'rviz:=false')
        params = {key: value.value for key, value in config.params.items()}
        names = {node.name for node in config.nodes}
        self.assertTrue({'move_group', 'nsg_moveit_bridge', 'nsg_moveit_backend'} <= names)
        self.assertEqual(params['/move_group/default_planning_pipeline'], 'ompl')
        self.assertEqual(params['/move_group/planning_pipelines/nsg/planning_plugin'],
                         'nsg_rrt_minimal/NSGPlanner')
        self.assertEqual(params['/move_group/disable_capabilities'], '')
        self.assertEqual(params['/move_group/nsg_execute_action'], '/nsg/execute_trajectory')
        self.assertEqual(params['/color_sorting_task/planning_pipeline'], 'nsg')
        self.assertEqual(params['/color_sorting_task/planner_id'], 'NSG-RRT-Connect')
        self.assertEqual(params['/nsg_moveit_backend/device'], 'cuda')
        self.assertEqual(params['/nsg_moveit_backend/time_scale'], 1.25)
        self.assertTrue(params['/nsg_moveit_backend/compact_trajectory'])
        self.assertTrue(params['/nsg_moveit_backend/neural_bridge'])
        self.assertFalse(params['/nsg_moveit_backend/dense_trajectory_record'])
        self.assertFalse(params['/color_sorting_task/auto_start'])
        self.assertFalse(params['/color_sorting_task/auto_move_to_observation'])

        reused = resolve('eye_to_hand_can_sorting_real.launch', 'use_nsg:=true', 'start_robot:=false')
        self.assertFalse({'move_group', 'nsg_moveit_bridge', 'nsg_moveit_backend'} &
                         {node.name for node in reused.nodes})
        self.assertEqual(reused.params['/color_sorting_task/planning_pipeline'].value, 'nsg')

    def test_real_yolo_tensorrt_feeds_the_existing_depth_geometry(self):
        for launch in ('eye_to_hand_can_sorting_real.launch', 'eye_to_hand_yolo_sorting_real.launch'):
            with self.subTest(launch=launch):
                config = resolve(launch, 'yolo_engine:=/tmp/gc-yolo.engine', 'yolo_gpu_device:=1',
                                 'start_robot:=false', 'start_camera:=false', 'start_gripper:=false')
                names = {node.name for node in config.nodes}
                params = {key: value.value for key, value in config.params.items()}
                self.assertNotIn('ultralytics_yolo', names)
                self.assertIn('tensorrt_yolo', names)
                self.assertEqual(params['/tensorrt_yolo/engine_path'], '/tmp/gc-yolo.engine')
                self.assertEqual(params['/tensorrt_yolo/gpu_device'], 1)
                self.assertEqual(params['/tensorrt_yolo/confidence'], .60)
                self.assertEqual(params['/grasp_geometry/minimum_probability'], .60)
                self.assertEqual(params['/tensorrt_yolo/image_topic'], '/camera/color/image_raw')
                self.assertEqual(params['/tensorrt_yolo/annotated_image_topic'], '/sorting/debug_image')
                self.assertEqual(params['/tensorrt_yolo/detections_topic'],
                                 params['/grasp_geometry/boxes_topic'])
                self.assertEqual(params['/grasp_geometry/detections_topic'], '/sorting/detections')
                self.assertEqual(params['/grasp_geometry/aligned_depth_topic'],
                                 '/camera/aligned_depth_to_color/image_raw')

    def test_real_can_reuses_hardware_and_keeps_observation_and_obstacles(self):
        config = resolve('eye_to_hand_can_sorting_real.launch',
                         'start_robot:=false', 'start_camera:=false',
                         'start_gripper:=false', 'rviz:=false')
        params = {key: value.value for key, value in config.params.items()}
        self.assertFalse(any(node.type in ('aubo_hw_node', 'move_group', 'robot_state_publisher')
                             for node in config.nodes))
        self.assertEqual(params['/grasp_geometry/camera_info_topic'], '/camera/color/camera_info')
        self.assertEqual(params['/color_sorting_task/observation_named_target'], 'real_sort_ready')
        self.assertEqual(params['/color_sorting_task/finish_named_target'], 'real_observe')
        self.assertEqual(params['/color_sorting_task/place_targets/can'], [-.42, -.3375])
        self.assertEqual(params['/color_sorting_task/sort_classes'], ['bottle', 'can', 'box'])
        self.assertEqual(params['/color_sorting_task/minimum_place_z'], .18)
        for category in ('bottle', 'can', 'box'):
            self.assertEqual(params['/color_sorting_task/place_targets/'+category],
                             params['/publish_sorting_containers/place_targets/'+category])
        self.assertTrue(any(node.type == 'publish_sorting_containers.py' for node in config.nodes))
        self.assertTrue(params['/color_sorting_task/continuous_sorting'])
        self.assertEqual(params['/color_sorting_task/minimum_cartesian_fraction'], 1.0)
        self.assertEqual(params['/real_sorting_table/object_id'], 'sorting_table')
        self.assertEqual(len(params['/publish_camera_stand/parts']), 4)
        table = params['/real_sorting_table/parts'][0]
        center = params['/color_sorting_task/table_center']
        size = params['/color_sorting_task/table_size']
        margin = params['/color_sorting_task/table_collision_margin']
        self.assertEqual(table['center'], center)
        for actual, expected in zip(table['size'], [size[0]+2*margin, size[1]+2*margin, size[2]]):
            self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(center[2]+size[2]/2, params['/color_sorting_task/table_z'])

    def test_real_cell_can_start_rqt_without_enabling_automatic_motion(self):
        config = resolve('eye_to_hand_can_sorting_real.launch', 'rqt:=true',
                         'start_robot:=false', 'start_camera:=false', 'start_gripper:=false')
        self.assertTrue(any(node.package == 'aubo_sorting_rqt' and node.type == 'sorting_panel'
                            for node in config.nodes))
        params = {key: value.value for key, value in config.params.items()}
        self.assertFalse(params['/color_sorting_task/auto_start'])
        self.assertFalse(params['/color_sorting_task/auto_move_to_observation'])

    def test_observation_override_keeps_the_measured_finish_pose_and_explicit_start(self):
        for launch in ('eye_to_hand_can_sorting_real.launch', 'eye_to_hand_yolo_sorting_real.launch'):
            with self.subTest(launch=launch):
                config = resolve(launch, 'observation_named_target:=real_observe', 'rviz:=false')
                params = {key: value.value for key, value in config.params.items()}
                self.assertEqual(params['/color_sorting_task/observation_named_target'], 'real_observe')
                self.assertEqual(params['/color_sorting_task/finish_named_target'], 'real_observe')
                self.assertFalse(params['/color_sorting_task/auto_start'])
                self.assertFalse(params['/color_sorting_task/auto_move_to_observation'])

    def test_sorting_box_is_optional_and_passes_through_yolo_entry(self):
        default = resolve('sorting_real.launch', 'rviz:=false')
        self.assertFalse(any(node.type == 'publish_sorting_box.py' for node in default.nodes))
        configured = resolve('eye_to_hand_yolo_sorting_real.launch', 'rviz:=false',
                             'publish_sorting_box:=true', 'start_robot:=false')
        self.assertTrue(any(node.package == 'aubo_planning' and node.type == 'publish_sorting_box.py'
                            for node in configured.nodes))
        params = {key: value.value for key, value in configured.params.items()}
        self.assertEqual(params['/publish_sorting_box/object_id'], 'sorting_box')
        self.assertEqual(params['/publish_sorting_box/outer_size'], [.30, .24, .12])
        self.assertFalse(params['/color_sorting_task/auto_start'])

    def test_default_is_real_and_waits_for_explicit_motion(self):
        config = resolve()
        nodes = {(node.package, node.type) for node in config.nodes}
        params = {key: value.value for key, value in config.params.items()}

        self.assertIn(('aubo_ros_control', 'aubo_hw_node'), nodes)
        self.assertIn(('inspire_gripper', 'inspire_gripper'), nodes)
        self.assertIn(('aubo_sorting_core', 'sorting_task_cpp'), nodes)
        self.assertFalse(any(node.package == 'gazebo_ros' for node in config.nodes))
        self.assertEqual(params['/color_sorting_task/gripper_backend'], 'inspire')
        self.assertFalse(params['/color_sorting_task/use_grasp_attachment'])
        self.assertFalse(params['/color_sorting_task/auto_start'])
        self.assertFalse(params['/color_sorting_task/auto_move_to_observation'])
        self.assertEqual(params['/color_sorting_task/velocity_scaling'], 0.6)
        self.assertEqual(params['/color_sorting_task/acceleration_scaling'], 0.4)
        self.assertEqual(params['/grasp_geometry/camera_info_topic'],
                         '/camera/color/camera_info')
        self.assertEqual(params['/color_sorting_task/sort_classes'],
                         ['red', 'green', 'blue'])

    def test_yolo_and_external_drivers(self):
        config = resolve('sorting_real.launch', 'detector:=yolo', 'start_camera:=false',
                         'start_gripper:=false', 'rviz:=false')
        params = {key: value.value for key, value in config.params.items()}
        self.assertEqual(params['/color_sorting_task/sort_classes'], ['can'])
        self.assertEqual(params['/ultralytics_yolo/input_mode'], 'topic')
        self.assertFalse(any(node.package == 'inspire_gripper' for node in config.nodes))
        self.assertFalse(any(node.package == 'realsense2_camera' for node in config.nodes))

    def test_four_d435i_modes_have_matching_topics_and_tf(self):
        for mount, camera in [('eye_in_hand', 'camera'),
                              ('eye_to_hand', 'camera')]:
            for detector, classes in [('color', ['red', 'green', 'blue']),
                                      ('yolo', ['bottle', 'can', 'box'] if mount == 'eye_to_hand' else ['can'])]:
                name = f'{mount}_{detector}_sorting_real.launch'
                with self.subTest(launch=name):
                    config = resolve(name, 'camera_serial_no:=D435I_TEST_SERIAL')
                    params = {key: value.value for key, value in config.params.items()}
                    node_names = {node.name for node in config.nodes}

                    self.assertEqual(params['/grasp_geometry/camera_mount'], mount)
                    self.assertEqual(params['/grasp_geometry/camera_info_topic'],
                                     f'/{camera}/color/camera_info')
                    self.assertEqual(params['/grasp_geometry/aligned_depth_topic'],
                                     f'/{camera}/aligned_depth_to_color/image_raw')
                    self.assertEqual(params['/color_sorting_task/sort_classes'], classes)
                    self.assertEqual(params[f'/{camera}/realsense2_camera/serial_no'],
                                     'D435I_TEST_SERIAL')
                    for stream in ('enable_color', 'enable_depth', 'align_depth'):
                        self.assertTrue(params[f'/{camera}/realsense2_camera/{stream}'])
                    self.assertFalse(params[f'/{camera}/realsense2_camera/publish_tf'])
                    self.assertEqual('eye_to_hand_calibration_tf' in node_names,
                                     mount == 'eye_to_hand')
                    self.assertEqual('hand_camera_link' in params['/robot_description'],
                                     mount == 'eye_in_hand')
                    for pose in ('observe', 'work_ready', 'down'):
                        self.assertIn(f'group_state name="{pose}"',
                                      params['/robot_description_semantic'])
                    if mount == 'eye_to_hand':
                        self.assertEqual(params['/eye_to_hand_calibration_tf/child_frame'],
                                         'camera_color_optical_frame')
                    self.assertEqual('ultralytics_yolo' in node_names, detector == 'yolo')


if __name__ == '__main__':
    unittest.main()
