cmake_minimum_required(VERSION 3.0.2)
project(aubo_sorting_core)

add_compile_options(-std=c++11 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  actionlib_msgs
  aubo_perception
  control_msgs
  dynamic_reconfigure
  geometry_msgs
  inspire_gripper
  message_generation
  moveit_core
  moveit_msgs
  moveit_ros_planning_interface
  roscpp
  rospy
  sensor_msgs
  shape_msgs
  std_msgs
  std_srvs
  tf
  tf2_eigen
  trajectory_msgs
  urdf
)

find_package(aubo_moveit_config REQUIRED)
generate_dynamic_reconfigure_options(cfg/SortingTask.cfg)
add_message_files(FILES ExperimentAudit.msg)
generate_messages(DEPENDENCIES moveit_msgs std_msgs)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES color_sorting_task
  CATKIN_DEPENDS
    actionlib
    actionlib_msgs
    aubo_perception
    control_msgs
    dynamic_reconfigure
    geometry_msgs
    inspire_gripper
    message_runtime
    moveit_core
    moveit_msgs
    moveit_ros_planning_interface
    roscpp
    rospy
    sensor_msgs
    shape_msgs
    std_msgs
    std_srvs
    tf
    tf2_eigen
    trajectory_msgs
    urdf
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(color_sorting_task
  src/sorting_task.cpp
  src/task_parameters.cpp
  src/target_tracking.cpp
  src/instance_tracking.cpp
  src/workspace_manager.cpp
  src/direct_place.cpp
  src/motion_executor.cpp
  src/timeout_preview.cpp
  src/grasp_attachment.cpp
  src/payload_collision.cpp
  src/pick_place.cpp
  src/task_utils.cpp
  src/experiment_events.cpp
  src/experiment_planning.cpp
)
add_dependencies(color_sorting_task ${PROJECT_NAME}_gencfg ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(color_sorting_task ${catkin_LIBRARIES})
target_include_directories(color_sorting_task PRIVATE ${aubo_moveit_config_INCLUDE_DIRS})

add_executable(sorting_task_cpp src/sorting_task_node.cpp)
add_dependencies(sorting_task_cpp ${PROJECT_NAME}_gencfg ${catkin_EXPORTED_TARGETS})
target_link_libraries(sorting_task_cpp color_sorting_task ${catkin_LIBRARIES})

# Backward-compatible executable for existing rosrun commands and custom launch files.
add_executable(color_sorting_task_cpp src/sorting_task_node.cpp)
target_compile_definitions(color_sorting_task_cpp PRIVATE
  AUBO_SORTING_NODE_NAME="color_sorting_task_cpp")
add_dependencies(color_sorting_task_cpp ${PROJECT_NAME}_gencfg ${catkin_EXPORTED_TARGETS})
target_link_libraries(color_sorting_task_cpp color_sorting_task ${catkin_LIBRARIES})

catkin_install_python(PROGRAMS
  scripts/color_sorting_task.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS color_sorting_task sorting_task_cpp color_sorting_task_cpp
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(FILES README.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(timeout_preview_test test/timeout_preview_test.cpp)
  if(TARGET timeout_preview_test)
    add_dependencies(timeout_preview_test ${catkin_EXPORTED_TARGETS})
    target_link_libraries(timeout_preview_test ${catkin_LIBRARIES})
  endif()
  catkin_add_gtest(cartesian_timing_test test/cartesian_timing_test.cpp)
  if(TARGET cartesian_timing_test)
    target_include_directories(cartesian_timing_test PRIVATE ${aubo_moveit_config_INCLUDE_DIRS})
    target_link_libraries(cartesian_timing_test ${catkin_LIBRARIES})
  endif()
  catkin_add_gtest(transfer_choice_test test/transfer_choice_test.cpp)
  if(TARGET transfer_choice_test)
    target_link_libraries(transfer_choice_test ${catkin_LIBRARIES})
  endif()
  catkin_add_gtest(payload_collision_test test/payload_collision_test.cpp)
  if(TARGET payload_collision_test)
    add_dependencies(payload_collision_test ${catkin_EXPORTED_TARGETS})
    target_link_libraries(payload_collision_test ${catkin_LIBRARIES})
  endif()
  catkin_add_gtest(completion_counts_test test/completion_counts_test.cpp)
  catkin_add_gtest(instance_queue_test test/instance_queue_test.cpp)
  catkin_add_gtest(occlusion_geometry_test test/occlusion_geometry_test.cpp)
  catkin_add_gtest(height_recovery_test test/height_recovery_test.cpp)
  catkin_add_gtest(placement_height_test test/placement_height_test.cpp)
  catkin_add_gtest(gripper_height_test test/gripper_height_test.cpp)
  catkin_add_gtest(object_support_test test/object_support_test.cpp)
  catkin_add_gtest(observation_tf_test test/observation_tf_test.cpp)
  if(TARGET observation_tf_test)
    target_link_libraries(observation_tf_test ${catkin_LIBRARIES})
  endif()
  catkin_add_nosetests(test)
endif()
