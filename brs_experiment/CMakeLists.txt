cmake_minimum_required(VERSION 3.10)
project(brs_experiment)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()
find_package(yaml-cpp REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs interactive_markers message_generation
  nav_msgs pluginlib pocket_planner_core roscpp rviz std_msgs std_srvs
  sandbox_msgs tf2 tf2_geometry_msgs visualization_msgs)
add_message_files(FILES PathEvent.msg Trajectory.msg TrajectoryPoint.msg)
add_service_files(FILES SetObjectPose.srv)
generate_messages(DEPENDENCIES std_msgs)
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES brs_experiment_common common_math common_util scene_core
            visualization_plot scene_visualizer trajectory_player
            footprint_visualizer body_history_visualizer swept_area_visualizer
            trajectory_playback_visualizer
  CATKIN_DEPENDS geometry_msgs interactive_markers message_runtime nav_msgs
                 pluginlib pocket_planner_core roscpp
                 rviz sandbox_msgs std_msgs tf2 tf2_geometry_msgs
                 visualization_msgs)
include_directories(include include/common/math ${catkin_INCLUDE_DIRS})

add_library(common_math
  common/math/aabox2d.cc common/math/box2d.cc common/math/line_segment2d.cc
  common/math/math_utils.cc common/math/polygon2d.cc common/math/vec2d.cc)
add_library(common_util common/util/color.cc)
target_link_libraries(common_util common_math)
add_library(scene_core scene/scenario_manager.cpp scene/scene_snapshot.cpp
  scene/scene_storage.cpp scene/scene_recorder.cpp
  scene/mocap_scene_provider.cpp)
target_link_libraries(scene_core common_math yaml-cpp ${catkin_LIBRARIES})

add_library(visualization_plot visualize/visualization_plot.cpp)
target_link_libraries(visualization_plot common_math common_util ${catkin_LIBRARIES})
add_library(scene_visualizer visualize/scene_visualizer.cpp)
target_link_libraries(scene_visualizer visualization_plot scene_core ${catkin_LIBRARIES})
add_library(trajectory_player visualize/trajectory_player.cpp)
target_link_libraries(trajectory_player common_math ${catkin_LIBRARIES})
add_library(footprint_visualizer visualize/footprint_visualizer.cpp)
target_link_libraries(footprint_visualizer visualization_plot ${catkin_LIBRARIES})
add_library(body_history_visualizer visualize/body_history_visualizer.cpp)
target_link_libraries(body_history_visualizer visualization_plot common_math ${catkin_LIBRARIES})
add_library(swept_area_visualizer visualize/swept_area_visualizer.cpp)
target_link_libraries(swept_area_visualizer visualization_plot common_math ${catkin_LIBRARIES})
add_library(trajectory_playback_visualizer visualize/trajectory_playback_visualizer.cpp)
target_link_libraries(trajectory_playback_visualizer trajectory_player
  footprint_visualizer body_history_visualizer swept_area_visualizer
  scene_visualizer ${catkin_LIBRARIES})
add_library(locked_top_down_ortho_view_controller
  visualize/locked_top_down_ortho_view_controller.cpp
  visualize/planner_overlay_display.cpp)
target_link_libraries(locked_top_down_ortho_view_controller
  ${catkin_LIBRARIES} Qt5::Widgets)

add_library(brs_experiment_common src/scene_io.cpp src/path_processing.cpp
  src/time_parameterization.cpp src/visualization_adapter.cpp)
target_link_libraries(brs_experiment_common common_math yaml-cpp ${catkin_LIBRARIES})
add_dependencies(brs_experiment_common ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS})

add_executable(simulation_node src/simulation_node.cpp)
target_link_libraries(simulation_node scene_core scene_visualizer ${catkin_LIBRARIES})
add_dependencies(simulation_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_executable(planning_node src/planning_node.cpp)
target_link_libraries(planning_node brs_experiment_common scene_core
  scene_visualizer trajectory_playback_visualizer ${catkin_LIBRARIES})
add_dependencies(planning_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_executable(scene_recorder_node src/scene_recorder_node.cpp)
target_link_libraries(scene_recorder_node scene_core ${catkin_LIBRARIES})
add_dependencies(scene_recorder_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_executable(experiment_node src/experiment_node.cpp)
target_link_libraries(experiment_node brs_experiment_common yaml-cpp ${catkin_LIBRARIES})
add_dependencies(experiment_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_library(real_vehicle_execution
  execution/real_vehicle_experiment_manager.cpp
  execution/real_vehicle_logger.cpp)
target_link_libraries(real_vehicle_execution scene_core common_math
  ${catkin_LIBRARIES})
add_dependencies(real_vehicle_execution ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS})
add_executable(real_vehicle_node src/real_vehicle_node.cpp)
target_link_libraries(real_vehicle_node brs_experiment_common
  real_vehicle_execution scene_core scene_visualizer
  swept_area_visualizer yaml-cpp
  ${catkin_LIBRARIES})
add_dependencies(real_vehicle_node ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS})

catkin_install_python(PROGRAMS scene/scripts/keyboard_editor.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(TARGETS brs_experiment_common common_math common_util scene_core
  visualization_plot scene_visualizer trajectory_player footprint_visualizer
  body_history_visualizer swept_area_visualizer trajectory_playback_visualizer
  locked_top_down_ortho_view_controller simulation_node planning_node
  scene_recorder_node experiment_node real_vehicle_execution real_vehicle_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY config launch rviz scenes results
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES rviz_plugin_description.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
