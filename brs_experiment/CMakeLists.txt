cmake_minimum_required(VERSION 3.10)
project(brs_experiment)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()
find_package(yaml-cpp REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  brs_experiment_msgs geometry_msgs interactive_markers nav_msgs
  pocket_planner_core roscpp std_srvs visualization_msgs)
catkin_package(INCLUDE_DIRS include LIBRARIES brs_experiment_common
  CATKIN_DEPENDS brs_experiment_msgs geometry_msgs interactive_markers nav_msgs
                 pocket_planner_core roscpp std_srvs visualization_msgs)
include_directories(include ${catkin_INCLUDE_DIRS})
add_library(brs_experiment_common
  src/scene_io.cpp src/path_processing.cpp src/time_parameterization.cpp)
target_link_libraries(brs_experiment_common yaml-cpp ${catkin_LIBRARIES})
add_dependencies(brs_experiment_common ${catkin_EXPORTED_TARGETS})
add_executable(experiment_node src/experiment_node.cpp)
target_link_libraries(experiment_node brs_experiment_common yaml-cpp ${catkin_LIBRARIES})
add_dependencies(experiment_node ${catkin_EXPORTED_TARGETS})
add_executable(scene_editor_node src/scene_editor_node.cpp)
target_link_libraries(scene_editor_node brs_experiment_common yaml-cpp ${catkin_LIBRARIES})
add_dependencies(scene_editor_node ${catkin_EXPORTED_TARGETS})
install(TARGETS brs_experiment_common experiment_node scene_editor_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY config launch rviz scenes results
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
