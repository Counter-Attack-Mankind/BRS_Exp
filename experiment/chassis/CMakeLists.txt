cmake_minimum_required(VERSION 2.8.3)
project(chassis)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-std=c++11>)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  roscpp
  rospy
  sandbox_msgs
)

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES chassis
#  CATKIN_DEPENDS geometry_msgs roscpp rospy
#  DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

## Declare a C++ executable
## With catkin_make all packages are built within a single CMake context
## The recommended prefix ensures that target names across packages don't collide
add_executable(chassis_command_guard_node src/chassis_command_guard.cpp)
add_executable(steering_limit_calibration_node
  src/steering_limit_calibration_node.cpp)
add_executable(${PROJECT_NAME}_node src/chassis_node.cpp)
target_compile_options(${PROJECT_NAME}_node PRIVATE -O0 -UNDEBUG)

## Rename C++ executable without prefix
## The above recommended prefix causes long target names, the following renames the
## target back to the shorter version for ease of user use
## e.g. "rosrun someones_pkg node" instead of "rosrun someones_pkg someones_pkg_node"
# set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME node PREFIX "")

## Add cmake target dependencies of the executable
## same as for the library above
add_dependencies(chassis_command_guard_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(steering_limit_calibration_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS})

## Specify libraries to link a library or executable target against
target_link_libraries(steering_limit_calibration_node
  ${catkin_LIBRARIES}
)
target_link_libraries(chassis_command_guard_node ${catkin_LIBRARIES})
# Use matching headers and implementation from the BME archive. Some
# workstations have only the system headers or a differently named library.
set(tiny_dir "${CMAKE_CURRENT_BINARY_DIR}/tinyproto-stable")
execute_process(COMMAND "${CMAKE_COMMAND}" -E tar xf
  "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/tinyproto.zip"
  WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}" RESULT_VARIABLE tiny_result)
if(NOT tiny_result EQUAL 0)
  message(FATAL_ERROR "Cannot extract bundled TinyProtocol")
endif()
add_subdirectory("${tiny_dir}" "${CMAKE_CURRENT_BINARY_DIR}/tiny_build")
target_include_directories(chassis_node BEFORE PRIVATE "${tiny_dir}/src")
target_link_libraries(chassis_node ${catkin_LIBRARIES} tinyproto)
