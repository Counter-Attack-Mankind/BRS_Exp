cmake_minimum_required(VERSION 2.8.3)
project(pure_pursuit)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  roslib
  sandbox_msgs
  std_msgs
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
#  LIBRARIES pure_pursuit
#  CATKIN_DEPENDS geometry_msgs nav_msgs roscpp roslib
#  DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## Declare a C++ executable
## With catkin_make all packages are built within a single CMake context
## The recommended prefix ensures that target names across packages don't collide
add_library(pure_pursuit_tracking_core src/tracking_core.cpp)
add_executable(${PROJECT_NAME}_node src/tracking_controller.cpp)

## Add cmake target dependencies of the executable
## same as for the library above
add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Specify libraries to link a library or executable target against
target_link_libraries(${PROJECT_NAME}_node
 pure_pursuit_tracking_core
 ${catkin_LIBRARIES}
)

if(CATKIN_ENABLE_TESTING)
  add_executable(tracking_core_test test/tracking_core_test.cpp)
  target_compile_options(tracking_core_test PRIVATE -UNDEBUG)
  target_link_libraries(tracking_core_test pure_pursuit_tracking_core)
  add_test(NAME pure_pursuit_tracking_core COMMAND tracking_core_test)
  add_custom_target(run_tests_pure_pursuit
    COMMAND $<TARGET_FILE:tracking_core_test>
    DEPENDS tracking_core_test
    COMMENT "Running pure_pursuit tracking core regression tests")
endif()

