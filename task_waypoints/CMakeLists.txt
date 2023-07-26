cmake_minimum_required(VERSION 3.1)
project(task_waypoints)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  pluginlib
  tf2_ros
  robot_localization
  task_interface
  wolf_controller_utils
  wolf_navigation_utils
  std_msgs
  message_generation
  message_runtime
)

## Find rt_gui quietly
find_package(rt_gui_ros QUIET)

if(${rt_gui_ros_FOUND})
    message(STATUS "Found rt_gui_ros, creating interfaces for ${PROJECT_NAME}")
    add_definitions(-DRT_GUI)
else()
    message(STATUS "rt_gui_ros not found.")
endif()

# Geographiclib installs FindGeographicLib.cmake to this non-standard location
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "/usr/share/cmake/geographiclib/")
find_package(GeographicLib REQUIRED)

add_message_files(FILES
    Waypoint.msg
)

add_service_files(
    FILES
    AddWaypoint.srv
    AddWaypoints.srv
)

generate_messages(
    DEPENDENCIES
    std_msgs
)

###################################
## catkin specific configuration ##
###################################
catkin_package(
  CATKIN_DEPENDS
    roscpp
    pluginlib
    robot_localization
    task_interface
    wolf_navigation_utils
)

###########
## Build ##
###########
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

## Specify additional locations of header files
include_directories(
  ${catkin_INCLUDE_DIRS}
  ${rt_gui_ros_INCLUDE_DIRS}
  include
)

add_library(task_waypoints
  src/waypoints.cpp
  src/task_waypoints.cpp
)
target_link_libraries(task_waypoints ${catkin_LIBRARIES} ${rt_gui_ros_LIBRARIES} yaml-cpp ${GeographicLib_LIBRARIES})
add_dependencies(task_waypoints ${task_waypoints_EXPORTED_TARGETS})


#############
## Install ##
#############

# install nodes
install(TARGETS task_waypoints
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY params/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/params
  PATTERN ".svn" EXCLUDE)

install(FILES task_waypoints_plugins.xml
DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
