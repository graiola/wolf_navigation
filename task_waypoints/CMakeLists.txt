cmake_minimum_required(VERSION 3.1)
project(task_waypoints)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  pluginlib
  std_srvs
  robot_localization
  task_interface
  wolf_controller_utils
  wolf_navigation_utils
  wolf_msgs
)

## Find rt_gui_ros quietly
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

###################################
## catkin specific configuration ##
###################################
catkin_package(
  CATKIN_DEPENDS
    roscpp
    pluginlib
    std_srvs
    robot_localization
    task_interface
    wolf_controller_utils
    wolf_navigation_utils
    wolf_msgs
)

###########
## Build ##
###########
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

## Specify additional locations of header files
include_directories(
  include
  ${CATKIN_DEVEL_PREFIX}/include
  ${catkin_INCLUDE_DIRS}
  ${rt_gui_ros_INCLUDE_DIRS}
)

add_library(task_waypoints
  src/waypoints.cpp
  src/task_waypoints.cpp
)
target_link_libraries(task_waypoints ${catkin_LIBRARIES} ${rt_gui_ros_LIBRARIES} yaml-cpp ${GeographicLib_LIBRARIES})


#############
## Install ##
#############

# install nodes
install(TARGETS task_waypoints
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(FILES task_waypoints_plugins.xml
DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
