cmake_minimum_required(VERSION 3.1)
project(task_homing)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  pluginlib
  sensor_msgs
  task_interface
  wolf_navigation_utils
)

find_package(rt_gui_ros QUIET)

if(${rt_gui_ros_FOUND})
    message(STATUS "Found rt_gui_ros, creating interfaces for ${PROJECT_NAME}")
    add_definitions(-DRT_GUI)
else()
    message(STATUS "rt_gui_ros not found.")
endif()

###################################
## catkin specific configuration ##
###################################
catkin_package(
  CATKIN_DEPENDS
    roscpp
    pluginlib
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

add_library(task_homing
  src/task_homing.cpp
)
target_link_libraries(task_homing ${catkin_LIBRARIES} ${rt_gui_ros_LIBRARIES})


#############
## Install ##
#############

# install nodes
install(TARGETS task_homing
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY params/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/params
  PATTERN ".svn" EXCLUDE)

install(FILES task_homing_plugins.xml
DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
