cmake_minimum_required(VERSION 3.1)
project(task_search)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  actionlib
  actionlib_msgs
  roscpp
  pluginlib
  std_msgs
  geometry_msgs
  nav_msgs
  map_msgs
  visualization_msgs
  move_base_msgs
  costmap_2d
  costmap_converter
  wolf_navigation_utils
  task_interface
)

find_package(rt_gui QUIET)

if(${rt_gui_FOUND})
    message(STATUS "Found rt_gui, creating interfaces for ${PROJECT_NAME}")
    add_definitions(-DRT_GUI)
else()
    message(STATUS "rt_gui not found.")
endif()

###################################
## catkin specific configuration ##
###################################
catkin_package(
  CATKIN_DEPENDS
    actionlib
    actionlib_msgs
    roscpp
    pluginlib
    std_msgs
    geometry_msgs
    nav_msgs
    map_msgs
    visualization_msgs
    move_base_msgs
    costmap_2d
    costmap_converter
    wolf_navigation_utils
    task_interface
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
  ${rt_gui_INCLUDE_DIRS}
  include
)

add_library(task_search
  src/task_search.cpp
)
target_link_libraries(task_search ${catkin_LIBRARIES} ${rt_gui_LIBRARIES})


#############
## Install ##
#############

# install nodes
install(TARGETS task_search
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY params/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/params
  PATTERN ".svn" EXCLUDE)

install(FILES task_search_plugins.xml
DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
