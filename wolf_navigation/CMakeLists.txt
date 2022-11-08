cmake_minimum_required(VERSION 3.1)
project(wolf_navigation)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp

  std_msgs  # wolf_navigation
  nav_msgs  # wolf_navigation
  actionlib # wolf_navigation
  actionlib_msgs # wolf_navigation
  interactive_markers # wolf_navigation

  sensor_msgs # homing

  map_msgs # explore
  costmap_2d # explore
  costmap_converter # explore
  wolf_navigation_utils # explore
)

find_package(rt_gui QUIET)

if(${rt_gui_FOUND})
    message("Found rt_gui, creating interfaces for wolf_navigation.")
    add_definitions(-DRT_GUI)
else()
    message("rt_gui not found.")
endif()


###################################
## catkin specific configuration ##
###################################
catkin_package(
  CATKIN_DEPENDS
    roscpp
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

add_library(wolf_navigation_waypoints
  src/tasks/task.cpp
  src/tasks/navpoint.cpp
  src/tasks/waypoints/waypoints.cpp
  src/tasks/waypoints/task_waypoints.cpp
)
target_link_libraries(wolf_navigation_waypoints ${catkin_LIBRARIES} ${rt_gui_LIBRARIES})

add_library(wolf_navigation_homing
  src/tasks/task.cpp
  src/tasks/navpoint.cpp
  src/tasks/homing/task_homing.cpp
)
target_link_libraries(wolf_navigation_homing ${catkin_LIBRARIES} ${rt_gui_LIBRARIES})

add_library(wolf_navigation_explore
  src/tasks/task.cpp
  src/tasks/explore/costmap_client.cpp
  src/tasks/explore/frontier_search.cpp
  src/tasks/explore/task_explore.cpp
)
target_link_libraries(wolf_navigation_explore ${catkin_LIBRARIES} ${rt_gui_LIBRARIES})

add_executable(move_base_planner_node
  src/move_base_planner.cpp
  src/move_base_planner_node.cpp
)
target_link_libraries(move_base_planner_node wolf_navigation_waypoints wolf_navigation_explore wolf_navigation_homing ${catkin_LIBRARIES})


#############
## Install ##
#############

# install nodes
install(TARGETS wolf_navigation_waypoints wolf_navigation_homing wolf_navigation_explore move_base_planner_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY media/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/media)
