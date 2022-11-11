cmake_minimum_required(VERSION 3.1)
project(wolf_navigation)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  pluginlib
  std_msgs
  nav_msgs
  actionlib
  actionlib_msgs
  interactive_markers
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
    pluginlib
  INCLUDE_DIRS include
  LIBRARIES wolf_navigation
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

#add_library(wolf_navigation_waypoints
#  src/tasks/task.cpp
#  src/tasks/navpoint.cpp
#  src/tasks/waypoints/waypoints.cpp
#  src/tasks/waypoints/task_waypoints.cpp
#)
#target_link_libraries(wolf_navigation_waypoints ${catkin_LIBRARIES} ${rt_gui_LIBRARIES})
#
add_library(wolf_navigation
  src/tasks/task.cpp
  src/tasks/navpoint.cpp
)
target_link_libraries(wolf_navigation ${catkin_LIBRARIES} ${rt_gui_LIBRARIES})

add_executable(task_manager_node
  src/task_manager.cpp
  src/task_manager_node.cpp
)
target_link_libraries(task_manager_node wolf_navigation ${catkin_LIBRARIES})


#############
## Install ##
#############

# install nodes
install(TARGETS wolf_navigation task_manager_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY media/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/media)


install(DIRECTORY params/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/params
  PATTERN ".svn" EXCLUDE)

install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
