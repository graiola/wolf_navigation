cmake_minimum_required(VERSION 3.1)
project(task_exploration)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  pluginlib
  map_msgs
  costmap_2d
  costmap_converter
  wolf_navigation_utils
  wolf_navigation
)

find_package(rt_gui QUIET)

if(${rt_gui_FOUND})
    message("Found rt_gui, creating interfaces for ${PROJECT_NAME}")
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
    costmap_2d
    costmap_converter
    wolf_navigation_utils
    wolf_navigation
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

add_library(task_exploration
  src/costmap_client.cpp
  src/costmap_server.cpp
  src/frontier_search.cpp
  src/task_exploration.cpp
)
target_link_libraries(task_exploration ${catkin_LIBRARIES} ${rt_gui_LIBRARIES})


#############
## Install ##
#############

# install nodes
install(TARGETS task_exploration
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY params/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/params
  PATTERN ".svn" EXCLUDE)

install(FILES task_exploration_plugins.xml
DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
