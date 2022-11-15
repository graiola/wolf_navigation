cmake_minimum_required(VERSION 3.1)
project(wolf_waypoints)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  pluginlib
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

add_library(wolf_waypoints
  src/waypoints.cpp
  src/task_waypoints.cpp
)
target_link_libraries(wolf_waypoints ${catkin_LIBRARIES} ${rt_gui_LIBRARIES})


#############
## Install ##
#############

# install nodes
install(TARGETS wolf_waypoints
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(FILES wolf_waypoints_plugins.xml
DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
