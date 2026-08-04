cmake_minimum_required(VERSION 3.1)
project(task_interface)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  tf2_ros
  pluginlib
  std_msgs
  std_srvs
  nav_msgs
  actionlib
  actionlib_msgs
  wolf_controller_utils
  wolf_navigation_utils
  wolf_msgs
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
    tf2_ros
    pluginlib
    std_srvs
    wolf_controller_utils
    wolf_navigation_utils
    wolf_msgs
  INCLUDE_DIRS include
  LIBRARIES task_interface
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

add_library(task_interface
  src/task_interface.cpp
)
target_link_libraries(task_interface ${catkin_LIBRARIES} ${rt_gui_ros_LIBRARIES})

add_executable(task_manager_node
  src/task_manager.cpp
  src/task_manager_node.cpp
)
target_link_libraries(task_manager_node task_interface ${catkin_LIBRARIES})

#############
## Testing ##
#############

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_task_manager test/test_task_manager.cpp src/task_manager.cpp)
  target_link_libraries(test_task_manager task_interface ${catkin_LIBRARIES})
endif()

#############
## Install ##
#############

catkin_install_python(PROGRAMS scripts/task_spawner.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# install nodes
install(TARGETS task_interface task_manager_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
