cmake_minimum_required(VERSION 3.1)
project(task_interface)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  pluginlib
  std_msgs
  nav_msgs
  actionlib
  actionlib_msgs
  message_generation
  wolf_controller_utils
  wolf_navigation_utils
)

find_package(rt_gui_ros QUIET)

add_service_files(
  FILES
  TaskInfo.srv
  TaskName.srv
)

generate_messages()


if(${rt_gui_ros_FOUND})
    message(STATUS "Found rt_gui_ros, creating interfaces for task_interface.")
    add_definitions(-DRT_GUI)
else()
    message("rt_gui_ros not found.")
endif()


###################################
## catkin specific configuration ##
###################################
catkin_package(
  CATKIN_DEPENDS
    roscpp
    pluginlib
    wolf_controller_utils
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
  ${catkin_INCLUDE_DIRS}
  ${rt_gui_ros_INCLUDE_DIRS}
  include
)

add_library(task_interface
  src/task_interface.cpp
)
add_dependencies(task_interface ${task_interface_EXPORTED_TARGETS})
target_link_libraries(task_interface ${catkin_LIBRARIES} ${rt_gui_ros_LIBRARIES})

add_executable(task_manager_node
  src/task_manager.cpp
  src/task_manager_node.cpp
)
target_link_libraries(task_manager_node task_interface ${catkin_LIBRARIES})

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

install(DIRECTORY params/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/params
  PATTERN ".svn" EXCLUDE)

install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
