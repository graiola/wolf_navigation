cmake_minimum_required(VERSION 3.0.2)
project(wolf_waypoints)

find_package(catkin REQUIRED COMPONENTS
    roscpp
    std_msgs
    geometry_msgs
    nav_msgs
    move_base
    actionlib
    interactive_markers
    )

find_package(rt_gui QUIET)

if(${rt_gui_FOUND})
    message("Found rt_gui, creating interfaces for wolf_waypoints.")
    add_definitions(-DRT_GUI)
else()
    message("rt_gui not found.")
endif()

catkin_package()

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${rt_gui_INCLUDE_DIRS}
)

add_executable(waypoints_node src/waypoints_node.cpp src/waypoints.cpp src/waypoint.cpp)
target_link_libraries(waypoints_node ${catkin_LIBRARIES} ${rt_gui_LIBRARIES})

install(TARGETS waypoints_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})

install(DIRECTORY media/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/media)
