cmake_minimum_required(VERSION 3.0.2)
project(wolf_navigation_utils)

find_package(PkgConfig)
pkg_check_modules(EIGEN eigen3)
find_package(catkin REQUIRED COMPONENTS
    roscpp
    std_msgs
    geometry_msgs
    nav_msgs
    sensor_msgs
    urdf
    srdfdom
    tf2
    tf2_ros
    tf2_eigen
    message_filters
    costmap_2d
    costmap_converter
    interactive_markers
    pcl_conversions
    pcl_ros
    robot_localization
    wolf_controller_utils
    wolf_msgs
    actionlib
    move_base_msgs
    cv_bridge
    )

find_package(grid_map_msgs QUIET)
find_package(grid_map_ros QUIET)
find_package(grid_map_costmap_2d QUIET)
find_package(OpenCV QUIET)

catkin_package(
    INCLUDE_DIRS include
    LIBRARIES common_utils costmap_utils
    )

include_directories(
  include
  ${EIGEN_INCLUDE_DIRS}
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${grid_map_msgs_INCLUDE_DIRS}
  ${grid_map_ros_INCLUDE_DIRS}
  ${grid_map_costmap_2d_INCLUDE_DIRS}
)

# costmap library
add_library(costmap_utils src/costmap/costmap_client.cpp src/costmap/costmap_server.cpp)
target_link_libraries(costmap_utils ${catkin_LIBRARIES})

# utils library
add_library(common_utils src/common/navpoint.cpp src/common/map_saver.cpp src/common/gps_map_converter.cpp src/common/move_base_execution_controller.cpp)
target_link_libraries(common_utils ${catkin_LIBRARIES})

# map annotator node
if(${OpenCV_FOUND})
    message(STATUS "Found OpenCV, creating map_annotator_node for ${PROJECT_NAME}")
    add_executable(map_annotator_node src/nodes/map_annotator_node.cpp)
    target_link_libraries(map_annotator_node common_utils ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
    install(TARGETS map_annotator_node
      ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
      LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
      RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
    )
else()
    message(STATUS "OpenCV not found.")
endif()

# slope filter node
add_executable(slope_filter_node src/filters/slope_filter_node.cpp)
target_link_libraries(slope_filter_node ${catkin_LIBRARIES})

# pose publisher node
add_executable(pose_publisher_node src/nodes/pose_publisher_node.cpp)
target_link_libraries(pose_publisher_node ${catkin_LIBRARIES})

# obstalce avoidance node
add_executable(obstacle_avoidance_node src/nodes/obstacle_avoidance_node.cpp)
target_link_libraries(obstacle_avoidance_node ${catkin_LIBRARIES})

# odom to pose node
add_executable(odom_to_pose_node src/nodes/odom_to_pose_node.cpp)
target_link_libraries(odom_to_pose_node ${catkin_LIBRARIES})

# pointcloud merger node
add_executable(pointcloud_merger_node src/nodes/pointcloud_merger_node.cpp)
target_link_libraries(pointcloud_merger_node ${catkin_LIBRARIES})

# pcd reader node
add_executable(pcd_reader_node src/nodes/pcd_reader_node.cpp)
target_link_libraries(pcd_reader_node ${catkin_LIBRARIES})

# gridmap to costmap node
if(${grid_map_msgs_FOUND} AND ${grid_map_ros_FOUND} AND ${grid_map_costmap_2d_FOUND})
  message(STATUS "Found grid_map_msgs, creating traversability_gridmap_to_costmap_node for ${PROJECT_NAME}")
  add_executable(traversability_gridmap_to_costmap_node src/nodes/gridmap_to_costmap_node.cpp)
  target_link_libraries(traversability_gridmap_to_costmap_node ${catkin_LIBRARIES} ${grid_map_msgs_LIBRARIES} ${grid_map_ros_LIBRARIES} ${grid_map_costmap_2d_LIBRARIES})
      install(TARGETS traversability_gridmap_to_costmap_node
      ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
      LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
      RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
    )
else()
    message(STATUS "grid_map_msgs not found.")
endif()

install(TARGETS common_utils costmap_utils 
                slope_filter_node 
                pose_publisher_node 
                obstacle_avoidance_node 
                odom_to_pose_node
                pointcloud_merger_node
                pcd_reader_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  PATTERN ".svn" EXCLUDE)

install(DIRECTORY maps/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/maps
  PATTERN ".svn" EXCLUDE)

install(DIRECTORY media/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/media
  PATTERN ".svn" EXCLUDE)

install(DIRECTORY params/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/params
  PATTERN ".svn" EXCLUDE)

install(DIRECTORY rviz/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/rviz
  PATTERN ".svn" EXCLUDE)

install(
  DIRECTORY scripts/
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  USE_SOURCE_PERMISSIONS
  FILES_MATCHING PATTERN "*.sh"
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_move_base_execution_controller test/test_move_base_execution_controller.cpp)
  target_link_libraries(test_move_base_execution_controller common_utils ${catkin_LIBRARIES})
endif()
