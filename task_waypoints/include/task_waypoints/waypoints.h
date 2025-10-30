#ifndef WAYPOINTS_H
#define WAYPOINTS_H

#include <ros/ros.h>
#include <ros/time.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base/move_base.h>
#include <tf2/utils.h>
#include <visualization_msgs/MarkerArray.h>

#include <deque>
#include <mutex>

#include "wolf_navigation_utils/common/navpoint.h"
#include "wolf_navigation_utils/common/common.h"

class Waypoints
{

public:

  typedef std::shared_ptr<Waypoints> Ptr;

  Waypoints(const std::string &waypoints_topic = "/waypoints", const std::string &maps_path = "/tmp", const std::string &name = "waypoint");

  ~Waypoints()  {}

  void addWaypoint(const move_base_msgs::MoveBaseGoal& waypoint, const double& pause_time = 0.0, const int& id = -1);

  void addWaypoint(const geometry_msgs::PoseStamped& waypoint, const double& pause_time = 0.0, const int& id = -1);

  void addWaypoint(const geometry_msgs::PointStamped& waypoint, const double& pause_time = 0.0, const int& id = -1);

  void addWaypoint(const geometry_msgs::TransformStamped& waypoint, const double& pause_time = 0.0, const int& id = -1);

  void addWaypointCallback(const geometry_msgs::PoseStamped& waypoint);

  move_base_msgs::MoveBaseGoal getCurrentWaypointGoal();

  int getCurrentWaypointId();

  void removeCurrentWaypoint();

  void removeWaypoint(const int &id);

  void removeAllWaypoints();

  void moveToNextWaypoint();

  unsigned int getNumberOfWaypoints();

  double getCurrentWaypointPauseTime();

  bool getCurrentWaypointMapSaveOption();

  bool getCurrentWaypointMapLoadOption();

  std::string getCurrentWaypointMapToLoad();

  const std::deque<Navpoint::Ptr>& getWaypointsList();

  void setConnectEnds(const bool& connect);

  void cleanupConnections();

  void updateConnections();

private:

  Navpoint *getWaypointById(const int& idx) const;

  Navpoint *getWaypoint(const int& list_id) const;

  void loadMap(const int &id);

  unsigned int assignId();

  visualization_msgs::Marker createArrow(const int& id, const std::string& frame);

  std::deque<Navpoint::Ptr> list_;
  std::mutex mtx_;

  ros::NodeHandle nh_;

  std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_marker_server_;
  ros::Subscriber add_waypoint_sub_;
  ros::Publisher connections_pub_;

  bool connect_ends_;

  std::string maps_path_;
  std::string name_;

};

#endif
