#ifndef WAYPOINTS_H
#define WAYPOINTS_H

#include <ros/ros.h>
#include <ros/time.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <actionlib/client/simple_action_client.h>
#include <mbf_msgs/MoveBaseGoal.h>
#include <tf2/utils.h>
#include <visualization_msgs/MarkerArray.h>

#include <deque>
#include <mutex>

#include "wolf_navigation_utils/common/navpoint.h"
#include "wolf_navigation_utils/common/common.h"

typedef mbf_msgs::MoveBaseGoal MoveBaseGoal;

class Waypoints
{

public:

  typedef std::shared_ptr<Waypoints> Ptr;

  Waypoints(const std::string &waypoints_topic = "/waypoints");

  ~Waypoints()  {}

  void addWaypoint(const MoveBaseGoal& waypoint, const double& pause_time = 0.0, const int& id = -1);

  void addWaypoint(const geometry_msgs::PoseStamped& waypoint, const double& pause_time = 0.0, const int& id = -1);

  void addWaypoint(const geometry_msgs::PointStamped& waypoint, const double& pause_time = 0.0, const int& id = -1);

  void addWaypoint(const geometry_msgs::TransformStamped& waypoint, const double& pause_time = 0.0, const int& id = -1);

  void addWaypointCallback(const geometry_msgs::PoseStamped& waypoint);

  MoveBaseGoal getCurrentWaypointGoal();

  int getCurrentWaypointId();

  void removeCurrentWaypoint();

  void removeWaypoint(const int &id);

  void removeAllWaypoints();

  void moveToNextWaypoint();

  unsigned int getNumberOfWaypoints();

  double getCurrentWaypointPauseTime();

  const std::deque<Navpoint::Ptr>& getWaypointsList();

  void setConnectEnds(const bool& connect);

  void updateConnections();

private:

  Navpoint *getWaypointById(const int& idx) const;

  Navpoint *getWaypoint(const int& list_id) const;

  unsigned int assignId();

  visualization_msgs::Marker createArrow(const int& id, const std::string& frame);

  std::deque<Navpoint::Ptr> list_;
  std::mutex mtx_;

  ros::NodeHandle nh_;

  std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_marker_server_;
  ros::Subscriber add_waypoint_sub_;
  ros::Publisher connections_pub_;

  bool connect_ends_;

};

#endif
