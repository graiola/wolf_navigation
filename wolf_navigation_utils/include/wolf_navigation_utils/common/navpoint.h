#ifndef WOLF_NAVIGATION_UTILS_NAVPOINT_H
#define WOLF_NAVIGATION_UTILS_NAVPOINT_H

#include <ros/ros.h>
#include <ros/time.h>
#include <std_msgs/ColorRGBA.h>
#include <visualization_msgs/Marker.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <move_base_msgs/MoveBaseGoal.h>
#include <move_base_msgs/MoveBaseAction.h>

#include <interactive_markers/interactive_marker_server.h>
#include <interactive_markers/menu_handler.h>

#include <string>
#include <memory>

class Navpoint
{

public:

  typedef std::shared_ptr<Navpoint> Ptr;

  Navpoint(const unsigned int& id, const move_base_msgs::MoveBaseGoal& goal, std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_marker_server,
           const std::string& name = "navpoint", const double& color_r = 0.0, const double& color_g = 0.0, const double& color_b = 1.0, const bool& movable = true, const bool& menu = true);

  visualization_msgs::InteractiveMarker getInteractiveMarker();

  const std::string& getName();

  const int &getId();

  const double &getPauseTime();

  const move_base_msgs::MoveBaseGoal& getGoal();

  void setPauseTime(const double& time);

  void createDeleteMenuEntry(const interactive_markers::MenuHandler::FeedbackCallback &f);

  void createSaveMapMenuEntry(const interactive_markers::MenuHandler::FeedbackCallback &f);

  void createTimerMenuEntry();

  void updateGoalFeedback(const visualization_msgs::InteractiveMarkerFeedbackConstPtr &feedback);

  void updateGoal(const move_base_msgs::MoveBaseGoal &goal);

  void setUpdateConnectionsCallback(boost::function<void()> f);

  bool isSaveMapOnReachOn() const;

  void toggleSaveMapOnReach();

private:

  void createInteractiveMarker(const move_base_msgs::MoveBaseGoal& goal, const std_msgs::ColorRGBA &color);

  std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_marker_server_;

  std::string name_;
  int id_;
  move_base_msgs::MoveBaseGoal goal_;
  interactive_markers::MenuHandler menu_handler_;
  visualization_msgs::InteractiveMarker interactive_marker_;
  std::vector<interactive_markers::MenuHandler::EntryHandle> T_entries_;
  interactive_markers::MenuHandler::EntryHandle save_map_entry_;
  double pause_time_;
  bool movable_;
  bool menu_;
  bool save_map_on_reach_;

  std_msgs::ColorRGBA color_;

  boost::function<void() > update_connections_fun_;
};

#endif
