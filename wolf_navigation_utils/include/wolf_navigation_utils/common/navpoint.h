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

  void updateGoalFeedback(const visualization_msgs::InteractiveMarkerFeedbackConstPtr &feedback);
  void updateGoal(const move_base_msgs::MoveBaseGoal &goal);

  void setUpdateConnectionsCallback(boost::function<void()> f);

  void createDeleteMenuEntry(const interactive_markers::MenuHandler::FeedbackCallback& f);
  void createTimerMenuEntry();
  void createSaveMapMenuEntry(const interactive_markers::MenuHandler::FeedbackCallback& f);
  void createLoadMapMenuEntry(const interactive_markers::MenuHandler::FeedbackCallback& f);
  void createSelectMapMenuEntry(const interactive_markers::MenuHandler::FeedbackCallback& f, const std::vector<std::string>& maps);

  void toggleSaveMapOnReach();
  void toggleLoadMapOnReach();
  bool isSaveMapOnReachOn() const;
  bool isLoadMapOnReachOn() const;

  std::string getSelectedMap() const;

  void mapSelectionCallback(const visualization_msgs::InteractiveMarkerFeedbackConstPtr& feedback);
  void setSelectedMap(uint32_t entry_id);

private:

  void createInteractiveMarker(const move_base_msgs::MoveBaseGoal& goal, const std_msgs::ColorRGBA &color);

  void updateMarkerColor();

  std::string name_;
  int id_;
  double pause_time_;
  move_base_msgs::MoveBaseGoal goal_;
  std_msgs::ColorRGBA color_;
  bool movable_;
  bool menu_;

  bool save_map_on_reach_;
  bool load_map_on_reach_;
  std::string selected_map_;

  visualization_msgs::InteractiveMarker interactive_marker_;
  std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_marker_server_;
  interactive_markers::MenuHandler menu_handler_;

  boost::function<void()> update_connections_fun_;

  interactive_markers::MenuHandler::EntryHandle save_map_entry_;
  interactive_markers::MenuHandler::EntryHandle load_map_entry_;
  std::vector<interactive_markers::MenuHandler::EntryHandle> T_entries_;

  std::map<interactive_markers::MenuHandler::EntryHandle, std::string> map_menu_entries_;
};

#endif
