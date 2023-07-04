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
#include <tf2/utils.h>

#include <interactive_markers/interactive_marker_server.h>
#include <interactive_markers/menu_handler.h>

#include <string>
#include <memory>

inline double getGoalYaw(const move_base_msgs::MoveBaseGoal& goal)
{
  tf2::Quaternion q;
  tf2::fromMsg(goal.target_pose.pose.orientation,q);
  tf2::Matrix3x3 mat(q);
  tf2Scalar roll, pitch, yaw;
  mat.getEulerYPR(yaw,pitch,roll);
  return yaw;
}

inline double getPoseYaw(const geometry_msgs::Pose& pose)
{
  tf2::Quaternion q;
  tf2::fromMsg(pose.orientation,q);
  tf2::Matrix3x3 mat(q);
  tf2Scalar roll, pitch, yaw;
  mat.getEulerYPR(yaw,pitch,roll);
  return yaw;
}

inline void yawToPose(const double& yaw, geometry_msgs::Pose& pose)
{
  tf2::Quaternion q;
  q.setRPY(0.0,0.0,yaw);
  pose.orientation.w = q.w();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
}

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

  void createTimerMenuEntry();

  void updateGoal(const visualization_msgs::InteractiveMarkerFeedbackConstPtr &feedback);

  void updateLines(boost::function<void()> f);

private:

  void createInteractiveMarker(const visualization_msgs::Marker& marker);

  visualization_msgs::Marker createMarker(const unsigned int& id, const move_base_msgs::MoveBaseGoal& navpoint, const std_msgs::ColorRGBA &color);

  std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_marker_server_;

  std::string name_;
  int id_;
  move_base_msgs::MoveBaseGoal goal_;
  interactive_markers::MenuHandler menu_handler_;
  visualization_msgs::InteractiveMarker interactive_marker_;
  std::vector<interactive_markers::MenuHandler::EntryHandle> T_entries_;
  double pause_time_;
  bool movable_;
  bool menu_;

  boost::function<void() > update_lines_fun_;
};

#endif
