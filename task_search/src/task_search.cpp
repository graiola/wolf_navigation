#include "task_search/task_search.h"
#include <task_interface/task_manager.h>

#include <wolf_navigation_utils/common/map_saver.h>

using namespace wolf_navigation_utils;
using namespace task_interface;

namespace task_search
{

void TaskSearch::init(unsigned int priority, TaskManager* task_manager, const std::string& task_name)
{

  Task::init(priority,task_manager,task_name);

  tf_listener_.reset(new tf::TransformListener(ros::Duration(10.0)));
  map_name_ = "map";

  // Colors definition
  blue_.r = 0;
  blue_.g = 0;
  blue_.b = 1.0;
  red_.r = 1.0;
  red_.g = 0;
  red_.b = 0;
  green_.r = 0;
  green_.g = 1.0;
  green_.b = 0;
  blue_.a = green_.a = red_.a = 1.0;

  nh_.param("visualize", visualize_, false);

  costmap_client_ = std::make_shared<Costmap2DClient>(nh_, tf_listener_.get());

  #ifdef RT_GUI
  if(spawn_interface_ && rt_gui::RtGuiClient::getIstance().isInitialized())
    rt_gui::RtGuiClient::getIstance().addText(getTaskName(),std::string("save_map_to"),map_name_,boost::bind(&TaskSearch::saveExploredMap,this,_1),false);
  #endif
}

TaskSearch::~TaskSearch()
{
}

void TaskSearch::onIdle()
{
}

void TaskSearch::onPaused()
{
}

void TaskSearch::onRunning()
{
  auto robot_pose = costmap_client_->getRobotPose();
  ROS_INFO("robot_pose x: ");
  ROS_INFO("%f", robot_pose.position.x);
}

void TaskSearch::onFinished()
{
}

void TaskSearch::entryIdle()
{
  ROS_INFO("Search entry idle");
}

void TaskSearch::entryPaused()
{
  ROS_INFO("Search entry paused");
}

void TaskSearch::entryRunning()
{
  ROS_INFO("Search entry running");
}

void TaskSearch::entryFinished()
{
  ROS_INFO("Search entry finished");
}

bool TaskSearch::goalOnBlacklist(const move_base_msgs::MoveBaseGoal& goal, const double& radius)
{
  // check if a goal is on the blacklist for goals that we're pursuing
  for (auto& current_goal : goals_blacklist_)
  {
    if (dist(current_goal,goal) <= radius)
      return true;
  }
  return false;
}

bool TaskSearch::goalOnBlacklist(const geometry_msgs::Point& goal)
{
  constexpr static size_t tolerace = 5;
  costmap_2d::Costmap2D* costmap2d = costmap_client_->getCostmap();

  // check if a goal is on the blacklist for goals that we're pursuing
  for (auto& current_goal : goals_blacklist_) {
    double x_diff = fabs(goal.x - current_goal.target_pose.pose.position.x);
    double y_diff = fabs(goal.y - current_goal.target_pose.pose.position.y);

    if (x_diff < tolerace * costmap2d->getResolution() &&
        y_diff < tolerace * costmap2d->getResolution())
      return true;
  }
  return false;
}

bool TaskSearch::goalOnBlacklist(const move_base_msgs::MoveBaseGoal& goal)
{
  return goalOnBlacklist(goal.target_pose.pose.position);
}

void TaskSearch::saveExploredMap(std::string mapname)
{
  std::string path = "/tmp/";
  int threshold_occupied = 65;
  int threshold_free = 25;
  MapSaver map_saver(mapname, path, threshold_occupied, threshold_free);

  while(!map_saver.mapSaved() && ros::ok())
    ros::spinOnce();

  ROS_INFO("Explored map saved to %s",std::string(path+mapname).c_str());
}


}  // namespace
