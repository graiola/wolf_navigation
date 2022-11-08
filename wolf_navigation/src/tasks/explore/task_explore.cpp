#include "wolf_navigation/tasks/explore/task_explore.h"
#include "wolf_navigation/move_base_planner.h"

#include <iostream>

namespace wolf_navigation
{

TaskExplore::TaskExplore(unsigned int priority, MoveBasePlanner* move_base_planner, const std::string& task_name)
  :Task(priority,move_base_planner,task_name)
  ,private_nh_("~")
  ,tf_listener_(ros::Duration(10.0))
  ,prev_distance_(0)
  ,costmap_client_(private_nh_, relative_nh_, &tf_listener_)
  ,last_markers_count_(0)
{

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

  double timeout;
  private_nh_.param("progress_timeout", timeout, 30.0);
  progress_timeout_ = ros::Duration(timeout);

  double min_frontier_size;
  private_nh_.param("potential_scale", potential_scale_, 1e-3);
  private_nh_.param("gain_scale", gain_scale_, 1.0);
  private_nh_.param("min_frontier_size", min_frontier_size, 0.5);
  private_nh_.param("visualize", visualize_, false);

  search_ = frontier_exploration::FrontierSearch(costmap_client_.getCostmap(),
                                                 potential_scale_, gain_scale_,
                                                 min_frontier_size);

  marker_array_publisher_ = private_nh_.advertise<visualization_msgs::MarkerArray>("frontiers", 10);

  goals_pub_ = private_nh_.advertise<visualization_msgs::Marker>("goals", 10);

  #ifdef RT_GUI
  //rt_gui::RtGuiClient::getIstance().addBool(getTaskName(),std::string("Battery control"),&battery_control_);
  //rt_gui::RtGuiClient::getIstance().addLabel(getTaskName(),std::string("Battery level"),&battery_level_visual_);
  #endif
}

TaskExplore::~TaskExplore()
{
}

void TaskExplore::onIdle()
{
}

void TaskExplore::onPaused()
{
}

void TaskExplore::onRunning()
{
  // publish goals
  //if(visualize_)
  //  visualizeGoals();

  auto robot_pose = costmap_client_.getRobotPose();

  move_base_msgs::MoveBaseGoal goal;
  double goal_distance;

  auto frontiers = search_.searchFrom(robot_pose.position);
  if (frontiers.empty())
  {
    ROS_INFO("no more frontiers left to explore");
    setTrigger(state_t::FINISHED);
    return;
  }

  // publish frontiers as visualization markers
  if (visualize_)
    visualizeFrontiers(frontiers);

  // find FIRST non blacklisted frontier
  auto frontier = std::find_if_not(frontiers.begin(), frontiers.end(), [this](const frontier_exploration::Frontier& f)
  {
    return goalOnBlacklist(f.centroid);
  });
  if (frontier == frontiers.end())
  {
    ROS_INFO("no more reachable frontiers left to explore");
    setTrigger(state_t::FINISHED);
    return;
  }

  // send goal to move_base if we have something new to pursue
  goal.target_pose.pose.position = frontier->centroid;
  goal.target_pose.pose.orientation.w = 1.;
  goal.target_pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.target_pose.header.stamp = ros::Time::now();

  goal_distance = frontier->min_distance;

  // time out if we are not making any progress
  if (move_base_planner_->isGoalChanged() || prev_distance_ > goal_distance)
  {
    // we have different goal or we made some progress
    last_progress_ = ros::Time::now();
    prev_distance_ = goal_distance;
  }
  // black list if we've made no progress for a long time
  if (ros::Time::now() - last_progress_ > progress_timeout_)
  {
    goals_blacklist_.push_back(goal);
    ROS_INFO("adding current goal to black list");
  }

  goal_ = goal;
  pause_time_ = 0.0;

  //goals_.push_back(goal);
}

void TaskExplore::onFinished()
{
}

void TaskExplore::entryIdle()
{
}

void TaskExplore::entryPaused()
{
}

void TaskExplore::entryRunning()
{
}

void TaskExplore::entryFinished()
{
}

bool TaskExplore::goalOnBlacklist(const move_base_msgs::MoveBaseGoal& goal, const double& radius)
{
  // check if a goal is on the blacklist for goals that we're pursuing
  for (auto& current_goal : goals_blacklist_)
  {
    if (dist(current_goal,goal) <= radius)
      return true;
  }
  return false;
}

bool TaskExplore::goalOnBlacklist(const geometry_msgs::Point& goal)
{
  constexpr static size_t tolerace = 5;
  costmap_2d::Costmap2D* costmap2d = costmap_client_.getCostmap();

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

bool TaskExplore::goalOnBlacklist(const move_base_msgs::MoveBaseGoal& goal)
{
  return goalOnBlacklist(goal.target_pose.pose.position);
}

void TaskExplore::visualizeGoals()
{
  visualization_msgs::Marker sphere_list;
  sphere_list.header.frame_id = costmap_client_.getGlobalFrameID();
  sphere_list.header.stamp = ros::Time::now();
  sphere_list.ns = "goals";
  sphere_list.action = visualization_msgs::Marker::ADD;
  sphere_list.pose.orientation.w = 1.0;

  sphere_list.id = 0;
  sphere_list.type = visualization_msgs::Marker::SPHERE_LIST;

  sphere_list.scale.x = sphere_list.scale.y = sphere_list.scale.z = 0.3;

  for (std::size_t i=0; i<goals_.size(); ++i)
  {
    if(goalOnBlacklist(goals_[i]))
      sphere_list.colors.push_back(red_);
    else
      sphere_list.colors.push_back(green_);
    sphere_list.points.push_back(goals_[i].target_pose.pose.position);
  }

  goals_pub_.publish(sphere_list);
}

void TaskExplore::visualizeFrontiers(const std::vector<frontier_exploration::Frontier>& frontiers)
{
  visualization_msgs::MarkerArray markers_msg;
  std::vector<visualization_msgs::Marker>& markers = markers_msg.markers;
  visualization_msgs::Marker m;

  m.header.frame_id = costmap_client_.getGlobalFrameID();
  m.header.stamp = ros::Time::now();
  m.ns = "frontiers";
  m.scale.x = 1.0;
  m.scale.y = 1.0;
  m.scale.z = 1.0;
  m.color.r = 0;
  m.color.g = 0;
  m.color.b = 255;
  m.color.a = 255;
  // lives forever
  m.lifetime = ros::Duration(0);
  m.frame_locked = true;

  // weighted frontiers are always sorted
  double min_cost = frontiers.empty() ? 0. : frontiers.front().cost;

  m.action = visualization_msgs::Marker::ADD;
  size_t id = 0;
  for (auto& frontier : frontiers)
  {
    m.type = visualization_msgs::Marker::POINTS;
    m.id = int(id);
    m.pose.position = {};
    m.scale.x = 0.1;
    m.scale.y = 0.1;
    m.scale.z = 0.1;
    m.points = frontier.points;
    if (goalOnBlacklist(frontier.centroid))
      m.color = red_;
    else
      m.color = blue_;

    markers.push_back(m);
    ++id;
    m.type = visualization_msgs::Marker::SPHERE;
    m.id = int(id);
    m.pose.position = frontier.initial;
    m.pose.orientation.x = 0.0;
    m.pose.orientation.y = 0.0;
    m.pose.orientation.z = 0.0;
    m.pose.orientation.w = 1.0;
    // scale frontier according to its cost (costier frontiers will be smaller)
    double scale = std::min(std::abs(min_cost * 0.4 / frontier.cost), 0.5);
    m.scale.x = scale;
    m.scale.y = scale;
    m.scale.z = scale;
    m.points = {};
    m.color = green_;
    markers.push_back(m);
    ++id;
  }

  size_t current_markers_count = markers.size();

  // delete previous markers, which are now unused
  m.action = visualization_msgs::Marker::DELETE;
  for (; id < last_markers_count_; ++id)
  {
    m.id = int(id);
    markers.push_back(m);
  }

  last_markers_count_ = current_markers_count;
  marker_array_publisher_.publish(markers_msg);
}


}  // namespace
