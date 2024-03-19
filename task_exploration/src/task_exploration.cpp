#include "task_exploration/task_exploration.h"
#include <task_interface/task_manager.h>

#include <wolf_navigation_utils/common/map_saver.h>

using namespace wolf_navigation_utils;
using namespace task_interface;

namespace task_exploration
{

  void TaskExploration::init(const ros::NodeHandle &nh, unsigned int priority, TaskManager *task_manager, const std::string &task_name)
  {

    Task::init(nh, priority, task_manager, task_name);

    tf_listener_.reset(new tf::TransformListener(ros::Duration(10.0)));
    last_markers_count_ = 0;
    prev_distance_      = 0.0;
    use_bfs_            = false;
    map_name_           = "map";
    save_path_          = "/tmp";

    // Colors definition
    blue_.r  = 0;
    blue_.g  = 0;
    blue_.b  = 1.0;
    red_.r   = 1.0;
    red_.g   = 0;
    red_.b   = 0;
    green_.r = 0;
    green_.g = 1.0;
    green_.b = 0;
    blue_.a = green_.a = red_.a = 1.0;

    double timeout;
    nh_.param("progress_timeout", timeout, 30.0);
    progress_timeout_ = ros::Duration(timeout);
    nh_.param("use_bfs", use_bfs_, false);
    double min_frontier_size;
    nh_.param("potential_scale", potential_scale_, 1e-3);
    nh_.param("gain_scale", gain_scale_, 1.0);
    nh_.param("min_frontier_size", min_frontier_size, 0.5);
    nh_.param("visualize", visualize_, false);
    nh_.param("save_map_to", map_name_);
    nh_.param("save_path", save_path_, save_path_);

    costmap_client_ = std::make_shared<Costmap2DClient>(nh_, tf_listener_.get());

    if(use_bfs_)
      ROS_INFO("[TaskExploration] Use BFS algorithm");
    else
      ROS_INFO("[TaskExploration] Use DFS algorithm");

    search_ = FrontierSearch(costmap_client_->getCostmap(),
                             potential_scale_, gain_scale_,
                             min_frontier_size, use_bfs_);

    marker_array_publisher_ = nh_.advertise<visualization_msgs::MarkerArray>("frontiers", 10);

#ifdef RT_GUI
    if (spawn_interface_)
      rt_gui::RtGuiClient::getIstance().addText(getTaskName(), std::string("save_map_to"), map_name_, boost::bind(&TaskExploration::saveExploredMap, this, _1), false);
#endif
  }

  TaskExploration::~TaskExploration()
  {
  }

  void TaskExploration::onIdle()
  {
  }

  void TaskExploration::onPaused()
  {
  }

  void TaskExploration::onRunning()
  {
    auto robot_pose = costmap_client_->getRobotPose();

    move_base_msgs::MoveBaseGoal goal;
    double goal_distance;

    auto frontiers = search_.searchFrom(robot_pose.position);
    if (frontiers.empty())
    {
      ROS_INFO("[TaskExploration] No more frontiers left to explore");
      setTrigger(state_t::FINISHED);
      return;
    }

    // publish frontiers as visualization markers
    if (visualize_)
      visualizeFrontiers(frontiers);

    // find the FIRST non-blacklisted frontier
    auto frontier = std::find_if_not(frontiers.begin(), frontiers.end(), [this](const Frontier &f)
                                     { return goalOnBlacklist(f.centroid); });
    if (frontier == frontiers.end())
    {
      ROS_INFO("[TaskExploration] No more reachable frontiers left to explore");
      setTrigger(state_t::FINISHED);
      return;
    }

    ros::Time current_time = ros::Time::now();

    // send goal to move_base if we have something new to pursue
    goal.target_pose.pose.position = frontier->centroid;
    goal.target_pose.pose.orientation.w = 1.;
    goal.target_pose.header.frame_id = costmap_client_->getGlobalFrameID();
    goal.target_pose.header.stamp = current_time;

    goal_distance = frontier->min_distance;

    // time out if we are not making any progress
    if (task_manager_->isGoalChanged() || goal_distance < prev_distance_)
    {
      // we have a different goal or we made some progress
      last_progress_ = current_time;
      prev_distance_ = goal_distance;
    }

    // set the current goal without blacklisting
    goal_ = goal;
    pause_time_ = 0.0;
  }

  void TaskExploration::onFinished()
  {
  }

  void TaskExploration::entryIdle()
  {
    goals_blacklist_.clear();
  }

  void TaskExploration::entryPaused()
  {
  }

  void TaskExploration::entryRunning()
  {
  }

  void TaskExploration::entryFinished()
  {
    saveExploredMap(map_name_);
  }

  bool TaskExploration::goalOnBlacklist(const move_base_msgs::MoveBaseGoal &goal, const double &radius)
  {
    // check if a goal is on the blacklist for goals that we're pursuing
    for (auto &current_goal : goals_blacklist_)
    {
      if (dist(current_goal, goal) <= radius)
        return true;
    }
    return false;
  }

  bool TaskExploration::goalOnBlacklist(const geometry_msgs::Point &goal)
  {
    constexpr static size_t tolerace = 5;
    costmap_2d::Costmap2D *costmap2d = costmap_client_->getCostmap();

    // check if a goal is on the blacklist for goals that we're pursuing
    for (auto &current_goal : goals_blacklist_)
    {
      double x_diff = fabs(goal.x - current_goal.target_pose.pose.position.x);
      double y_diff = fabs(goal.y - current_goal.target_pose.pose.position.y);

      if (x_diff < tolerace * costmap2d->getResolution() &&
          y_diff < tolerace * costmap2d->getResolution())
        return true;
    }
    return false;
  }

  bool TaskExploration::goalOnBlacklist(const move_base_msgs::MoveBaseGoal &goal)
  {
    return goalOnBlacklist(goal.target_pose.pose.position);
  }

  void TaskExploration::visualizeFrontiers(const std::vector<Frontier> &frontiers)
  {
    visualization_msgs::MarkerArray markers_msg;
    std::vector<visualization_msgs::Marker> &markers = markers_msg.markers;
    visualization_msgs::Marker m;

    m.header.frame_id = costmap_client_->getGlobalFrameID();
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
    for (auto &frontier : frontiers)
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

  void TaskExploration::saveExploredMap(std::string mapname)
  {
    int threshold_occupied = 65;
    int threshold_free = 25;
    MapSaver map_saver(mapname, save_path_, threshold_occupied, threshold_free);

    while (!map_saver.mapSaved() && ros::ok())
      ros::spinOnce();

    ROS_INFO("[TaskExploration] Explored map saved to %s", std::string(save_path_ + "/" + mapname).c_str());
  }

} // namespace
