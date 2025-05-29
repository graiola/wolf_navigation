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
    prev_distance_ = 0.0;
    use_bfs_ = false;
    map_name_ = "map";
    save_path_ = "/tmp";

    // Colors
    blue_.r = 0; blue_.g = 0; blue_.b = 1.0;
    red_.r = 1.0; red_.g = 0; red_.b = 0;
    green_.r = 0; green_.g = 1.0; green_.b = 0;
    blue_.a = green_.a = red_.a = 1.0;

    double timeout;
    nh_.param("progress_timeout", timeout, 30.0);
    progress_timeout_ = ros::Duration(timeout);
    nh_.param("use_bfs", use_bfs_, false);
    nh_.param("potential_scale", potential_scale_, 1e-3);
    nh_.param("gain_scale", gain_scale_, 1.0);
    double min_frontier_size;
    nh_.param("min_frontier_size", min_frontier_size, 0.5);
    nh_.param("visualize", visualize_, false);
    nh_.param("save_map_to", map_name_);
    nh_.param("save_path", save_path_, save_path_);
    nh_.param("gamma", gamma_, 0.5);

    costmap_client_ = std::make_shared<Costmap2DClient>(nh_, tf_listener_.get());

    if (use_bfs_)
      ROS_INFO("[TaskExploration] Use BFS algorithm");
    else
      ROS_INFO("[TaskExploration] Use DFS algorithm");

    search_ = FrontierSearch(costmap_client_->getCostmap(),
                             potential_scale_, gain_scale_,
                             min_frontier_size, use_bfs_);
    search_.setGamma(gamma_);

    marker_array_publisher_ = nh_.advertise<visualization_msgs::MarkerArray>("frontiers", 10);

    // Subscribe to object heatmap
    heatmap_sub_ = nh_.subscribe("object_likelihood_map", 1, &TaskExploration::heatmapCallback, this);

#ifdef RT_GUI
    if (spawn_interface_)
      rt_gui::RtGuiClient::getIstance().addText(getTaskName(), std::string("save_map_to"), map_name_, boost::bind(&TaskExploration::saveExploredMap, this, _1), false);
#endif
  }

  TaskExploration::~TaskExploration() {}

  void TaskExploration::onIdle() {}
  void TaskExploration::onPaused() {}
  void TaskExploration::onFinished() {}
  void TaskExploration::entryIdle() { goals_blacklist_.clear(); }
  void TaskExploration::entryPaused() {}
  void TaskExploration::entryFinished() { saveExploredMap(map_name_); }
  void TaskExploration::entryRunning() {}

  void TaskExploration::onRunning()
  {
    auto robot_pose = costmap_client_->getRobotPose();
    move_base_msgs::MoveBaseGoal goal;
    double goal_distance;

    // Inject the latest object likelihood map if available
    if (heatmap_received_)
    {
      search_.setObjectLikelihoodMap(object_likelihood_map_);
    }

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
    goal.target_pose.pose.position = frontier->centroid;
    goal.target_pose.pose.orientation.w = 1.0;
    goal.target_pose.header.frame_id = costmap_client_->getGlobalFrameID();
    goal.target_pose.header.stamp = current_time;

    goal_distance = frontier->min_distance;

    if (task_manager_->isGoalChanged() || goal_distance < prev_distance_)
    {
      last_progress_ = current_time;
      prev_distance_ = goal_distance;
    }

    goal_ = goal;
    pause_time_ = 0.0;
  }

  bool TaskExploration::goalOnBlacklist(const geometry_msgs::Point &goal)
  {
    constexpr static size_t tolerance = 5;
    costmap_2d::Costmap2D *costmap2d = costmap_client_->getCostmap();

    for (auto &current_goal : goals_blacklist_)
    {
      double x_diff = fabs(goal.x - current_goal.target_pose.pose.position.x);
      double y_diff = fabs(goal.y - current_goal.target_pose.pose.position.y);

      if (x_diff < tolerance * costmap2d->getResolution() &&
          y_diff < tolerance * costmap2d->getResolution())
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
    m.lifetime = ros::Duration(0);
    m.frame_locked = true;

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
      m.color = goalOnBlacklist(frontier.centroid) ? red_ : blue_;
      markers.push_back(m);
      ++id;

      m.type = visualization_msgs::Marker::SPHERE;
      m.id = int(id);
      m.pose.position = frontier.initial;
      m.pose.orientation.w = 1.0;
      double scale = std::min(std::abs(min_cost * 0.4 / frontier.cost), 0.5);
      m.scale.x = m.scale.y = m.scale.z = scale;
      m.points = {};
      m.color = green_;
      markers.push_back(m);
      ++id;
    }

    // delete previous markers, which are now unused
    m.action = visualization_msgs::Marker::DELETE;
    for (; id < last_markers_count_; ++id)
    {
      m.id = int(id);
      markers.push_back(m);
    }

    last_markers_count_ = markers.size();
    marker_array_publisher_.publish(markers_msg);
  }

  void TaskExploration::saveExploredMap(std::string mapname)
  {
    int threshold_occupied = 65;
    int threshold_free = 25;
    MapSaver map_saver(mapname, save_path_, threshold_occupied, threshold_free);

    while (!map_saver.mapSaved() && ros::ok())
      ros::spinOnce();

    ROS_INFO("[TaskExploration] Explored map saved to %s", (save_path_ + "/" + mapname).c_str());
  }

  void TaskExploration::heatmapCallback(const nav_msgs::OccupancyGrid::ConstPtr &msg)
  {
    object_likelihood_map_.resize(msg->data.size());
    for (size_t i = 0; i < msg->data.size(); ++i)
    {
      object_likelihood_map_[i] = static_cast<float>(msg->data[i]) / 100.0f;
    }
    heatmap_received_ = true;
  }

} // namespace task_exploration
