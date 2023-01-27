#include "task_search/task_search.h"
#include <task_interface/task_manager.h>

#include <wolf_navigation_utils/common/map_saver.h>

using namespace wolf_navigation_utils;
using namespace task_interface;

namespace task_search
{

TaskSearch::TaskSearch() 
: converter_loader_("costmap_converter", "costmap_converter::BaseCostmapToPolygons")
{
  // load converter plugin from parameter server, otherwise set default
  std::string converter_plugin = "costmap_converter::CostmapToPolygonsDBSMCCH";
  // std::string converter_plugin = "costmap_converter::CostmapToPolygonsDBSConcaveHull";
  nh_.param("converter_plugin", converter_plugin, converter_plugin);


  try
  {
    converter_ = converter_loader_.createInstance(converter_plugin);
  }
  catch(const pluginlib::PluginlibException& ex)
  {
    ROS_ERROR_NAMED(CLASS_NAME,"The plugin failed to load for some reason. Error: %s", ex.what());
    ros::shutdown();
  }

  ROS_INFO_STREAM_NAMED(CLASS_NAME,"Standalone costmap converter:" << converter_plugin << " loaded.");
  
}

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

  nh_.param("visualize", visualize_, true);

  costmap_client_ = std::make_shared<Costmap2DClient>(nh_, tf_listener_.get());

  double timeout;
  nh_.param("progress_timeout", timeout, 10.0);
  progress_timeout_ = ros::Duration(timeout);

  // std::string costmap_topic = "/artifacts_search/artifacts_costmap/costmap";
  std::string costmap_topic = "/move_base/global_costmap/costmap";
  nh_.param("costmap_topic", costmap_topic, costmap_topic);

  // std::string costmap_update_topic = "/artifacts_search/artifacts_costmap/costmap_updates";
  std::string costmap_update_topic = "/move_base/global_costmap/costmap_updates";
  nh_.param("costmap_update_topic", costmap_update_topic, costmap_update_topic);

  std::string obstacles_topic = "costmap_obstacles";
  nh_.param("obstacles_topic", obstacles_topic, obstacles_topic);

  std::string polygon_marker_topic = "costmap_polygon_markers";
  nh_.param("polygon_marker_topic", polygon_marker_topic, polygon_marker_topic);

  std::string centroid_marker_topic = "costmap_centroid_markers";
  nh_.param("centroid_marker_topic", centroid_marker_topic, centroid_marker_topic);

   std::string goal_centroid_topic = "goal_centroid_marker";
  nh_.param("goal_centroid_marker", goal_centroid_topic, goal_centroid_topic);

  std::string centroid_radius = "centroid_radius";
  nh_.param("centroid_radius", centroid_radius_, 2.0); // [m]


  costmap_sub_ = nh_.subscribe(costmap_topic, 1, &TaskSearch::costmapCallback, this);
  costmap_update_sub_ = nh_.subscribe(costmap_update_topic, 1, &TaskSearch::costmapUpdateCallback, this);
  obstacle_pub_ = nh_.advertise<costmap_converter::ObstacleArrayMsg>(obstacles_topic, 1000);
  polygon_pub_ = nh_.advertise<visualization_msgs::Marker>(polygon_marker_topic, 1000);
  centroid_pub_ = nh_.advertise<visualization_msgs::Marker>(centroid_marker_topic, 1000);
  current_goal_pub_ = nh_.advertise<visualization_msgs::Marker>(goal_centroid_topic, 1000);

  occupied_min_value_ = 100;
  nh_.param("occupied_min_value", occupied_min_value_, occupied_min_value_);

  std::string odom_topic = "/odom";
  nh_.param("odom_topic", odom_topic, odom_topic);

  if (converter_)
  { 
    nh_.setParam("cluster_max_distance", 0.4);             // maximum distance to neighbors [m] (default: 0.4)
    nh_.setParam("cluster_min_pts", 2);                    // minimum number of points that define a cluster (default: 2)
    nh_.setParam("cluster_max_pts", 30);                   // maximum number of points that define a cluster (default: 30)

    converter_->setOdomTopic(odom_topic);
    converter_->initialize(nh_);
    converter_->setCostmap2D(costmap_client_->getCostmap());
  }

  // ROS_INFO_NAMED(CLASS_NAME,"Artifacts search in stand-by");


  // #ifdef RT_GUI
  // if(spawn_interface_ && rt_gui::RtGuiClient::getIstance().isInitialized())
  //   rt_gui::RtGuiClient::getIstance().addText(getTaskName(),std::string("save_map_to"),map_name_,boost::bind(&TaskSearch::saveExploredMap,this,_1),false);
  // #endif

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
    // ROS_INFO_NAMED(CLASS_NAME, "Blacklist size:");
    // std::cout << centroid_blacklist_.size() << "\n";
    // ROS_INFO_NAMED(CLASS_NAME, "Centroid size:");
    // std::cout << centroids_.size() << "\n";

    mtx_.lock();

    if (centroids_.empty()) {
        ROS_INFO_NAMED(CLASS_NAME,"No more occupied spaces left to explore");
        stop();
      }
    
    // auto pose = costmap_client_->getRobotPose();
    // // get closest centroid not on the black list
    // double min_dist = 10000.0; // Dummy value
    // double current_dist = 0.0;
    // int min_idx = -1;
    // for(unsigned int i=0; i < centroids_.size(); i++)
    // {
    //   current_dist = dist(centroids_[i],pose.position);
    //   if(!goalOnBlacklist(centroids_[i]) && current_dist <= min_dist)
    //   {
    //     min_dist = current_dist;
    //     min_idx = i;
    //   }
    // }
    // if(min_idx == -1)
    // {
    //   stop();
    // }
    // geometry_msgs::Point target_position = centroids_[min_idx];

    // time out if we are not making any progress
    // bool same_goal = task_manager_->isGoalChanged();
    // if (!same_goal || prev_distance_ > min_dist) {
    //   // we have different goal or we made some progress
    //   last_progress_ = ros::Time::now();
    //   prev_distance_ = min_dist;
    // }
    // // black list if we've made no progress for a long time
    // if (ros::Time::now() - last_progress_ > progress_timeout_) {
    //   centroid_blacklist_.push_back(target_position);
    //   ROS_INFO_NAMED(CLASS_NAME,"No progress made");
    //   ROS_INFO_NAMED(CLASS_NAME,"Adding current goal to black list");
    //   // ROS_INFO_NAMED(CLASS_NAME, "Blacklist size:");
    //   // std::cout << centroid_blacklist_.size() << "\n";
    //   // ROS_INFO_NAMED(CLASS_NAME, "Centroid size:");
    //   // std::cout << centroids_.size() << "\n";

    //   wait_new_goal_ = true;
    //   reset = true;
    // }

    // black list if the goal was reached or aborted
    // if (same_goal && task_manager_->isGoalReached())
    // { 
    //   centroid_blacklist_.push_back(prev_goal_);
    //   ROS_INFO_NAMED(CLASS_NAME, "Blacklist size:");
    //   std::cout << centroid_blacklist_.size() << "\n";
    //   ROS_INFO_NAMED(CLASS_NAME, "Centroid size:");
    //   std::cout << centroids_.size() << "\n";

    //   wait_new_goal_ = true;
    // }


    if (wait_new_goal_)
    {
      auto pose = costmap_client_->getRobotPose();
      // get closest centroid not on the black list
      double min_dist = 10000.0; // Dummy value
      double current_dist = 0.0;
      int min_idx = -1;
      for(unsigned int i=0; i < centroids_.size(); i++)
      {
        current_dist = dist(centroids_[i],pose.position);
        if(!goalOnBlacklist(centroids_[i]) && current_dist <= min_dist)
        {
          min_dist = current_dist;
          min_idx = i;
        }
      }
      if(min_idx == -1)
      {
        stop();
      }
      geometry_msgs::Point target_position = centroids_[min_idx];

      prev_goal_ = target_position;
      // send goal to move_base if we have something new to pursue
      move_base_msgs::MoveBaseGoal goal;

      // align the robot with the goal
      double yaw = 0.0;
      double xd, yd;
      yd = target_position.y-pose.position.y;
      xd = target_position.x-pose.position.x;
      yaw = std::atan2(yd,xd);
      tf2::Quaternion q;
      q.setRPY( 0., 0., yaw );
      goal.target_pose.pose.orientation.x = q.x();
      goal.target_pose.pose.orientation.y = q.y();
      goal.target_pose.pose.orientation.z = q.z();
      goal.target_pose.pose.orientation.w = q.w();

      double d = std::sqrt(xd*xd + yd*yd) - centroid_radius_;
      goal.target_pose.pose.position.x = d * std::cos(yaw) + pose.position.x;
      goal.target_pose.pose.position.y = d * std::sin(yaw) + pose.position.y;

      goal.target_pose.header.frame_id = costmap_client_->getGlobalFrameID();
      goal.target_pose.header.stamp = ros::Time::now();

      ROS_INFO_STREAM_NAMED(CLASS_NAME,"Send new exploration goal at (" << target_position.x << ", " << target_position.y << ", " << target_position.z <<")" );
      
      goal_ = goal;
      pause_time_ = 1.0;
      publishTwoMarkers(goal.target_pose.pose.position, target_position, current_goal_pub_);
      wait_new_goal_ = false;
    }  

    // black list if the goal was reached or aborted
    if (!wait_new_goal_ && (task_manager_->isGoalReached() || task_manager_->isGoalAborted()) )
    { 
      centroid_blacklist_.push_back(prev_goal_);
      ROS_INFO_STREAM_NAMED(CLASS_NAME,"Add previous goal to blacklist (" << prev_goal_.x << ", " << prev_goal_.y << ", " << prev_goal_.z <<")" );
      std::cout << goalOnBlacklist(prev_goal_) << std::endl;
      // ROS_INFO_NAMED(CLASS_NAME, "Blacklist size:");
      // std::cout << centroid_blacklist_.size() << "\n";

      wait_new_goal_ = true;
    }

    mtx_.unlock();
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



void TaskSearch::costmapCallback(const nav_msgs::OccupancyGridConstPtr& msg)
{
  ROS_INFO_ONCE_NAMED(CLASS_NAME,"Got first costmap callback. This message will be printed once");

  mtx_.lock();

  if (msg->info.width != costmap_client_->getCostmap()->getSizeInCellsX() || msg->info.height != costmap_client_->getCostmap()->getSizeInCellsY() || msg->info.resolution != costmap_client_->getCostmap()->getResolution())
  {
    ROS_INFO("New map format, resizing and resetting map...");
    costmap_client_->getCostmap()->resizeMap(msg->info.width, msg->info.height, msg->info.resolution, msg->info.origin.position.x, msg->info.origin.position.y);
  }
  else
  {
    costmap_client_->getCostmap()->updateOrigin(msg->info.origin.position.x, msg->info.origin.position.y);
  }

  for (std::size_t i=0; i < msg->data.size(); ++i)
  {
    unsigned int mx, my;
    costmap_client_->getCostmap()->indexToCells((unsigned int)i, mx, my);
    costmap_client_->getCostmap()->setCost(mx, my, msg->data[i] >= occupied_min_value_ ? 255 : 0 );
  }

  // convert
  converter_->updateCostmap2D();
  converter_->compute();

  mtx_.unlock();

  costmap_converter::ObstacleArrayConstPtr obstacles = converter_->getObstacles();

  if (!obstacles)
    return;

  // publish
  if(visualize_)
  {
    obstacle_pub_.publish(obstacles);
    publishAsMarker(*obstacles, polygon_pub_);
  }
}

void TaskSearch::costmapUpdateCallback(const map_msgs::OccupancyGridUpdateConstPtr& update)
{
  // ROS_INFO_NAMED(CLASS_NAME,"Costmap update callback.");
  unsigned int di = 0;

  mtx_.lock();

  for (unsigned int y = 0; y < update->height ; ++y)
  {
    for (unsigned int x = 0; x < update->width ; ++x)
    {
      costmap_client_->getCostmap()->setCost(x, y, update->data[di++] >= occupied_min_value_ ? 255 : 0 );
    }
  }

  // convert
  // TODO(roesmann): currently, the converter updates the complete costmap and not the part which is updated in this callback
  converter_->updateCostmap2D();
  converter_->compute();
  costmap_converter::ObstacleArrayConstPtr obstacles = converter_->getObstacles();

  const std::vector<costmap_converter::ObstacleMsg>& obstacle_vector = obstacles->obstacles;

  std::vector<geometry_msgs::Point> centroids;

  double avg_x, avg_y, avg_z;
  geometry_msgs::Point centroid;
  for(unsigned int i=0; i< obstacle_vector.size(); i++)
  {
    avg_x = avg_y = avg_z = 0.0;
    unsigned int n_points = obstacle_vector[i].polygon.points.size();

    for(unsigned int j=0; j< n_points; j++)
    {
      avg_x = obstacle_vector[i].polygon.points[j].x + avg_x;
      avg_y = obstacle_vector[i].polygon.points[j].y + avg_y;
      avg_z = obstacle_vector[i].polygon.points[j].z + avg_z;
    }
    centroid.x = avg_x/n_points;
    centroid.y = avg_y/n_points;
    centroid.z = avg_z/n_points;
    centroids.push_back(centroid);
  }

  if (!obstacles)
    return;

  // Merge the centroids
  if(centroids.size() > 2)
  {
    std::vector<geometry_msgs::Point>::iterator it_main, it_comp;
    geometry_msgs::Point tmp_point;
    it_main = centroids.begin();
    it_comp = centroids.begin()+1;
    while (it_main != centroids.end())
    {
      it_comp = it_main+1;
      while (it_comp != centroids.end())
      {
        //double x = (it_main->x - it_comp->x);
        //double y = (it_main->y - it_comp->y);
        //if(std::sqrt( x*x + y*y ) <= 1.5)
        if(dist(*it_main,*it_comp) <= centroid_radius_)
        {
          tmp_point.x = (it_main->x + it_comp->x)/2.0;
          tmp_point.y = (it_main->y + it_comp->y)/2.0;
          *it_main = tmp_point;
          it_comp = centroids.erase(it_comp);
        }
        else {
          ++it_comp;
        }
      }
      ++it_main;
    }
  }

  centroids_ = centroids;

  mtx_.unlock();

  // Publish
  if(visualize_)
  {
    obstacle_pub_.publish(obstacles);
    publishAsMarker(*obstacles, polygon_pub_);
    publishAsMarker(centroids, centroid_pub_);
  }
}



bool TaskSearch::goalOnBlacklist(const geometry_msgs::Point& goal)
{
  constexpr static size_t tolerace = 10;
  costmap_2d::Costmap2D* costmap2d = costmap_client_->getCostmap();

  // check if a goal is on the blacklist for goals that we're pursuing
  for (auto& current_goal : centroid_blacklist_) {
    double x_diff = fabs(goal.x - current_goal.x);
    double y_diff = fabs(goal.y - current_goal.y);

    if (std::sqrt(x_diff*x_diff + y_diff*y_diff) < 0.5)
      return true;
  }
  return false;

  // // check if a goal is on the blacklist for goals that we're pursuing
  // for (auto& current_goal : centroid_blacklist_) {
  //   double x_diff = fabs(goal.x - current_goal.x);
  //   double y_diff = fabs(goal.y - current_goal.y);

  //   if (x_diff < tolerace * costmap2d->getResolution() &&
  //       y_diff < tolerace * costmap2d->getResolution())
  //     return true;
  // }
  // return false;
}



void TaskSearch::publishAsMarker(const std::vector<geometry_msgs::Point>& points, ros::Publisher& marker_pub)
{
  visualization_msgs::Marker sphere_list;
  sphere_list.header.frame_id = costmap_client_->getGlobalFrameID();
  sphere_list.header.stamp = ros::Time::now();
  sphere_list.ns = "centroids";
  sphere_list.action = visualization_msgs::Marker::ADD;
  sphere_list.pose.orientation.w = 1.0;

  sphere_list.id = 0;
  sphere_list.type = visualization_msgs::Marker::SPHERE_LIST;

  sphere_list.scale.x = sphere_list.scale.y = sphere_list.scale.z = 0.3;

  for (std::size_t i=0; i<points.size(); ++i)
  {
    if(goalOnBlacklist(points[i]))
      sphere_list.colors.push_back(red_);
    else
      sphere_list.colors.push_back(green_);
    sphere_list.points.push_back(points[i]);
  }

  marker_pub.publish(sphere_list);
}

void TaskSearch::publishSingleMarker(const geometry_msgs::Point& point, ros::Publisher& marker_pub)
{
  visualization_msgs::Marker sphere_list;
  sphere_list.header.frame_id = costmap_client_->getGlobalFrameID();
  sphere_list.header.stamp = ros::Time::now();
  sphere_list.ns = "centroids";
  sphere_list.action = visualization_msgs::Marker::ADD;
  sphere_list.pose.orientation.w = 1.0;

  sphere_list.id = 0;
  sphere_list.type = visualization_msgs::Marker::SPHERE_LIST;

  sphere_list.scale.x = sphere_list.scale.y = sphere_list.scale.z = 0.3;

  sphere_list.colors.push_back(blue_);
  sphere_list.points.push_back(point);

  marker_pub.publish(sphere_list);
}

void TaskSearch::publishTwoMarkers(const geometry_msgs::Point& point1, const geometry_msgs::Point& point2, ros::Publisher& marker_pub)
{
  visualization_msgs::Marker sphere_list;
  sphere_list.header.frame_id = costmap_client_->getGlobalFrameID();
  sphere_list.header.stamp = ros::Time::now();
  sphere_list.ns = "centroids";
  sphere_list.action = visualization_msgs::Marker::ADD;
  sphere_list.pose.orientation.w = 1.0;

  sphere_list.id = 0;
  sphere_list.type = visualization_msgs::Marker::SPHERE_LIST;

  sphere_list.scale.x = sphere_list.scale.y = sphere_list.scale.z = 0.3;

  sphere_list.colors.push_back(blue_);
  sphere_list.points.push_back(point1);
  sphere_list.colors.push_back(green_);
  sphere_list.points.push_back(point2);

  marker_pub.publish(sphere_list);
}


void TaskSearch::publishAsMarker(const std::vector<geometry_msgs::PolygonStamped>& polygonStamped, ros::Publisher& marker_pub)
{
  visualization_msgs::Marker line_list;
  line_list.header.frame_id = costmap_client_->getGlobalFrameID();
  line_list.header.stamp = ros::Time::now();
  line_list.ns = "polygons";
  line_list.action = visualization_msgs::Marker::ADD;
  line_list.pose.orientation.w = 1.0;

  line_list.id = 0;
  line_list.type = visualization_msgs::Marker::LINE_LIST;

  line_list.scale.x = 0.1;
  line_list.color = green_;

  for (std::size_t i=0; i<polygonStamped.size(); ++i)
  {
    for (int j=0; j< (int)polygonStamped[i].polygon.points.size()-1; ++j)
    {
      geometry_msgs::Point line_start;
      line_start.x = polygonStamped[i].polygon.points[j].x;
      line_start.y = polygonStamped[i].polygon.points[j].y;
      line_list.points.push_back(line_start);
      geometry_msgs::Point line_end;
      line_end.x = polygonStamped[i].polygon.points[j+1].x;
      line_end.y = polygonStamped[i].polygon.points[j+1].y;
      line_list.points.push_back(line_end);
    }
    // close loop for current polygon
    if (!polygonStamped[i].polygon.points.empty() && polygonStamped[i].polygon.points.size() != 2 )
    {
      geometry_msgs::Point line_start;
      line_start.x = polygonStamped[i].polygon.points.back().x;
      line_start.y = polygonStamped[i].polygon.points.back().y;
      line_list.points.push_back(line_start);
      if (line_list.points.size() % 2 != 0)
      {
        geometry_msgs::Point line_end;
        line_end.x = polygonStamped[i].polygon.points.front().x;
        line_end.y = polygonStamped[i].polygon.points.front().y;
        line_list.points.push_back(line_end);
      }
    }
  }

  marker_pub.publish(line_list);
}

void TaskSearch::publishAsMarker(const costmap_converter::ObstacleArrayMsg& obstacles, ros::Publisher& marker_pub)
{
  visualization_msgs::Marker line_list;
  line_list.header.frame_id =  costmap_client_->getGlobalFrameID();
  line_list.header.stamp = ros::Time::now();
  line_list.ns = "polygons";
  line_list.action = visualization_msgs::Marker::ADD;
  line_list.pose.orientation.w = 1.0;

  line_list.id = 0;
  line_list.type = visualization_msgs::Marker::LINE_LIST;

  line_list.scale.x = 0.1;
  line_list.color = green_;

  for (const costmap_converter::ObstacleMsg& obstacle : obstacles.obstacles)
  {
    for (int j=0; j< (int)obstacle.polygon.points.size()-1; ++j)
    {
      geometry_msgs::Point line_start;
      line_start.x = obstacle.polygon.points[j].x;
      line_start.y = obstacle.polygon.points[j].y;
      line_list.points.push_back(line_start);
      geometry_msgs::Point line_end;
      line_end.x = obstacle.polygon.points[j+1].x;
      line_end.y = obstacle.polygon.points[j+1].y;
      line_list.points.push_back(line_end);
    }
    // close loop for current polygon
    if (!obstacle.polygon.points.empty() && obstacle.polygon.points.size() != 2 )
    {
      geometry_msgs::Point line_start;
      line_start.x = obstacle.polygon.points.back().x;
      line_start.y = obstacle.polygon.points.back().y;
      line_list.points.push_back(line_start);
      if (line_list.points.size() % 2 != 0)
      {
        geometry_msgs::Point line_end;
        line_end.x = obstacle.polygon.points.front().x;
        line_end.y = obstacle.polygon.points.front().y;
        line_list.points.push_back(line_end);
      }
    }
  }

  marker_pub.publish(line_list);
}


}  // namespace
