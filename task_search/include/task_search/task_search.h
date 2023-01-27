/*
 * Copyright (C) 2022 Fabio Amadio
 * Author: Fabio Amadio
 * email:  fabioamadio93@gmail.com
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>
 *
*/

#ifndef TASK_SEARCH_H
#define TASK_SEARCH_H

#include <task_interface/task_interface.h>

#include <wolf_navigation_utils/costmap/costmap_client.h>

#include <std_msgs/ColorRGBA.h>
#include <visualization_msgs/MarkerArray.h>
// #include <actionlib/client/simple_action_client.h>

#include <pluginlib/class_list_macros.h>
#include <pluginlib/class_loader.h>

#include <geometry_msgs/PolygonStamped.h>
#include <costmap_converter/costmap_converter_interface.h>


namespace task_search {

class TaskSearch : public task_interface::Task
{

public:

  const std::string CLASS_NAME = "ArtifactsSearch";

  typedef std::shared_ptr<TaskSearch> Ptr;

  TaskSearch();
  virtual ~TaskSearch() override;

  virtual void init(unsigned int priority, task_interface::TaskManager* task_manager, const std::string& task_name = "task_search") override;

  void costmapCallback(const nav_msgs::OccupancyGridConstPtr& msg);

  void costmapUpdateCallback(const map_msgs::OccupancyGridUpdateConstPtr& update);

protected:

  virtual void onIdle() override;
  virtual void onPaused() override;
  virtual void onRunning() override;
  virtual void onFinished() override;

  virtual void entryIdle() override;
  virtual void entryPaused() override;
  virtual void entryRunning() override;
  virtual void entryFinished() override;

private:
  
  bool goalOnBlacklist(const geometry_msgs::Point& point);

  void publishAsMarker(const std::vector<geometry_msgs::PolygonStamped>& polygonStamped, ros::Publisher& marker_pub);
  void publishAsMarker(const std::vector<geometry_msgs::Point>& points, ros::Publisher& marker_pub);
  void publishAsMarker(const costmap_converter::ObstacleArrayMsg& obstacles, ros::Publisher& marker_pub);
  void publishSingleMarker(const geometry_msgs::Point& point_goal, ros::Publisher& marker_pub);
  void publishTwoMarkers(const geometry_msgs::Point& point_1, const geometry_msgs::Point& point_2, ros::Publisher& marker_pub);

  void saveExploredMap(std::string mapname);

  std::shared_ptr<tf::TransformListener> tf_listener_;

  std::vector<geometry_msgs::Point> centroids_;
  std::vector<geometry_msgs::Point> centroid_blacklist_;
  geometry_msgs::Point prev_goal_;
  double prev_distance_;
  ros::Time last_progress_;
  ros::Duration progress_timeout_;
  size_t last_markers_count_;

  ros::Publisher marker_array_publisher_;

  bool wait_new_goal_ {true};

  std_msgs::ColorRGBA blue_;
  std_msgs::ColorRGBA red_;
  std_msgs::ColorRGBA green_;

  std::string map_name_;

  wolf_navigation_utils::Costmap2DClient::Ptr costmap_client_;

  // actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> move_base_client_;

  pluginlib::ClassLoader<costmap_converter::BaseCostmapToPolygons> converter_loader_;
  boost::shared_ptr<costmap_converter::BaseCostmapToPolygons> converter_;

  ros::Subscriber costmap_sub_;
  ros::Subscriber costmap_update_sub_;
  ros::Publisher obstacle_pub_;
  ros::Publisher polygon_pub_;
  ros::Publisher centroid_pub_;
  ros::Publisher current_goal_pub_;

  // parameters
  double planner_frequency_;
  bool visualize_;
  int occupied_min_value_;
  double centroid_radius_;
  std::mutex mtx_;

};

} // namespace

PLUGINLIB_EXPORT_CLASS(task_search::TaskSearch, task_interface::Task)

#endif

