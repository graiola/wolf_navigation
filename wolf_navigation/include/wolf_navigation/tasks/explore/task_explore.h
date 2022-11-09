/*
 * Copyright (C) 2022 Gennaro Raiola
 * Author: Gennaro Raiola
 * email:  gennaro.raiola@gmail.com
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

#ifndef WOLF_NAVIGATION_TASK_EXPLORE
#define WOLF_NAVIGATION_TASK_EXPLORE

#include <wolf_navigation/tasks/task.h>

#include <wolf_navigation/tasks/explore/costmap_client.h>
#include <wolf_navigation/tasks/explore/frontier_search.h>

#include <std_msgs/ColorRGBA.h>
#include <visualization_msgs/MarkerArray.h>

namespace wolf_navigation {

class TaskExplore : public Task
{

public:

  typedef std::shared_ptr<TaskExplore> Ptr;

  TaskExplore() {}
  TaskExplore(unsigned int priority, MoveBasePlanner* move_base_planner, const std::string& task_name = "explore");
  virtual ~TaskExplore() override;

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

  bool goalOnBlacklist(const move_base_msgs::MoveBaseGoal& goal, const double &radius);

  bool goalOnBlacklist(const move_base_msgs::MoveBaseGoal& goal);

  bool goalOnBlacklist(const geometry_msgs::Point& point);

  void visualizeFrontiers(const std::vector<frontier_exploration::Frontier>& frontiers);

  void visualizeGoals();

  void saveExploredMap(std::string mapname);

  ros::NodeHandle private_nh_;
  ros::NodeHandle relative_nh_;
  tf::TransformListener tf_listener_;

  ros::Publisher marker_array_publisher_;

  frontier_exploration::FrontierSearch search_;

  size_t last_markers_count_;

  std_msgs::ColorRGBA blue_;
  std_msgs::ColorRGBA red_;
  std_msgs::ColorRGBA green_;

  std::vector<move_base_msgs::MoveBaseGoal> goals_blacklist_;

  double prev_distance_;
  ros::Time last_progress_;
  ros::Duration progress_timeout_;
  std::string map_name_;

  Costmap2DClient::Ptr costmap_client_;

  // parameters
  double potential_scale_;
  double orientation_scale_;
  double gain_scale_;
  bool visualize_;

};

} // namespace

#endif

