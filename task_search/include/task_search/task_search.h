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

#include <pluginlib/class_list_macros.h>

namespace task_search {

class TaskSearch : public task_interface::Task
{

public:

  typedef std::shared_ptr<TaskSearch> Ptr;

  TaskSearch() {}
  virtual ~TaskSearch() override;

  virtual void init(unsigned int priority, task_interface::TaskManager* task_manager, const std::string& task_name = "task_search") override;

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

  void saveExploredMap(std::string mapname);

  std::shared_ptr<tf::TransformListener> tf_listener_;

  ros::Publisher marker_array_publisher_;

  std_msgs::ColorRGBA blue_;
  std_msgs::ColorRGBA red_;
  std_msgs::ColorRGBA green_;

  std::vector<move_base_msgs::MoveBaseGoal> goals_blacklist_;

  std::string map_name_;

  wolf_navigation_utils::Costmap2DClient::Ptr costmap_client_;

  // parameters
  bool visualize_;

};

} // namespace

PLUGINLIB_EXPORT_CLASS(task_search::TaskSearch, task_interface::Task)

#endif

