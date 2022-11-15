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

#ifndef WOLF_NAVIGATION_TASK_HOMING
#define WOLF_NAVIGATION_TASK_HOMING

#include <wolf_navigation/tasks/task.h>
#include <wolf_navigation/tasks/navpoint.h>

#include <sensor_msgs/BatteryState.h>
#include <pluginlib/class_list_macros.h>

namespace wolf_navigation {

class TaskHoming : public Task
{

public:

  typedef boost::shared_ptr<TaskHoming> Ptr;

  TaskHoming() {}
  virtual ~TaskHoming() override;

  virtual void init(unsigned int priority, TaskManager* task_manager, const std::string& task_name = "homing") override;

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

  void batteryLevelCallback(const sensor_msgs::BatteryState::ConstPtr& msg);

  void addHomeCallback(const geometry_msgs::PoseStamped& home);

  ros::NodeHandle nh_;

  std::string battery_level_visual_;
  double battery_level_trigger_;
  double battery_level_;
  bool battery_control_;

  ros::Subscriber battery_sub_;
  ros::Subscriber add_home_sub_;

  Navpoint::Ptr home_;

  std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_marker_server_;

};

} // namespace

PLUGINLIB_EXPORT_CLASS(wolf_navigation::TaskHoming, wolf_navigation::Task)

#endif

