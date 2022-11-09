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

#ifndef WOLF_NAVIGATION_TASK_WAYPOINTS
#define WOLF_NAVIGATION_TASK_WAYPOINTS

#include <wolf_navigation/tasks/task.h>

#include "wolf_navigation/tasks/waypoints/waypoints.h"

namespace wolf_navigation {

class TaskWaypoints : public Task
{

public:

  typedef std::shared_ptr<TaskWaypoints> Ptr;

  TaskWaypoints() {}
  TaskWaypoints(unsigned int priority, MoveBasePlanner* move_base_planner, const std::string& task_name = "waypoints");
  virtual ~TaskWaypoints() override;

protected:

  //virtual bool makeGoal(const geometry_msgs::Pose& robot_pose, move_base_msgs::MoveBaseGoal& goal, double& goal_distance) override;

  virtual void onIdle() override;
  virtual void onPaused() override;
  virtual void onRunning() override;
  virtual void onFinished() override;

  virtual void entryIdle() override;
  virtual void entryPaused() override;
  virtual void entryRunning() override;
  virtual void entryFinished() override;

private:

  Waypoints::Ptr waypoints_;

  bool patrol_mode_;

};

} // namespace

#endif

