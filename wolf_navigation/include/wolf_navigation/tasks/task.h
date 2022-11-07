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

#ifndef WOLF_NAVIGATION_TASK
#define WOLF_NAVIGATION_TASK

// STD
#include <mutex>
#include <memory>
#include <string>
#include <vector>

// ROS
#include <move_base_msgs/MoveBaseGoal.h>

#ifdef RT_GUI
#include <rt_gui/rt_gui_client.h>
#endif

namespace wolf_navigation {

class MoveBasePlanner;

class Trigger
{
public:

    Trigger()
    {
        old_value = false;
    }
    bool update(const bool& value)
    {
        bool res = (value && old_value != value ? true : false);
        old_value = value;
        return res;
    }
private:
    bool old_value;
};

class Task
{

public:

  friend MoveBasePlanner;

  enum state_t {NONE=0,IDLE,RUNNING,PAUSED,FINISHED};

  typedef std::shared_ptr<Task> Ptr;

  Task(unsigned int priority, MoveBasePlanner* move_base_planner, const std::string& task_name = "task");
  virtual ~Task();

  void setTrigger(state_t trigger);

  state_t getState() const;

  unsigned int getPriority() const;

  void start();

  void pause();

  void stop();

  const std::string& getTaskName();

  const move_base_msgs::MoveBaseGoal& getGoal();

  const double& getPauseTime();

  //virtual bool makeGoal(const geometry_msgs::Pose& robot_pose, move_base_msgs::MoveBaseGoal& goal, double& goal_distance) = 0;

  virtual void onIdle() = 0;
  virtual void onPaused() = 0;
  virtual void onRunning() = 0;
  virtual void onFinished() = 0;

  virtual void entryIdle() = 0;
  virtual void entryPaused() = 0;
  virtual void entryRunning() = 0;
  virtual void entryFinished() = 0;

protected:

  void update(double dt);
  void requestToRun();
  void changeState(state_t state);

  unsigned int priority_;
  std::string task_name_;
  state_t trigger_;
  state_t state_;
  state_t prev_state_;
  MoveBasePlanner* move_base_planner_;

  move_base_msgs::MoveBaseGoal goal_;
  double pause_time_;
  std::string status_;

  Trigger goal_reached_;

private:

  bool entry_executed_;

};

} // namespace

#endif

