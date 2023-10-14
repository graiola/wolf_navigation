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

#ifndef TASK_MANAGER_H
#define TASK_MANAGER_H


#include <task_interface/task_interface.h>
#include <wolf_msgs/TaskInfo.h>
#include <wolf_msgs/TaskName.h>

// STD
#include <mutex>
#include <memory>
#include <string>
#include <vector>

// ROS
#include <ros/ros.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base/move_base.h>
#include <std_srvs/Empty.h>

// WoLF
#include <wolf_controller_utils/tools.h>

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

namespace task_interface {

class TaskManager
{

public:

  struct TaskInfo
  {

  public:

    TaskInfo(std::string plugin, std::string name, unsigned int priority)
    {
      plugin_ = plugin;
      name_ = name;
      priority_ = priority;
    }

    std::string plugin_;
    std::string name_;
    unsigned int priority_;

  };

  struct RunningTask // Monitor for the running task
  {
    public:

      void set(Task* task) {std::lock_guard<std::mutex> lg(mtx_); task_ = task;}
      Task* get() {std::lock_guard<std::mutex> lg(mtx_); return task_;}

    private:

      Task* task_ = nullptr;
      std::mutex mtx_;
  };

  typedef std::shared_ptr<TaskManager> Ptr;

  TaskManager(const ros::NodeHandle& nh, const double& freq = 10.0);
  TaskManager(const ros::NodeHandle& nh, const std::vector<TaskInfo>& tasks, const double& freq = 10.0);
  ~TaskManager();

  void loop();

  void requestToRun(Task *task);

  bool isGoalReached();

  bool isGoalAborted();

  bool isGoalChanged();

  bool loadTaskService(wolf_msgs::TaskInfo::Request& req,
                       wolf_msgs::TaskInfo::Response& res);

  bool unloadTaskService(wolf_msgs::TaskName::Request& req,
                         wolf_msgs::TaskName::Response& res);

  bool pauseRunningTaskService(std_srvs::Empty::Request& req,
                               std_srvs::Empty::Response& res);

  bool resumeRunningTaskService(std_srvs::Empty::Request& req,
                               std_srvs::Empty::Response& res);

  void resetAllTasks();

  void resetLowerPriorityTasks(const unsigned int& priority);

protected:

  void reset();

private:

  bool loadTask(const TaskInfo& task);

  bool unloadTask(const std::string& task_name);

  std::vector<Task::Ptr> tasks_;
  RunningTask running_task_;
  Task* paused_running_task_;
  std::shared_ptr<MoveBaseClient> move_base_;
  move_base_msgs::MoveBaseGoal prev_goal_;
  double prev_distance_;

  double timer_;

  wolf_controller_utils::Trigger goal_reached_trigger_;
  bool goal_reached_;

  wolf_controller_utils::Trigger goal_aborted_trigger_;
  bool goal_aborted_;

  bool same_goal_;

  std::shared_ptr<pluginlib::ClassLoader<Task> > task_loader_;

  double freq_;

  ros::ServiceServer load_task_;
  ros::ServiceServer unload_task_;
  ros::ServiceServer resume_running_task_;
  ros::ServiceServer pause_running_task_;

  std::mutex mtx_;

  ros::NodeHandle nh_;

};

} // namespace

#endif

